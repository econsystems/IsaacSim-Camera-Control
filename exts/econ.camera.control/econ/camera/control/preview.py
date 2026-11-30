"""Live preview and publishing of what the sensor pipeline produces.

The pipeline's writer is armed and its newest bin per sensor is read on app updates
(throttled to 15 Hz): converted, drawn in a preview window, published over ROS, and then
deleted, so a long session does not fill the disk. Saving copies the newest frame, i.e.
the one on screen.

  IR  : comp (mono RAW) -> rectify -> preview / publish
  RGB : isp  (RGBA)     -> 8-bit   -> preview / publish  (simple demosaic where there is no ISP)

Nothing here demosaics IR: its RAW is already monochrome.
"""
import asyncio
import os
import time

import carb
import omni.ui as ui

from . import capture as capture_mod
from . import images, stream

# what a group can publish beyond the twin's GT graphs
DERIVED_KEYS = ("rectified", "isp", "pseudo_depth")

WINDOW_TITLE = "e-con Camera Preview"
SCRATCH = "/tmp/econ_preview"
_MUTE = 0xFF9A9A9A
_ACCENT = 0xFFE0A030


class PreviewWindow(ui.Window):
    """One preview window per camera and group, closed with its own X."""

    def __init__(self, namespace="", group="", on_close=None, **kwargs):
        self.namespace = namespace
        self.group = group
        self._on_close = on_close
        parts = [p for p in (namespace, group.upper() if group else "") if p]
        title = f"{WINDOW_TITLE} -- {' '.join(parts)}" if parts else WINDOW_TITLE
        super().__init__(title, width=420, height=780, **kwargs)
        self._rows = {}            # key -> (provider, ui.Label, ui.ImageWithProvider holder)
        self._box = None
        self._status = None
        self.frame.set_build_fn(self._build)
        self.set_visibility_changed_fn(self._visibility)

    def _visibility(self, visible):
        if not visible and self._on_close is not None:
            self._on_close(self.namespace, self.group)

    def _build(self):
        with ui.ScrollingFrame():
            with ui.VStack(spacing=6, height=0, style={"margin_width": 6}):
                self._status = ui.Label("Waiting for frames...", word_wrap=True,
                                        style={"color": _MUTE, "font_size": 13})
                self._box = ui.VStack(spacing=8, height=0)
        self._rows = {}

    def set_status(self, text):
        if self._status is not None:
            self._status.text = text

    def update(self, key, caption, img):
        """Show (or refresh) one stream. `img` is 8-bit (H,W) or (H,W,3)."""
        if self._box is None:                     # not built yet (or headless)
            return
        # 300 px wide keeps a stereo pair and its pseudo depth on screen together
        small = images.thumb(img, max_width=300)
        data, w, h = images.to_rgba_bytes(small)
        row = self._rows.get(key)
        if row is None:
            with self._box:
                ui.Label(caption, height=16, style={"color": _ACCENT, "font_size": 13})
                provider = ui.ByteImageProvider()
                provider.set_bytes_data(list(data), [w, h])
                ui.ImageWithProvider(provider, width=w, height=h)
                ui.Label(f"{img.shape[1]}x{img.shape[0]}", height=12,
                         style={"color": _MUTE, "font_size": 11})
            self._rows[key] = provider
        else:
            row.set_bytes_data(list(data), [w, h])

    def has(self, key):
        return key in self._rows

    def clear(self):
        if self._box is not None:
            self._box.clear()
        self._rows = {}


class PreviewSession:
    """The running preview: which groups are shown, and the loop that feeds them."""

    def __init__(self, status_fn=None):
        self.windows = {}           # (namespace, group key) -> PreviewWindow
        self.streams = stream.Streams()
        self.publish = {}           # (unit path, group key) -> [rectified, isp, pseudo_depth]
        self.domain = 0
        self.captures = {}          # unit path -> capture_mod.Capture
        self.shown = {}             # (unit path, group key) -> [sensor ids] being drawn
        self.drawing = {}           # (unit path, group key) -> [output keys] being drawn
        self.rectify = {}           # sensor prim path -> RectifyMap or None
        self.depth = {}             # (unit path, group key) -> capture_mod.PseudoDepth
        self.streaming = {}         # (unit path, group key) -> [sensor ids] being published
        self.namespaces = {}        # unit path -> namespace, so a stop knows its topics
        self._armed = set()         # unit paths whose writer is on
        self._depth_sub = None      # the app-update subscription that runs the pump
        self._stop_depth = False
        self._task = None
        self._stop = False
        self._last_pump = 0.0
        self._last_frame = {}       # sensor path -> (bin, mtime) last handled
        self.min_interval = 1.0 / 15.0   # pump rate limit
        self._depth_reported = set()     # groups already warned about sparse pseudo depth
        self.frames = 0
        self.error = ""
        self._status = status_fn or (lambda *_a, **_k: None)

    # ── publishing and preview ───────────────────────────────────────────────
    def start_streaming(self, unit, group_key, sensor_ids, keys=None, domain=0):
        """Publish this group's computed outputs (`rectified`, `isp`, `pseudo_depth`),
        with or without a preview window. Frames come from whatever drives the renderer
        (normally the timeline). RAW is saved only, never published."""
        self.domain = int(domain)
        keys = [k for k in (keys or DERIVED_KEYS) if k in stream.ENCODINGS]
        key = (unit.path, group_key)
        # pseudo depth alone needs no RAW pipeline
        cap = self._capture_for(unit, sensor_ids) if set(keys) - {"pseudo_depth"} else None
        ids = [sid for sid in sensor_ids if cap is not None and cap.get(sid) is not None]
        self.publish[key] = keys
        self.streaming[key] = ids
        self.namespaces[unit.path] = unit.namespace
        if "pseudo_depth" in keys:
            self._ensure_depth(unit, group_key)
        elif key not in self.shown:
            pd = self.depth.pop(key, None)
            if pd is not None:
                pd.destroy()
        self._start_depth_updates()
        self.ensure_renderer_running()
        return keys

    def stop_streaming(self, unit_path=None, group_key=None):
        """Stop publishing computed outputs for one group, one camera, or everything.
        Their topics are destroyed, and pipelines and depth products no window still
        needs are released."""
        for key in [k for k in list(self.streaming)
                    if unit_path in (None, k[0]) and group_key in (None, k[1])]:
            ids = self.streaming.pop(key, [])
            keys = self.publish.pop(key, [])
            ns = self.namespaces.get(key[0])
            if ns:
                self.streams.drop([stream.topic_name(ns, sid, k)
                                   for sid in ids for k in keys if k != "pseudo_depth"]
                                  + ([stream.topic_name(ns, key[1], "pseudo_depth")]
                                     if "pseudo_depth" in keys else []))
            if key not in self.shown:
                pd = self.depth.pop(key, None)
                if pd is not None:
                    pd.destroy()
        for path, cap in list(self.captures.items()):
            busy = any(k[0] == path for k in self.streaming) or \
                any(k[0] == path for k in self.shown)
            if not busy:
                cap.release()
                self.captures.pop(path, None)
                self._armed.discard(path)
                self._last_frame = {k: v for k, v in self._last_frame.items()
                                    if not k.startswith(path)}

    def ensure_renderer_running(self):
        """Have Replicator render our products while the timeline plays. Must be set
        before Play. (Running the orchestrator as well would stop the twin's ROS graphs.)"""
        try:
            import omni.replicator.core as rep
            rep.orchestrator.set_capture_on_play(True)
        except Exception as exc:                # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] could not arm capture: {exc}")

    def _capture_for(self, unit, sensor_ids=None):
        """The camera's one shared Capture, covering the sensors that are streamed or
        shown (a render product each, so only those)."""
        want = set(sensor_ids or [])
        for (path, gkey), ids in list(self.streaming.items()) + list(self.shown.items()):
            if path == unit.path:
                want |= set(ids)
        want &= {s.id for s in unit.sensors if s.raw}
        if not want:
            return None
        cap = self.captures.get(unit.path)
        if cap is not None and {sc.id for sc in cap.sensors} >= want:
            self._arm()
            return cap
        scratch = os.path.join(SCRATCH, _safe(unit.namespace))
        _clear_scratch(scratch)
        try:
            cap = capture_mod.Capture([unit], sorted(want), scratch)
            cap.build()
        except Exception as exc:         # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] sensor pipeline unavailable: {exc}")
            self.error = f"{exc}"
            return None
        self.captures[unit.path] = cap
        self._armed.discard(unit.path)
        self._arm()
        return cap

    def show(self, unit, group_key, sensor_ids, preview=(), domain=0):
        """Open the preview window for this camera and group, drawing `preview`
        (`rectified`, `isp`, `pseudo_depth`). Changes nothing that is published; if the
        group is not publishing, its pipeline runs only while the window is open."""
        self.domain = int(domain)
        key = (unit.path, group_key)
        # pseudo depth alone needs no RAW pipeline
        wants_sensors = bool(set(preview) - {"pseudo_depth"})
        ids = list(sensor_ids) if wants_sensors else []
        self.shown[key] = ids                       # read by _capture_for
        self.drawing[key] = list(preview)           # what this window draws
        win = self._window_for(unit, group_key)
        cap = self._capture_for(unit, ids) if wants_sensors else None
        self.publish.setdefault(key, [])            # unchanged if already publishing
        if "pseudo_depth" in preview:
            self._ensure_depth(unit, group_key)
        self._start_depth_updates()
        self.ensure_renderer_running()
        if cap is None and wants_sensors:
            win.set_status(self.error or "the sensor pipeline is unavailable on this build")
        if not _playing():
            win.set_status("press Play -- nothing renders while the timeline is stopped")
        self.start()
        return cap

    def _start_depth_updates(self):
        if self._depth_sub is not None:
            return
        import omni.kit.app
        self._stop_depth = False
        self._depth_sub = (omni.kit.app.get_app().get_update_event_stream()
                           .create_subscription_to_pop(self._on_update,
                                                       name="econ pseudo depth"))

    def _on_update(self, _e):
        """The pump, on every app update (rate-limited): publish what is streamed and
        draw what is shown, from the same frame."""
        if self._stop_depth:
            return
        now = time.time()
        if now - self._last_pump < self.min_interval:
            return
        self._last_pump = now
        for key in sorted(set(self.streaming) | set(self.shown) | set(self.depth)):
            try:
                self._pump(key)
            except Exception as exc:            # pragma: no cover - environment specific
                carb.log_warn(f"[econ.camera.control] frame skipped for {key}: {exc}")
        playing = _playing()
        for win in self.windows.values():
            rows = sorted(k.rsplit("/", 1)[-1] for k in win._rows)
            if rows:
                win.set_status(f"live -- {self.frames} frame(s); showing {', '.join(rows)}")
            elif playing:
                win.set_status("waiting for the first frame...")
            else:
                win.set_status("nothing renders while the timeline is stopped -- press Play")

    def _pump(self, key):
        unit_path, group_key = key
        keys = self.publish.get(key, [])
        drawn = set(self.shown.get(key, []))
        # what is published plus what is drawn
        sensor_ids = list(dict.fromkeys(list(self.streaming.get(key, [])) + sorted(drawn)))
        cap = self.captures.get(unit_path)
        if cap is not None:
            cap.sync_poses()
        for sid in (sensor_ids if cap is not None else []):
            sc = cap.get(sid)
            if sc is None:
                continue
            win = self.windows.get((sc.unit.namespace, group_key)) if sid in drawn else None
            if not keys and win is None:
                continue
            if self._is_stale(sc):
                continue
            img, caption, payload = self._frame_for(sc)
            if img is not None and win is not None:
                win.update(f"{unit_path}/{sid}", caption, img)
                self.frames += 1
            stamp = _sim_time()
            for k in keys:                      # the same frame, over ROS
                if payload.get(k) is not None:
                    info = stream.rectified_info(sc.sensor) if k == "rectified" else None
                    self.streams.publish(sc.unit.namespace, sid, k, payload[k],
                                         domain=self.domain, timestamp=stamp, info=info)
            sc.prune(keep_stages=(capture_mod.STAGE_RAW, capture_mod.STAGE_ISP), keep_last=1)
        pd = self.depth.get(key)
        draws_depth = "pseudo_depth" in self.drawing.get(key, [])
        publishes_depth = "pseudo_depth" in keys
        if pd is None or not (draws_depth or publishes_depth):
            return
        d = pd.read()
        if d is None:
            return
        # the depth sensor only measures where the image has texture: report how much
        valid_frac, lo, hi = _depth_validity(d)
        win = self.windows.get((pd.unit.namespace, group_key)) if draws_depth else None
        if win is not None:
            span = f"{lo:.2f}-{hi:.2f} m" if valid_frac > 0 else "nothing in range"
            win.update(f"{unit_path}/{group_key}/pseudo_depth",
                       f"{pd.unit.namespace} / {group_key} -- pseudo depth "
                       f"(simulated stereo) -- {valid_frac*100:.0f}% valid, {span}",
                       _depth_preview(d))
            self.frames += 1
        if valid_frac < 0.10 and (pd.unit.path, group_key) not in self._depth_reported:
            self._depth_reported.add((pd.unit.path, group_key))
            carb.log_warn(
                f"[econ.camera.control] pseudo depth on {pd.camera_path}: only "
                f"{valid_frac*100:.1f}% of pixels carry a distance. It measures only where "
                f"the surface has texture: switch the projector on and check its dots are "
                f"visible in the IR view (bright scene lights wash them out).")
        if not d.any():
            return
        if "pseudo_depth" in keys:
            intr = pd.intrinsics() if hasattr(pd, "intrinsics") else None
            info = stream.pinhole_info(*intr) if intr else None
            self.streams.publish(pd.unit.namespace, group_key, "pseudo_depth", d,
                                 domain=self.domain, timestamp=_sim_time(), info=info)

    def stop_depth_publishing(self):
        self._stop_depth = True
        self._depth_sub = None
        for key in list(self.publish):
            if "pseudo_depth" in self.publish.get(key, []):
                self.publish[key] = [k for k in self.publish[key] if k != "pseudo_depth"]

    def ensure_depth(self, unit, group_key):
        """Build this group's pseudo-depth product without publishing it (for a save)."""
        pd = self._ensure_depth(unit, group_key)
        if pd is not None:
            self._start_depth_updates()
            self.ensure_renderer_running()
        return pd

    def drop_depth(self, unit_path, group_key):
        """Take down a depth product that was only built to save one frame."""
        pd = self.depth.pop((unit_path, group_key), None)
        if pd is not None:
            pd.destroy()
            return True
        return False

    def _ensure_depth(self, unit, group_key):
        """This group's pseudo-depth render product, built from the twin's template."""
        key = (unit.path, group_key)
        if key in self.depth:
            return self.depth[key]
        tpl = None
        for g in unit.info.groups:
            if g.name == group_key and g.pseudo_depth_template:
                tpl = g.pseudo_depth_template
        if not tpl:
            return None
        pd = capture_mod.PseudoDepth(unit, group_key, tpl).build()
        if pd.error:
            carb.log_warn(f"[econ.camera.control] pseudo depth unavailable: {pd.error}")
            return None
        self.depth[key] = pd
        return pd

    def hide(self, unit_path, group_key):
        """Close this group's preview window. Anything it publishes keeps running."""
        self.shown.pop((unit_path, group_key), None)
        self.drawing.pop((unit_path, group_key), None)
        for (namespace, gkey), win in list(self.windows.items()):
            if gkey != group_key:
                continue
            if any(p == unit_path for (p, g) in self.shown if g == gkey):
                continue
            win.clear()
            win.visible = False
            self.windows.pop((namespace, gkey), None)
        if (unit_path, group_key) in self.streaming:
            return
        pd = self.depth.pop((unit_path, group_key), None)
        if pd is not None:
            pd.destroy()
        self.publish.pop((unit_path, group_key), None)
        if not self.shown:
            self.stop()

    def _window_for(self, unit, group_key):
        """The preview window for this camera and group, created on first use."""
        key = (unit.namespace, group_key)
        win = self.windows.get(key)
        if win is None:
            win = PreviewWindow(unit.namespace, group_key, on_close=self._window_closed)
            self.windows[key] = win
        win.visible = True
        return win

    def _window_closed(self, namespace, group_key):
        """The X was pressed. Drop what was only being drawn; leave publishing alone."""
        for (path, gkey) in [k for k in list(self.shown) if k[1] == group_key]:
            cap = self.captures.get(path)
            ns = next((sc.unit.namespace for sc in (cap.sensors if cap else [])), None)
            if ns == namespace:
                self.shown.pop((path, gkey), None)
                self.drawing.pop((path, gkey), None)
                if (path, gkey) not in self.streaming:
                    self.publish.pop((path, gkey), None)
                    pd = self.depth.pop((path, gkey), None)
                    if pd is not None:
                        pd.destroy()
        self.windows.pop((namespace, group_key), None)
        for path, cap in list(self.captures.items()):
            if not any(k[0] == path for k in self.streaming) and \
                    not any(k[0] == path for k in self.shown):
                cap.release()
                self.captures.pop(path, None)
                self._armed.discard(path)
        if not self.shown:
            self._stop = True

    # ── the loop ─────────────────────────────────────────────────────────────
    def start(self):
        if self._task is not None and not self._task.done():
            return
        self._stop = False
        self._task = asyncio.ensure_future(self._run())

    def stop(self):
        """Stop the stepping loop; captures that are still streaming keep writing."""
        self._stop = True
        for path, cap in self.captures.items():
            if not any(k[0] == path for k in self.streaming):
                cap.set_writing(False)
                self._armed.discard(path)

    def forget(self):
        """Drop every reference after the stage was replaced (e.g. by Save As). Nothing
        is destroyed: the objects belong to a stage that no longer exists."""
        self._stop = True
        self._stop_depth = True
        self._depth_sub = None
        task, self._task = self._task, None
        try:
            if task is not None and not task.done():
                task.cancel()
        except Exception:                         # pragma: no cover - environment specific
            pass
        for win in list(self.windows.values()):
            try:
                win.clear()
                win.visible = False
            except Exception:                     # pragma: no cover - environment specific
                pass
        self.windows = {}
        self.captures = {}
        self.streaming = {}
        self.publish = {}
        self.shown = {}
        self.drawing = {}
        self.depth = {}
        self.rectify = {}
        self.namespaces = {}
        self._armed = set()
        self._last_frame = {}
        self._depth_reported = set()
        self.streams.forget()
        self.frames = 0

    def close(self):
        self.streaming = {}
        self.stop()
        self.stop_depth_publishing()
        for pd in self.depth.values():
            pd.destroy()
        self.depth = {}
        self.streams.clear()
        windows, self.windows = list(self.windows.values()), {}
        for win in windows:                       # hiding fires _window_closed
            win.clear()
            win.visible = False

    def _arm(self):
        """Switch the writer on once per capture (any write to the sensor attributes
        rebuilds the sensor model, so never per frame)."""
        for path, cap in self.captures.items():
            if path not in self._armed:
                cap.set_writing(True)
                self._armed.add(path)

    async def _run(self):
        """While a preview is open and the timeline is stopped, step the renderer so
        there are frames to show. While playing, Replicator's capture does that."""
        import omni.kit.app
        import omni.replicator.core as rep
        self.error = ""
        while not self._stop and self.shown:
            try:
                self._arm()
                if _playing() or capture_mod.raw_route() == "graph":
                    await omni.kit.app.get_app().next_update_async()
                else:
                    # bounded, and spaced out so the viewport keeps some frame time
                    await asyncio.wait_for(rep.orchestrator.step_async(), timeout=20.0)
                    for _ in range(4):
                        await omni.kit.app.get_app().next_update_async()
            except asyncio.TimeoutError:
                self.error = ("the renderer did not complete a step in 20 s -- this build "
                              "may not support the sensor pipeline")
                self._status(f"Preview stopped: {self.error}", False)
                break
            except Exception as exc:                # pragma: no cover - environment specific
                self.error = f"{exc}"
                carb.log_error(f"[econ.camera.control] preview stopped: {exc}")
                self._status(f"Preview stopped: {exc}", False)
                break
        self.stop()

    def _frame_for(self, sc):
        """(preview image, caption, {output key: array}) for this sensor: rectified mono
        for an IR eye, colour for a colour sensor. The arrays are what is published and
        saved (code values for IR)."""
        ns = sc.unit.namespace
        bits = int(sc.sensor.raw.get("bitDepth", 10))
        black = sc.sensor.raw.get("blackLevel", 0.0)
        isp_path = sc.latest(capture_mod.STAGE_ISP)
        is_mono = str(sc.sensor.raw.get("cfa", "")).upper() in ("MONO", "NONE", "Y")
        payload = {}
        if not is_mono:
            # colour: the simple ISP on the RAW, or with ECON_ISP=nvidia the output of the
            # ISP program the camera model runs
            if isp_path and capture_mod.isp_engine() == "nvidia":
                try:
                    rgb = images.isp_preview(images.read_isp(isp_path, *sc.size))
                    return rgb, f"{ns} / {sc.id} -- RGB, ISP program", {"isp": rgb}
                except Exception as exc:
                    carb.log_warn(f"[econ.camera.control] {sc.id}: ISP frame skipped ({exc})")
            raw_path = sc.latest(capture_mod.STAGE_RAW)
            if not raw_path:
                return None, "", payload
            try:
                dn = images.to_code_values(images.read_raw(raw_path, *sc.size), bits)
                isp_cfg = dict(getattr(sc.sensor, "isp", {}) or {})
                rgb = images.simple_isp(dn, sc.sensor.raw.get("cfa"), bits,
                                        isp_cfg.get("whiteBalance", (1.0, 1.0, 1.0)),
                                        isp_cfg.get("ccm"), isp_cfg.get("gamma", 2.2))
                if rgb is None:
                    return None, "", payload
                payload["isp"] = rgb
                return (rgb, f"{ns} / {sc.id} -- RGB, simple ISP "
                             f"(demosaic, colour matrix, gamma)", payload)
            except Exception as exc:
                carb.log_warn(f"[econ.camera.control] {sc.id}: colour frame skipped ({exc})")
                return None, "", payload
        raw_path = sc.latest(capture_mod.STAGE_RAW)
        if not raw_path:
            return None, "", payload
        try:
            raw = images.read_raw(raw_path, *sc.size)
        except Exception as exc:
            carb.log_warn(f"[econ.camera.control] {sc.id}: RAW frame skipped ({exc})")
            return None, "", payload
        dn = images.to_code_values(raw, bits)
        payload["raw"] = dn
        rmap = self._map_for(sc)
        if rmap is not None:
            rect = rmap.apply(dn)
            payload["rectified"] = rect
            return (images.dn_preview(rect, bits, black),
                    f"{ns} / {sc.id} -- rectified IR (mono)", payload)
        return images.dn_preview(dn, bits, black), f"{ns} / {sc.id} -- RAW (mono)", payload

    def _is_stale(self, sc):
        """True if this sensor has no frame newer than the one last handled."""
        src = sc.latest(capture_mod.STAGE_RAW)
        if not src:
            return True
        try:
            token = (src, os.path.getmtime(src))
        except OSError:
            return True
        if self._last_frame.get(sc.sensor.path) == token:
            return True
        self._last_frame[sc.sensor.path] = token
        return False

    def _map_for(self, sc):
        key = sc.sensor.path
        if key not in self.rectify:
            self.rectify[key] = images.rectify_map(sc.sensor, sc.sensor_prim())
        return self.rectify[key]

    # ── saving the frame on screen ───────────────────────────────────────────
    def save(self, unit, sensor_ids, out_dir, exposure=None, iso=None, kinds=("raw",),
             stamp_dir=None):
        """Save the current frame of these sensors (both eyes from the same render step);
        `kinds` picks raw, rectified and/or isp."""
        cap = self.captures.get(unit.path)
        if cap is None:
            return []
        stamp = stamp_dir or os.path.join(out_dir, time.strftime("%Y%m%d-%H%M%S"))
        saved = []
        for sid in sensor_ids:
            sc = cap.get(sid)
            if sc is None:
                continue
            _img, _caption, payload = self._frame_for(sc)
            dest, files = sc.snapshot(stamp, exposure=exposure, iso=iso, kinds=kinds,
                                      images=payload)
            if dest:
                saved.append((sid, dest, files))
        return saved

    def save_depth(self, unit, group_key, out_dir, stamp=None):
        """Save this group's pseudo depth: 16-bit PNG in millimetres (0 = no
        measurement), float32 metres as .raw, and a JSON sidecar."""
        import json

        import numpy as np
        pd = self.depth.get((unit.path, group_key))
        if pd is None:
            return None, []
        d = pd.read()
        if d is None or not d.any():
            return None, []
        dest = os.path.join(out_dir, unit.namespace, group_key)
        os.makedirs(dest, exist_ok=True)
        stamp = stamp or time.strftime("%H%M%S")   # matches the sensor files beside it
        files = []
        mm = np.clip(np.nan_to_num(d) * 1000.0, 0, 65535).astype("<u2")
        if capture_mod._write_png16(os.path.join(dest, f"{stamp}_pseudo_depth.png"), mm):
            files.append(f"{stamp}_pseudo_depth.png")
        np.ascontiguousarray(d, dtype="<f4").tofile(
            os.path.join(dest, f"{stamp}_pseudo_depth.raw"))
        files.append(f"{stamp}_pseudo_depth.raw")
        valid = mm[mm > 0]
        side = {"kind": "pseudo_depth",
                "what": "the twin's simulated stereo depth, not the renderer's GT depth",
                "camera": pd.camera_path, "size": list(pd.size),
                "png": "uint16 little-endian, MILLIMETRES, 0 = no measurement",
                "raw": "float32 little-endian, METRES, row-major, 0 = no measurement",
                "viewing": "millimetres in a 16-bit container look black in an image "
                           "viewer; scale to the range below, or use the preview window",
                "range_mm": [int(valid.min()), int(valid.max())] if valid.size else [0, 0],
                "valid_fraction": round(float(valid.size) / mm.size, 4),
                "files": files}
        with open(os.path.join(dest, f"{stamp}_pseudo_depth.json"), "w") as f:
            json.dump(side, f, indent=2)
        files.append(f"{stamp}_pseudo_depth.json")
        return dest, files

    def topics(self, unit_path=None, group_key=None):
        """The sensor-domain topics being published, optionally just for one group."""
        if unit_path is None:
            return self.streams.topics()
        ids = set(self.shown.get((unit_path, group_key),
                                 self.streaming.get((unit_path, group_key), [])))
        ns = None
        for cap in self.captures.values():
            for sc in cap.sensors:
                if sc.unit.path == unit_path:
                    ns = sc.unit.namespace
        if ns is None:
            return []
        keep = []
        for t in self.streams.topics():
            head = f"/{ns}/"
            if not t.startswith(head):
                continue
            who = t[len(head):].split("/")[0]
            if who in ids or who == group_key:
                keep.append(t)
        return keep


def _playing():
    try:
        import omni.timeline
        return bool(omni.timeline.get_timeline_interface().is_playing())
    except Exception:                             # pragma: no cover - environment specific
        return False



def _sim_time():
    """The simulation time in seconds, the stamp the twin's own ROS graphs use."""
    try:
        import omni.timeline
        return float(omni.timeline.get_timeline_interface().get_current_time())
    except Exception:                             # pragma: no cover - environment specific
        return None

def _depth_validity(d):
    """(fraction of pixels with a distance, min, max); zeros are the sensor's gaps."""
    valid = d[d > 0]
    if valid.size == 0:
        return 0.0, 0.0, 0.0
    return float(valid.size) / float(d.size), float(valid.min()), float(valid.max())


def _depth_preview(d):
    """Metres -> 8-bit, near = bright, scaled to the range present; gaps stay black."""
    import numpy as np
    valid = d[d > 0]
    if valid.size == 0:
        return np.zeros(d.shape, dtype=np.uint8)
    lo, hi = float(valid.min()), float(valid.max())
    scaled = np.clip((d - lo) / max(1e-6, hi - lo), 0.0, 1.0)
    return np.where(d > 0, 255.0 - scaled * 235.0, 0.0).astype(np.uint8)


def _clear_scratch(path):
    """Delete bins an earlier session left in the scratch directory."""
    import glob as _glob
    for f in _glob.glob(os.path.join(path, "**", "*.bin"), recursive=True):
        try:
            os.remove(f)
        except OSError:
            pass


def _safe(name):
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in str(name))
