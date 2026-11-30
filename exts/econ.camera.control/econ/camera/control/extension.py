"""econ.camera.control -- one control window for every e-con camera in the stage.

Cameras are found by the econ:* attributes their twin carries, so every e-con twin in the
stage shows up with the sensors and outputs it declares. Each unit gets its own ROS
namespace (NetraVis6L_USB, NetraVis6L_USB_01, ...) so two cameras never share topics.

The window covers: ROS 2 publishing of the twin's ground-truth graphs, the IR projector,
the camera config and gain, a live preview, and RAW capture with the images derived from
it (rectified IR, ISP-applied colour, pseudo depth), saved or published over ROS.

Camera assets come from their own menu extension (e.g. econ.netravis.menu); this extension
only works on what is already in the stage.
"""
import asyncio
import gc
import os
import platform
import time

import carb
import omni.ext
import omni.kit.app
import omni.ui as ui
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

from . import capture as capture_mod
from . import camera_config, discovery, noise, preview, publisher, stream
from .window import ControlWindow

MENU_ROOT = "e-con Cameras"
DEFAULT_OUT = os.path.expanduser("~/econ_captures")


def _timeline_playing():
    try:
        import omni.timeline
        return bool(omni.timeline.get_timeline_interface().is_playing())
    except Exception:                             # pragma: no cover - environment specific
        return False


# computed outputs published with a camera_info beside the image (preview.py)
WITH_CAMERA_INFO = ("rectified", "pseudo_depth")


def _isp_supported():
    """Whether this Isaac Sim ships the camera ISP program (6.2: x86_64 and aarch64; earlier
    builds: x86_64 only). Without it colour uses the simple pipeline."""
    try:
        return capture_mod.isp_program_b64()[0] is not None
    except Exception:                             # pragma: no cover - environment specific
        return platform.machine() in ("x86_64", "AMD64")


class Extension(omni.ext.IExt):
    # ── lifecycle ─────────────────────────────────────────────────────────────
    def on_startup(self, ext_id: str):
        self._init_state()
        self._menu = [
            MenuItemDescription(name="Control Window", onclick_fn=self._toggle_window),
            MenuItemDescription(name="Enable ROS + Publish GT (all cameras)",
                                onclick_fn=lambda: self.start_publishing()),
            MenuItemDescription(name="Disable ROS", onclick_fn=lambda: self.stop_publishing()),
        ]
        add_menu_items(self._menu, MENU_ROOT)
        noise.quieten_stdout()
        self._watch_stage()
        self._watch_timeline()
        # the sensor extension must load before any render product exists
        asyncio.ensure_future(self._preload_async())
        self._show_window()

    def _init_state(self, preview_session=None):
        """The controller's state; also used by the tests, which run it without a window."""
        self._window = None
        self._units = []
        self._preview = preview_session or preview.PreviewSession(status_fn=self._status)
        self._applying_ns = False
        self._ns_dirty = False
        # {unit path: {"<group>:<output>"}} -- the computed streams the per-camera Publish
        # buttons turned on (pseudo_depth, rectified, isp)
        self._live = {}
        # True while the global button publishes GT for every camera
        self._gt_all = False
        # cameras whose ROS was switched on by their own Publish button, so pressing it
        # again also takes their GT topics down
        self._enabled_here = set()
        self._stage_sub = None
        self._usd_sub = None
        self._update_sub = None
        self._timeline_sub = None
        return self

    def on_shutdown(self):
        if getattr(self, "_menu", None):
            remove_menu_items(self._menu, MENU_ROOT)
            self._menu = None
        self._stage_sub = None
        self._usd_sub = None
        self._timeline_sub = None
        self._update_sub = None
        noise.restore_stdout()
        if getattr(self, "_preview", None):
            self._preview.close()
        if self._window is not None:
            self._window.destroy()
            self._window = None
        gc.collect()

    async def _preload_async(self):
        """Load the camera-sensor extension once the viewport is up."""
        app = omni.kit.app.get_app()
        for _ in range(3):
            await app.next_update_async()
        await self._await_viewport(app)
        if capture_mod.preload_sensor_extension():
            carb.log_info("[econ.camera.control] camera-sensor extension preloaded")
        quiet, _why = capture_mod.quieten_isp_log()
        if quiet:
            self._status("Ready. (The ISP stage cannot run on this machine, so its "
                         "per-frame errors are silenced; colour uses the simple demosaic "
                         "pipeline.)")

    async def _await_viewport(self, app, frames=400):
        """Wait for the viewport (at most `frames` updates; headless runs have none)."""
        try:
            from omni.kit.viewport.utility import get_active_viewport
        except Exception:                         # pragma: no cover - environment specific
            return
        for _ in range(frames):
            try:
                if get_active_viewport() is not None:
                    break
            except Exception:                     # pragma: no cover - environment specific
                return
            await app.next_update_async()
        for _ in range(5):                        # let the first frame render
            await app.next_update_async()

    def _watch_timeline(self):
        """Refresh the topic list when playback starts or stops."""
        try:
            import omni.timeline
            self._timeline_sub = (omni.timeline.get_timeline_interface()
                                  .get_timeline_event_stream()
                                  .create_subscription_to_pop(
                                      self._on_timeline, name="econ topic colours"))
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] timeline watch unavailable: {exc}")

    def _on_timeline(self, _event):
        try:
            if self._window is not None:
                self._window.refresh_topics()
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] topic list skipped: {exc}")

    def _watch_stage(self):
        """Keep each unit's namespace applied as the stage changes, and drop everything
        held on a stage when it is closed or replaced (e.g. by Save As).

        Every copy of a twin carries the same `isaac:namespace`, so a ROS variant enabled
        by hand would otherwise publish two cameras under one name.
        """
        try:
            from pxr import Tf, Usd
            self._stage_sub = Tf.Notice.RegisterGlobally(
                Usd.Notice.ObjectsChanged, self._on_stage_changed)
            self._update_sub = (omni.kit.app.get_app().get_update_event_stream()
                                .create_subscription_to_pop(
                                    self._on_app_update, name="econ namespace apply"))
            self._usd_sub = (omni.usd.get_context().get_stage_event_stream()
                             .create_subscription_to_pop(
                                 self._on_stage_event, name="econ stage swap"))
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] stage watch unavailable: {exc}")

    def _on_stage_event(self, event):
        """Forget every prim, render product and stream when the stage is replaced."""
        try:
            kind = omni.usd.StageEventType(event.type)
        except Exception:                         # pragma: no cover - environment specific
            return
        if kind not in (omni.usd.StageEventType.CLOSING,
                        omni.usd.StageEventType.CLOSED,
                        omni.usd.StageEventType.OPENED):
            return
        self._units = []
        self._live = {}
        self._gt_all = False
        self._enabled_here = set()
        self._ns_dirty = False
        publisher.forget_pending()
        capture_mod.forget_template_textures()
        discovery.forget_scene_lights()
        try:
            self._preview.forget()
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] reset after stage change: {exc}")
        gc.collect()
        if kind == omni.usd.StageEventType.OPENED and self._window is not None:
            self._window.populate()

    def _on_stage_changed(self, notice, sender):
        """Flag a namespace refresh. The stage must not be edited inside a USD notice, so
        the work happens on the next app update."""
        if self._applying_ns:
            return                                # our own writes
        try:
            if any(notice.GetResyncedPaths()):
                self._ns_dirty = True
        except Exception:                         # pragma: no cover - environment specific
            self._ns_dirty = True

    def _on_app_update(self, _event):
        publisher.tick_deferred()
        capture_mod.tick_deferred()
        if not self._ns_dirty or self._applying_ns:
            return
        self._ns_dirty = False
        self._applying_ns = True
        try:
            units = discovery.units()
            for u in units:
                publisher.apply_namespace(u)
            self._units = units
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] namespace refresh failed: {exc}")
        finally:
            self._applying_ns = False

    # ── window ────────────────────────────────────────────────────────────────
    def _show_window(self):
        if self._window is None:
            self._window = ControlWindow(self)
            self._window.deferred_dock_in("Property", ui.DockPolicy.TARGET_WINDOW_IS_ACTIVE)
        self._window.visible = True

    def _toggle_window(self):
        if self._window is None:
            self._show_window()
        else:
            self._window.visible = not self._window.visible

    def _status(self, text, ok=True):
        carb.log_info(f"[econ.camera.control] {text}")
        if self._window is not None:
            self._window.set_status(text, ok)

    def _note(self, unit_path, group_key, text, ok=True):
        """Show a message under the group's buttons and in the status line."""
        if self._window is not None and group_key:
            self._window.set_group_note(unit_path, group_key, text, ok)
        self._status(text, ok)

    # ── what the window shows ─────────────────────────────────────────────────
    def refresh(self):
        self._units = discovery.units()
        for u in self._units:
            publisher.apply_namespace(u)
        if self._window is not None:
            self._window.populate()
        all_u, ros_u, graphs = discovery.diagnostics()
        if not all_u:
            self._status("No e-con camera found. Add one from Create > Sensors, then Refresh.", False)
        elif not ros_u:
            self._status(f"{all_u} camera(s) found, none with a ROS variant -- rebuild the "
                         "twin with a ros: block.", False)
        else:
            self._status(f"{all_u} camera(s), {ros_u} with ROS, {graphs} graph(s) composed.")
        return self._units

    def _cached_units(self):
        """The discovered units, re-discovered if their prims have expired."""
        if self._units and not all(discovery.alive(u) for u in self._units):
            self._units = []
            self._preview.forget()
            self._live = {}
        if not self._units:
            self._units = discovery.units()
        return self._units

    def _pick(self, unit_paths):
        units = self._cached_units()
        if not unit_paths:
            return units
        want = set(unit_paths)
        return [u for u in units if u.path in want]

    def list_cameras(self):
        """One entry per camera in the stage:

            {name, model, path, namespace, has_ros, has_projector, projector_on, ...,
             groups: [{key, label, sensors, outputs, choices, publishing, gain}]}

        A stereo pair is one group: its two eyes are always streamed together.
        """
        out = []
        for u in self._cached_units():
            publisher.apply_namespace(u)
            groups = []
            for key, label, sensor_ids in discovery.sensor_groups(u):
                groups.append({"key": key, "label": label, "sensors": sensor_ids,
                               "outputs": self._outputs_of(u, sensor_ids),
                               "choices": self._choices_of(u, sensor_ids),
                               "publishing": self.camera_publishing(u.path, key),
                               "gain": self._gain_of(u, sensor_ids)})
            # the model is not repeated when the prim is already named after it
            model = "" if u.model.lower().replace(" ", "") in \
                u.prim.GetName().lower().replace("_", "").replace(" ", "") else u.model
            out.append({"name": u.prim.GetName(), "model": model, "path": u.path,
                        "namespace": u.namespace, "has_ros": u.has_ros_variant,
                        "has_projector": bool(u.info.projectors),
                        "projector_on": discovery.projector_on(u),
                        "isp_available": _isp_supported(),
                        "pipeline_available": capture_mod.sensor_pipeline_available()[0],
                        "raw_route": capture_mod.raw_route(),
                        "config_path": u.info.config_path,
                        "config_issue": u.info.config_issue,
                        "groups": groups})
        return out

    def _tick_hint(self, unit, sensor_ids):
        """The tick boxes this camera group actually has, for a "nothing ticked" message:
        an IR pair offers pseudo depth and rectified, the RGB camera its ISP colour."""
        labels = [label.split(" (")[0] for _key, label, _tip in self._choices_of(unit, sensor_ids)]
        if not labels:
            return "an output"
        return labels[0] if len(labels) == 1 else ", ".join(labels[:-1]) + " or " + labels[-1]

    def _choices_of(self, unit, sensor_ids):
        """The output tick boxes for a group: [(key, label, tooltip)]. The GT outputs have
        no box: they are published for every camera by the global button."""
        out = []
        outs = set(self._outputs_of(unit, sensor_ids))
        if "pseudo_depth" in outs:
            out.append(("pseudo_depth", "pseudo depth (simulated stereo)",
                        "The device's own stereo depth: disparity limits, a minimum "
                        "distance, and gaps where the matcher finds nothing. Not the GT "
                        "depth topic."))
        if "rectified" in outs:
            out.append(("rectified", "IR rectified",
                        "The sensor's own image, rectified into the device's geometry: "
                        "previewed here, published as 32FC1 code values, saved as a "
                        "16-bit PNG. The RAW behind it has its own button above."))
        if "isp" in outs:
            out.append(("isp", "colour (ISP output)",
                        "The colour image from the RGB sensor's RAW through a simple ISP: "
                        "demosaic, colour matrix, white balance, gamma -- no denoise, "
                        "sharpening or tone mapping. Launch with ECON_ISP=nvidia to see "
                        "the ISP program Isaac Sim runs instead (NVIDIA's example, tuned "
                        "for another sensor, so its colours differ), or add "
                        "ECON_ISP_PROGRAM=<file.ispprg> for your own. It runs on a camera of its "
                        "own, so the twin's GT image topic is unchanged."))
        return out

    def _outputs_of(self, unit, sensor_ids):
        """The outputs these sensors offer: what the twin's graphs publish, plus what this
        extension computes from the sensor pipeline."""
        cams = discovery.sensor_camera_paths(unit)
        graphs = discovery.sensor_graphs(unit)
        found = []
        for sid in sensor_ids:
            g = graphs.get(cams.get(sid))
            if g is not None:
                found += list(discovery.graph_outputs(g))
        order = {"image": 0, "camera_info": 1, "depth": 2, "points": 3,
                 "raw": 4, "rectified": 5, "isp": 6, "pseudo_depth": 7}
        baked = set(found) or ({"image", "camera_info"} if unit.has_ros_variant else set())
        derived = set()
        for sid in sensor_ids:
            derived |= self._derived_for(unit, sid)
        if any(g.pseudo_depth_template and set(sensor_ids) >= {
                s.id for s in (g.left, g.right) if s} for g in unit.info.groups):
            derived.add("pseudo_depth")
        return sorted(baked | derived, key=lambda k: (order.get(k, 9), k))

    def _derived_for(self, unit, sensor_id):
        """What this extension computes from one sensor: rectified where the twin declares
        the geometry, isp for a colour sensor. RAW is saved, never published."""
        sen = next((s for s in unit.sensors if s.id == sensor_id), None)
        if sen is None or not sen.raw:
            return set()
        if not capture_mod.sensor_pipeline_available()[0]:
            return set()
        keys = set()
        if sen.rectified:
            keys.add("rectified")
        if str(sen.raw.get("cfa", "")).upper() not in ("MONO", "NONE", "Y"):
            keys.add("isp")
        return keys

    def topic_preview(self):
        """[(topic, publishing)] for every camera, read back from the graph nodes and from
        the streams this extension runs."""
        rows = {}
        for u in self._cached_units():
            live = self._live.get(u.path, set())
            cams = discovery.sensor_camera_paths(u)
            graphs = discovery.sensor_graphs(u)
            for sid, cam in cams.items():
                g = graphs.get(cam)
                outs = discovery.graph_outputs(g) if g is not None else {}
                nodes = discovery.publisher_nodes(g) if g is not None else {}
                for key in outs:
                    if key not in publisher.GT_OUTPUTS:
                        continue
                    node = nodes.get(key)
                    on = bool(u.ros_enabled and node is not None
                              and discovery.node_enabled(node))
                    for t in publisher.topics(u, [sid], [key]):
                        rows[t] = on
            for t, node in publisher.extra_topics(u):        # ground-truth depth camera
                rows[t] = bool(u.ros_enabled and node is not None and discovery.node_enabled(node))
            for key, _label, sensor_ids in discovery.sensor_groups(u):
                if any(g.name == key and g.pseudo_depth_template for g in u.info.groups):
                    t = stream.topic_name(u.namespace, key, "pseudo_depth")
                    rows[t] = rows[stream.info_topic_name(t)] = f"{key}:pseudo_depth" in live
                for sid in sensor_ids:
                    for derived in self._derived_for(u, sid):
                        t = stream.topic_name(u.namespace, sid, derived)
                        rows[t] = f"{key}:{derived}" in live
                        if derived in WITH_CAMERA_INFO:      # published beside the image
                            rows[stream.info_topic_name(t)] = rows[t]
        return sorted(rows.items())

    def set_projector(self, unit_path, on):
        for u in self._pick([unit_path]):
            n = discovery.set_projector(u, on)
            lights = len(list(discovery.scene_lights(u.prim.GetStage())))
            self._status(f"{u.prim.GetName()}: projector {'on' if on else 'off'}"
                         + ("" if n else " (already)")
                         + (f" -- the other {lights} light(s) held at 0 while it is on, so "
                            f"the dots are not washed out" if on and lights else
                            " -- scene lights back as they were" if lights else ""))

    # ── camera config and gain ────────────────────────────────────────────────
    @staticmethod
    def _gain_of(unit, sensor_ids):
        """The gain slider for these sensors, or None when the config gives them no gain.
        Sensors that share a gain group (a stereo pair) share one slider."""
        sens = [s for s in unit.sensors if s.id in sensor_ids and s.raw and s.gain]
        if not sens:
            return None
        s = sens[0]
        lo, hi, _default = camera_config.gain_range(s)
        code = camera_config.gain_code(s)
        try:
            g = camera_config.params_at(s, code)["gain"]
        except Exception:                          # a config without noise tables
            g = {"code": code, "realized": None, "interpolated": False}
        return {"group": camera_config.gain_group(s), "min": lo, "max": hi, "code": code,
                "realized": g.get("realized"), "interpolated": g.get("interpolated")}

    def load_config(self, unit_path, path):
        """Use this camera config for this camera."""
        try:
            camera_config.choose(unit_path, path)
        except Exception as exc:
            self._status(f"Camera config not loaded: {exc}", False)
            return False
        self._units = []
        live = self._preview.captures.pop(unit_path, None)
        if live is not None:                   # built from the old config: rebuilt on demand
            try:
                live.release()
            except Exception:                  # pragma: no cover - environment specific
                pass
        self.refresh()
        self._status(f"Camera config loaded: {os.path.basename(path)}")
        return True

    def set_gain(self, unit_path, sensor_ids, code):
        """Set the gain code of these sensors' gain group; a running pipeline uses it from
        the next frame."""
        unit = next((u for u in self._cached_units() if u.path == unit_path), None)
        if unit is None:
            return None
        sens = [s for s in unit.sensors if s.id in sensor_ids and s.gain]
        if not sens:
            return None
        group = camera_config.gain_group(sens[0])
        lo, hi, _d = camera_config.gain_range(sens[0])
        code = min(max(float(code), lo), hi)
        camera_config.set_gain(unit_path, group, code)
        members = [s.id for s in unit.sensors if s.gain and camera_config.gain_group(s) == group]
        live = self._preview.captures.get(unit_path)
        applied = live.set_gain(members) if live is not None else {}
        g = camera_config.params_at(sens[0], code)["gain"]
        return {"group": group, "code": code, "realized": g["realized"],
                "interpolated": g["interpolated"], "applied_live": sorted(applied)}

    # ── ROS helpers ───────────────────────────────────────────────────────────
    async def _settle(self):
        """Stop playback and give PhysX a few frames before the stage is recomposed."""
        if publisher.stop_timeline():
            app = omni.kit.app.get_app()
            for _ in range(3):
                await app.next_update_async()

    async def _take_off_air(self, units):
        """Take these cameras off ROS.

        A ROS camera helper only detaches its writer when it computes with
        `inputs:enabled = false`, which needs the timeline playing. So the publishers are
        disabled while playing, given frames to detach, and only then is playback stopped.
        """
        app = omni.kit.app.get_app()
        touched = [u for u in units if u.has_ros_variant and u.ros_enabled]
        for u in touched:
            publisher.set_camera_gt(u, False)       # image, camera_info, depth
            publisher.set_unit_publishers(u, False)  # IMU and TF
        for u in units:
            self._preview.stop_streaming(u.path)
        if touched:
            publisher.play_timeline()
            for _ in range(15):
                await app.next_update_async()
                publisher.tick_deferred()
                capture_mod.tick_deferred()
        await self._quiet_stage()
        return touched

    async def _quiet_stage(self):
        """Stop playback and let in-flight GPU copies finish before a variant changes
        (removing a ROS graph mid-copy crashes the renderer). Returns whether it was
        playing."""
        was_playing = publisher.stop_timeline()
        app = omni.kit.app.get_app()
        for _ in range(6):
            await app.next_update_async()
            publisher.tick_deferred()
            capture_mod.tick_deferred()
        return was_playing

    async def _bridge_async(self):
        """Enable the ROS 2 bridge and confirm it stayed up a few frames later."""
        err = publisher.enable_ros_bridge()
        if err:
            return False, err
        app = omni.kit.app.get_app()
        for _ in range(12):
            await app.next_update_async()
        return publisher.bridge_status()

    # ── the global switch: GT from every camera ──────────────────────────────
    def start_publishing(self, domain=0):
        asyncio.ensure_future(self._start_async(int(domain)))

    async def _start_async(self, domain):
        """Enable ROS on every camera, publish its GT outputs (image, camera_info, depth,
        IMU, TF) and press Play. Computed outputs belong to the per-camera Publish."""
        await self._settle()
        self._units = discovery.units()
        bridge_ok, bridge_msg = await self._bridge_async()
        per_unit, chosen = {}, []
        for u in self._units:
            if not u.has_ros_variant:
                continue
            cams = discovery.sensor_camera_paths(u)
            per_unit[u.path] = {sid: list(publisher.GT_OUTPUTS) for sid in cams}
            chosen.append(u)
        n, done = publisher.start_selection(chosen, per_unit, domain)
        self._gt_all = True
        # the global button now owns the GT topics: a per-camera stop no longer removes them
        self._enabled_here = set()
        for u in chosen:
            if u.ros_enabled:
                publisher.set_unit_publishers(u, True)
        if not n:
            all_u, _ros, _g = discovery.diagnostics()
            self._status("No e-con camera with a ROS variant in the stage."
                         if all_u else "No e-con camera found in the stage.", False)
            return
        self._preview.ensure_renderer_running()     # capture on play, before Play
        publisher.play_timeline()
        if self._window is not None:
            self._window.populate()
            self._window.set_ros_active(True)
        names = ", ".join(f"/{ns}" for _u, ns in done)
        if not bridge_ok:
            self._status(f"ROS set up on {n} camera(s): {names}, but {bridge_msg}.", False)
            return
        self._status(f"GT publishing from {n} camera(s): {names} -- playing. Use a "
                     f"camera's Publish button for pseudo depth, rectified IR or colour; "
                     f"while this is on, stopping one only stops what it ticked.")

    def stop_publishing(self):
        asyncio.ensure_future(self._stop_async())

    async def _stop_async(self):
        """Disable ROS everywhere: computed streams, IMU/TF, then the ROS variant."""
        self._units = discovery.units()
        await self._take_off_air(self._units)
        self._preview.stop_depth_publishing()
        n = publisher.stop(self._units)
        self._live = {}
        self._gt_all = False
        self._enabled_here = set()
        if self._window is not None:
            self._window.populate()
            self._window.set_ros_active(False)
            self._window.refresh_buttons()
        self._status(f"ROS disabled on {n} camera(s); nothing is publishing."
                     if n else "Nothing to stop.", bool(n))

    # ── the per-camera switch: this camera's ticked outputs ──────────────────
    def camera_publishing(self, unit_path, group_key=None):
        """Is this camera (or this group) publishing anything its Publish button started?"""
        live = self._live.get(unit_path, set())
        if group_key is None:
            return bool(live)
        return any(k.startswith(f"{group_key}:") for k in live)

    def toggle_publish(self, unit_path, group_key, sensor_ids, outputs, domain=0):
        """Start, or stop, publishing the ticked outputs of this camera alone."""
        asyncio.ensure_future(self._toggle_async(unit_path, group_key, list(sensor_ids),
                                                 list(outputs), int(domain)))

    async def _toggle_async(self, unit_path, group_key, sensor_ids, outputs, domain):
        units = self._pick([unit_path])
        if not units:
            self._note(unit_path, group_key, "That camera is no longer in the stage.", False)
            return
        unit = units[0]
        live = self._live.setdefault(unit.path, set())
        derived = [o for o in outputs if o in stream.ENCODINGS]
        marks = {f"{group_key}:{o}" for o in derived}
        on = not bool(marks & live)
        if not derived:
            self._note(unit_path, group_key,
                       f"Nothing ticked -- tick {self._tick_hint(unit, sensor_ids)} first. "
                       "(The GT topics are the 'Enable ROS + Publish GT' button, for every "
                       "camera.)", False)
            return
        if on:
            bridge_ok, bridge_msg = await self._bridge_async()
            # unless the global button is on, every other camera goes quiet: Play would
            # otherwise start any camera whose ROS variant is already enabled
            if not self._gt_all:
                others = [u for u in self._units
                          if u.path != unit.path and u.has_ros_variant and u.ros_enabled]
                if others:
                    await self._take_off_air(others)
                    for other in others:
                        self._live.pop(other.path, None)
                    publisher.stop(others)
            was_on = unit.ros_enabled
            publisher.enable_unit(unit, domain)
            # a camera switched off earlier keeps `inputs:enabled = false` on its GT
            # publishers, so they are switched back on explicitly
            publisher.set_camera_gt(unit, True)
            if not was_on:
                self._enabled_here.add(unit.path)
            self._units = discovery.units()
            unit = next((u for u in self._units if u.path == unit_path), unit)
            self._preview.start_streaming(unit, group_key, sensor_ids, derived, domain)
            self._preview.ensure_renderer_running()
            publisher.play_timeline()
            live |= marks
            said = ", ".join(self._pretty(o) for o in derived)
            extra = "" if bridge_ok else f"  BUT {bridge_msg}"
            self._note(unit_path, group_key,
                       f"Publishing {said} on /{unit.namespace}. Press again to stop."
                       + extra, bridge_ok)
        else:
            self._preview.stop_streaming(unit.path, group_key)
            live -= marks
            said = ", ".join(self._pretty(o) for o in derived)
            # if this button switched the camera's ROS on, the last stop switches it off
            # again -- unless the global button holds the GT topics
            if not self._gt_all and unit.path in self._enabled_here and not live:
                await self._take_off_air([unit])
                publisher.stop([unit])
                self._enabled_here.discard(unit.path)
                said += ", and the GT topics this button had started"
                if any(self._live.values()):
                    publisher.play_timeline()    # other cameras are still publishing
            self._note(unit_path, group_key, f"Stopped {said} on /{unit.namespace}.")
        if self._window is not None:
            self._window.refresh_buttons()
            self._window.refresh_topics()

    @staticmethod
    def _pretty(key):
        return {"pseudo_depth": "pseudo depth",
                "rectified": "rectified IR",
                "isp": "colour (ISP)"}.get(key, key)

    # ── live preview, in its own window ───────────────────────────────────────
    def open_preview(self, unit_path, group_key, sensor_ids, outputs=(), domain=0):
        """Open a preview window on this group's ticked outputs. Publishes nothing."""
        asyncio.ensure_future(self._preview_async(unit_path, group_key, list(sensor_ids),
                                                  list(outputs), int(domain)))

    async def _preview_async(self, unit_path, group_key, sensor_ids, outputs, domain=0):
        units = self._pick([unit_path])
        if not units:
            self._status("That camera is no longer in the stage; press Refresh.", False)
            return
        unit = units[0]
        drawable = [o for o in outputs if o in stream.ENCODINGS]
        if not drawable:
            self._note(unit_path, group_key,
                       "Nothing to preview: tick pseudo depth, or IR raw + rectified "
                       "(the rectified half)."
                       + (" (RAW is saved only, never previewed or published.)"
                          if "rectified" in outputs else ""), False)
            return
        try:
            self._preview.show(unit, group_key, sensor_ids, preview=drawable, domain=domain)
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_error(f"[econ.camera.control] preview failed: {exc}")
            self._note(unit_path, group_key, f"Preview failed: {exc}", False)
            return
        if self._window is not None:
            self._window.refresh_topics()

    # ── saving ────────────────────────────────────────────────────────────────
    def save_raw(self, unit_path, sensor_ids, out_dir=None, exposure=None, iso=None,
                 kinds=("raw",), group_key=None):
        """Save one frame of `kinds` (Save RAW)."""
        asyncio.ensure_future(self._save_async(unit_path, list(sensor_ids),
                                               out_dir or DEFAULT_OUT, exposure, iso,
                                               tuple(kinds), group_key))

    def save_selected(self, unit_path, group_key, sensor_ids, outputs, out_dir=None,
                      exposure=None, iso=None):
        """Save one frame of whatever is ticked: rectified IR, colour, pseudo depth."""
        kinds = tuple(o for o in outputs if o in ("rectified", "isp"))
        asyncio.ensure_future(self._save_async(
            unit_path, list(sensor_ids), out_dir or DEFAULT_OUT, exposure, iso, kinds,
            group_key, depth="pseudo_depth" in outputs))

    async def _save_async(self, unit_path, sensor_ids, out_dir, exposure, iso,
                          kinds=("raw",), group_key=None, depth=False):
        """One frame to disk; everything from one press goes into one timestamped folder."""
        units = self._pick([unit_path])
        if not units:
            self._note(unit_path, group_key,
                       "That camera is no longer in the stage; press Refresh.", False)
            return
        unit = units[0]
        exp, film_iso = capture_mod.set_exposure(exposure, iso)
        ok, why = capture_mod.sensor_pipeline_available()
        if not ok and kinds:
            self._note(unit_path, group_key, f"Cannot capture on this build: {why}", False)
            return
        if not kinds and not depth:
            self._note(unit_path, group_key,
                       f"Nothing ticked to save -- tick {self._tick_hint(unit, sensor_ids)}. "
                       "(Use Save RAW for the sensor RAW.)", False)
            return
        saved = []
        stamp_dir = os.path.join(out_dir, time.strftime("%Y%m%d-%H%M%S"))
        stamp = time.strftime("%H%M%S")
        try:
            if depth:
                # pseudo depth needs its render product; one built only for this save is
                # removed again afterwards
                had = (unit.path, group_key) in self._preview.depth
                if not had:
                    self._preview.ensure_depth(unit, group_key)
                app = omni.kit.app.get_app()
                got = None
                for _ in range(180):
                    await app.next_update_async()
                    pd = self._preview.depth.get((unit.path, group_key))
                    got = pd.read() if pd is not None else None
                    if got is not None and got.any():
                        break
                if got is None or not got.any():
                    self._note(unit_path, group_key,
                               "No pseudo-depth frame yet"
                               + ("" if _timeline_playing() else
                                  " -- the timeline is stopped, so nothing is rendering. "
                                  "Press Play (or Enable ROS + Publish) and try again."),
                               False)
                else:
                    dest, files = self._preview.save_depth(unit, group_key, stamp_dir, stamp)
                    if dest:
                        saved.append(("pseudo_depth", dest, files))
                if not had and not self.camera_publishing(unit_path, group_key):
                    self._preview.drop_depth(unit.path, group_key)
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] pseudo depth save: {exc}")
        if not kinds:
            self._report_saved(unit_path, group_key, saved)
            return
        try:
            if unit.path in self._preview.captures:
                # the pipeline is already running: copy its newest frame
                saved += self._preview.save(unit, sensor_ids, out_dir, exp, film_iso,
                                            kinds, stamp_dir=stamp_dir)
            else:
                saved += await self._one_shot(unit, sensor_ids, exp, film_iso, kinds,
                                              stamp_dir)
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_error(f"[econ.camera.control] save failed: {exc}")
            self._note(unit_path, group_key, f"Could not save: {exc}", False)
            return
        self._report_saved(unit_path, group_key, saved)

    def _report_saved(self, unit_path, group_key, saved):
        if not saved:
            self._note(unit_path, group_key,
                       "Nothing saved -- no frame was available yet. Press Play, or wait a "
                       "moment and try again.", False)
            return
        where = os.path.dirname(saved[0][1])
        files = sorted({f for _s, _d, fs in saved for f in fs})
        self._note(unit_path, group_key,
                   f"Saved {', '.join(files[:4])}"
                   + (f" (+{len(files) - 4} more)" if len(files) > 4 else "")
                   + f"  ->  {where}")

    async def _one_shot(self, unit, sensor_ids, exposure, iso, kinds, stamp_dir):
        """Capture and save one frame when no preview is running. The timeline is left as
        it is, so any ROS publishing carries on."""
        cap = capture_mod.Capture([unit], sensor_ids,
                                  os.path.join("/tmp/econ_oneshot", unit.namespace))
        if not cap.sensors:
            raise RuntimeError("none of those sensors declares an econ:raw block")
        cap.build()
        await cap.run_async(1, warmup=6)
        for _ in range(3):                      # the writer can lag a frame or two
            if all(sc.latest(capture_mod.STAGE_RAW) for sc in cap.sensors):
                break
            await cap.run_async(1, warmup=2, clear=False)
        missing = [sc.id for sc in cap.sensors if not sc.latest(capture_mod.STAGE_RAW)]
        if missing:
            raise RuntimeError(
                f"the sensor pipeline wrote nothing for {', '.join(missing)} after 4 "
                f"attempts. This usually clears after opening the preview once; if it "
                f"persists, check the console for CameraIsp / texture errors")
        saved = []
        try:
            for sc in cap.sensors:
                imgs = self._preview._frame_for(sc)[2] if kinds != ("raw",) else {}
                dest, files = sc.snapshot(stamp_dir, exposure=exposure, iso=iso, kinds=kinds,
                                          images=imgs)
                if dest:
                    saved.append((sc.id, dest, files))
        finally:
            cap.release()
        return saved
