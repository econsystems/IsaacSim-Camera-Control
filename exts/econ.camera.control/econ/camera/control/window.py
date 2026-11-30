"""The 'e-con Cameras' control window.

A thin view: every button calls back into the Extension controller (`ctrl`). Labels are
plain ASCII so the viewport font renders them.

Each camera in the stage gets a block: its namespace and projector, and one
row per sensor group (a stereo pair is one row, the colour sensor another). Each row has
its gain slider, Save RAW, the output tick boxes, and Preview / Save / Publish acting on
what is ticked. The ROS buttons at the bottom publish the GT topics of every camera. The
rows come from what each twin declares.
"""
import asyncio
import os

import omni.ui as ui

WINDOW_TITLE = "e-con Cameras"
DEFAULT_OUT = os.path.expanduser("~/econ_captures")

_ACCENT = 0xFFE0A030          # section headers (amber)
_LINK = 0xFF7EC8FF            # topics / links (blue)
_OK = 0xFF9CDCAA              # good status (green)
_ERR = 0xFF6B6BFF             # error status (red)
_MUTE = 0xFF9A9A9A            # secondary text (grey)
_BTN = {"Button": {"border_radius": 4, "padding": 4},
        "Button:hovered": {"background_color": 0xFF4A4A4A}}
_BTN_ACTIVE = {"Button": {"border_radius": 4, "padding": 4, "background_color": 0xFF3A5A3A},
               "Button:hovered": {"background_color": 0xFF4A6A4A}}


class ControlWindow(ui.Window):
    def __init__(self, ctrl, **kwargs):
        super().__init__(WINDOW_TITLE, width=420, height=660, **kwargs)
        self._ctrl = ctrl
        # default to the domain Isaac Sim was launched with
        self._domain = ui.SimpleIntModel(int(os.environ.get("ROS_DOMAIN_ID", "0") or 0))
        self._out_dir = ui.SimpleStringModel(DEFAULT_OUT)
        self._exposure = ui.SimpleFloatModel(0.0)          # 0 = leave the scene as it is
        self._iso = ui.SimpleFloatModel(0.0)
        self._choices = {}        # (unit path, group key) -> {choice key: model}
        self._ticks = {}          # (unit, group, choice) -> ticked, kept across rebuilds
        self._publish_btns = {}   # (unit path, group key) -> its Publish button
        self._group_notes = {}    # (unit path, group key) -> ui.Label under its buttons
        self._projectors = {}     # unit path -> model
        self._gains = {}          # (unit path, group key) -> int model (gain slider)
        self._gain_pending = {}   # (unit path, group key) -> code waiting to be applied
        self._cameras_box = None
        self._topics_box = None
        self._status = None
        self._enable_btn = None
        self.frame.set_build_fn(self._build)

    # ── layout ────────────────────────────────────────────────────────────────
    def _build(self):
        with ui.ScrollingFrame(
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_ON):
            with ui.VStack(spacing=7, height=0, style={"margin_width": 6}):
                ui.Spacer(height=2)
                self._status = ui.Label("Ready.", word_wrap=True,
                                        style={"color": _OK, "font_size": 14})
                ui.Separator(height=2)

                self._section("CAMERAS IN THE STAGE")
                self._button("Refresh list", self._on_refresh,
                             "Scan the stage for e-con cameras (any twin carrying the "
                             "econ contract) and number their namespaces.")
                self._cameras_box = ui.VStack(spacing=6, height=0)

                self._section("ROS 2")
                with ui.HStack(height=24, spacing=6):
                    ui.Label("Domain ID", width=70)
                    ui.IntField(self._domain, width=56)
                    ui.Label(f"(launched with ROS_DOMAIN_ID="
                             f"{os.environ.get('ROS_DOMAIN_ID', 'unset')})", width=0,
                             style={"color": _MUTE, "font_size": 11})
                self._enable_btn = self._button(
                    "Enable ROS + Publish GT", self._on_start,
                    "Publishes the GT topics -- image, camera_info and depth, plus IMU and "
                    "TF -- for EVERY camera in the stage, and starts Play, because playing "
                    "is what publishes. GT is what the renderer gives you: ideal, "
                    "noise-free, straight from the twin's own graphs.\n\n"
                    "While this is on, it OWNS the GT topics: a camera's own Publish adds "
                    "and removes only what is ticked there, and GT keeps running. With it "
                    "off, a camera's Publish switches that camera on by itself, and "
                    "pressing it again takes everything of that camera down, GT included.")
                self._button("Disable ROS", self._on_stop,
                             "Stops everything: the GT topics on every camera, every "
                             "computed stream, IMU and TF. Nothing keeps publishing.")
                self._topics_box = ui.VStack(spacing=1, height=0)

                self._section("CAPTURE SETTINGS")
                with ui.HStack(height=24, spacing=6):
                    ui.Label("Save to", width=70)
                    ui.StringField(self._out_dir)
                with ui.HStack(height=24, spacing=6):
                    ui.Label("Exposure s", width=70)
                    ui.FloatField(self._exposure, width=80)
                    ui.Label("ISO", width=30)
                    ui.FloatField(self._iso, width=70)
                ui.Label("0 keeps whatever the scene has. Exposure and ISO are the scene's "
                         "tonemap: they apply to every camera, not just this one.",
                         height=0, word_wrap=True, style={"color": _MUTE, "font_size": 11})
                ui.Spacer(height=6)
        self.populate()

    def _section(self, text):
        ui.Spacer(height=3)
        ui.Label(text, style={"font_size": 13, "color": _ACCENT})

    def _button(self, text, cb, tooltip="", width=0):
        return ui.Button(text, height=26, width=width, clicked_fn=cb, tooltip=tooltip,
                         style=_BTN)

    # ── state in ──────────────────────────────────────────────────────────────
    def populate(self):
        """Rebuild the camera blocks from the stage, keeping what is ticked."""
        if self._cameras_box is None:
            return
        self._remember_ticks()
        self._cameras_box.clear()
        self._choices = {}
        self._publish_btns = {}
        self._group_notes = {}
        self._projectors = {}
        self._gains = {}
        cameras = self._ctrl.list_cameras()
        live = {c["path"] for c in cameras}
        self._ticks = {k: v for k, v in self._ticks.items() if k[0] in live}
        with self._cameras_box:
            if not cameras:
                ui.Label("None found. Add an e-con camera from Create > Sensors, then "
                         "Refresh.", height=16, style={"color": _MUTE}, word_wrap=True)
            for cam in cameras:
                self._camera_block(cam)
        self.refresh_topics()

    def _remember_ticks(self):
        """Snapshot the tick boxes so a rebuild can restore them."""
        for (path, gkey), models in self._choices.items():
            for ckey, m in models.items():
                self._ticks[(path, gkey, ckey)] = m.get_value_as_bool()

    def _camera_block(self, cam):
        """One camera: namespace, a row per sensor group, projector."""
        with ui.CollapsableFrame(f"{cam['name']}   {cam['model']}", collapsed=False,
                                 height=0):
            with ui.VStack(spacing=5, height=0, style={"margin_width": 4}):
                ui.Label(f"namespace /{cam['namespace']}"
                         + ("" if cam["has_ros"] else "   (no ROS variant)"),
                         height=14, style={"color": _MUTE if cam["has_ros"] else _ERR})
                self._config_row(cam)
                if cam.get("raw_route") == "graph":
                    ui.Label("This Isaac Sim (5.1) builds the sensor pipeline as a "
                             "task-node graph: same RAW, same noise, no ISP stage -- so "
                             "colour comes from the simple demosaic pipeline.",
                             height=0, word_wrap=True,
                             style={"color": _MUTE, "font_size": 11})
                for group in cam["groups"]:
                    self._group_row(cam, group)
                if cam["has_projector"]:
                    m = ui.SimpleBoolModel(cam["projector_on"])
                    m.add_value_changed_fn(
                        lambda mm, p=cam["path"]: self._ctrl.set_projector(
                            p, mm.get_value_as_bool()))
                    self._projectors[cam["path"]] = m
                    with ui.HStack(height=20, spacing=6):
                        ui.CheckBox(m, width=18)
                        ui.Label("IR dot projector", width=0,
                                 tooltip="On: the two emitters light up, and every other "
                                         "light in the stage is held at intensity 0 -- the "
                                         "sim has no IR band, so scene light would wash the "
                                         "dots out and pseudo depth would find nothing. "
                                         "Off: the projector goes dark and every light is "
                                         "back exactly as you had it (your values are never "
                                         "changed). Turn it on for stereo and pseudo depth, "
                                         "off for RGB: the dots land in the RGB image too.")

    def _config_row(self, cam):
        """Nothing for a supported camera: its sensor model loads by camera model. A camera
        the extension has no sensor model for says so, without the details."""
        if cam.get("config_path"):
            return
        ui.Label("RAW sensor simulation is not available for this camera -- its ground-truth "
                 "topics and the projector work as usual.", height=0, word_wrap=True,
                 tooltip=cam.get("config_issue") or "",
                 style={"color": _MUTE, "font_size": 11})

    def _gain_row(self, cam, group):
        """One gain slider per gain group: a stereo pair shares one, as the device does."""
        g = group.get("gain")
        if not g:
            return
        key = (cam["path"], group["key"])
        m = ui.SimpleIntModel(int(round(g["code"])))
        self._gains[key] = m
        with ui.HStack(height=22, spacing=6, style={"margin_width": 10}):
            ui.Label("Gain", width=34)
            ui.IntSlider(m, min=int(g["min"]), max=int(g["max"]),
                         tooltip="Analog gain code. Preview, Save and the ISP / rectified "
                                 "topics use this code's calibrated signal gain and noise.")
            info = ui.Label(self._gain_text(g), width=130,
                            style={"color": _MUTE, "font_size": 11})

        def changed(mm, c=cam, gr=group, lab=info):
            # applied once the slider rests for 0.3 s (each change rebuilds the sensor model)
            want = mm.get_value_as_int()
            self._gain_pending[key] = want

            async def apply_later():
                await asyncio.sleep(0.3)
                if self._gain_pending.get(key) != want:
                    return                          # moved again; the newer one applies
                res = self._ctrl.set_gain(c["path"], gr["sensors"], want)
                if res:
                    lab.text = self._gain_text(res)
            asyncio.ensure_future(apply_later())
        m.add_value_changed_fn(changed)

    @staticmethod
    def _gain_text(g):
        if g.get("realized") is None:
            return ""
        return (f"x{g['realized']:.2f}" + ("  (interpolated)" if g.get("interpolated")
                                           else "  (measured)"))

    def _group_row(self, cam, group):
        """A stereo pair or a single sensor: gain, Save RAW, the output tick boxes, and
        Preview / Save / Publish acting on what is ticked."""
        key = (cam["path"], group["key"])
        with ui.VStack(spacing=3, height=0):
            ui.Label(group["label"], height=18,
                     tooltip=", ".join(group["sensors"]), style={"color": _ACCENT})
            self._gain_row(cam, group)
            with ui.HStack(height=24, spacing=4, style={"margin_width": 10}):
                self._button("Save RAW (both eyes)" if len(group["sensors"]) > 1
                             else "Save RAW",
                             lambda c=cam, g=group: self._ctrl.save_raw(
                                 c["path"], g["sensors"], self.out_dir(), *self.exposure(),
                                 kinds=("raw",), group_key=g["key"]),
                             "Save one frame of the sensor RAW: headerless .raw in the "
                             "device's own packing, plus a sidecar saying how to read it. "
                             "RAW is never published or previewed -- it is validation "
                             "data, and nothing subscribes to a Bayer mosaic.")
                ui.Spacer()
            choices = group.get("choices") or []
            models = {}
            with ui.VStack(spacing=2, height=0, style={"margin_width": 10}):
                if not choices:
                    ui.Label("nothing this extension can compute for these sensors",
                             height=14, style={"color": _MUTE, "font_size": 11})
                for ckey, label, tip in choices:
                    m = ui.SimpleBoolModel(self._ticks.get(key + (ckey,), True))
                    models[ckey] = m
                    with ui.HStack(height=20, spacing=6):
                        ui.CheckBox(m, width=18)
                        ui.Label(label, width=0, tooltip=tip)
            self._choices[key] = models
            with ui.HStack(height=24, spacing=4, style={"margin_width": 10}):
                previewable = cam.get("pipeline_available", True)
                self._button("Preview",
                             lambda c=cam, g=group: self._ctrl.open_preview(
                                 c["path"], g["key"], g["sensors"],
                                 self.chosen(c["path"], g["key"]), self.domain()),
                             "Watch the ticked outputs in their own window, live. It "
                             "publishes nothing. Close it with the window's X.")
                self._button("Save",
                             lambda c=cam, g=group: self._ctrl.save_selected(
                                 c["path"], g["key"], g["sensors"],
                                 self.chosen(c["path"], g["key"]), self.out_dir(),
                                 *self.exposure()),
                             "Save ONE frame of the ticked outputs and stop. Nothing is "
                             "left rendering afterwards.")
                btn = ui.Button(self._publish_label(group), height=26, style=_BTN,
                                tooltip="Publish the ticked outputs for THIS camera, and "
                                        "press again to stop them. The GT topics are the "
                                        "Enable / Disable buttons below, for every camera.",
                                clicked_fn=lambda c=cam, g=group: self._ctrl.toggle_publish(
                                    c["path"], g["key"], g["sensors"],
                                    self.chosen(c["path"], g["key"]), self.domain()))
                self._publish_btns[key] = btn
                self._style_publish(key, group.get("publishing"))
                if not previewable:
                    ui.Label("(no sensor pipeline on this build)", width=0,
                             style={"color": _MUTE, "font_size": 11})
            # feedback for this row's buttons
            note = ui.Label("", height=0, word_wrap=True,
                            style={"color": _MUTE, "font_size": 11})
            self._group_notes[key] = note

    @staticmethod
    def _publish_label(group):
        return "Stop publishing" if group.get("publishing") else "Publish"

    def _style_publish(self, key, on):
        """Label and colour of a Publish button from its state."""
        btn = self._publish_btns.get(key)
        if btn is None:
            return
        btn.text = "Stop publishing" if on else "Publish"
        btn.set_style(_BTN_ACTIVE if on else _BTN)

    def refresh_buttons(self):
        """Redraw every Publish button from what the controller says is live."""
        for (path, gkey), _btn in list(self._publish_btns.items()):
            self._style_publish((path, gkey),
                                self._ctrl.camera_publishing(path, gkey))

    def refresh_topics(self):
        """List the topics that are being published right now."""
        if self._topics_box is None:
            return
        self._topics_box.clear()
        live = [t for t, on in self._ctrl.topic_preview() if on]
        with self._topics_box:
            if not live:
                ui.Label("nothing is publishing. Enable ROS + Publish for the GT topics, "
                         "or a camera's Publish button for what it computes.",
                         height=0, word_wrap=True, style={"color": _MUTE, "font_size": 11})
                return
            ui.Label(f"{len(live)} topic(s) being published:", height=0, word_wrap=True,
                     style={"color": _MUTE, "font_size": 11})
            for t in live:
                ui.Label(t, height=14, style={"color": _LINK})

    # ── state out ─────────────────────────────────────────────────────────────
    def chosen(self, unit_path, group_key):
        """The ticked outputs for this group -- what Preview, Save and Publish act on."""
        models = self._choices.get((unit_path, group_key), {})
        return [k for k, m in models.items() if m.get_value_as_bool()]

    def out_dir(self):
        return self._out_dir.get_value_as_string() or DEFAULT_OUT

    def exposure(self):
        return (self._exposure.get_value_as_float() or None,
                self._iso.get_value_as_float() or None)

    def domain(self):
        return self._domain.get_value_as_int()

    def set_group_note(self, unit_path, group_key, text, ok=True):
        """One line under that group's buttons: where a file went, or why it did not."""
        note = self._group_notes.get((unit_path, group_key))
        if note is not None:
            note.text = text
            note.style = {"color": _OK if ok else _ERR, "font_size": 11}

    def set_status(self, text, ok=True):
        if self._status is not None:
            self._status.text = text
            self._status.style = {"color": _OK if ok else _ERR, "font_size": 14}

    def set_ros_active(self, active):
        if self._enable_btn is not None:
            self._enable_btn.set_style(_BTN_ACTIVE if active else _BTN)

    # ── button handlers ───────────────────────────────────────────────────────
    def _on_refresh(self):
        self._ctrl.refresh()

    def _on_start(self):
        self._ctrl.start_publishing(self.domain())

    def _on_stop(self):
        self._ctrl.stop_publishing()
