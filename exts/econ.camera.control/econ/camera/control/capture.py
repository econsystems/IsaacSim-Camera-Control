"""RAW capture for e-con camera twins.

The twins are plain UsdGeom cameras; the sensor pipeline is attached at runtime from the
twin's `econ:raw` block and the camera config (noise, gain, colour matrix). Nothing about a
particular camera model is in this file.

Pipeline output, one file per stage per frame:

  | stage     | bytes/px | what it is                                    |
  |-----------|----------|-----------------------------------------------|
  | `comp`    | 2        | the RAW: uint16, one channel, MSB-aligned     |
  | `isp`     | 8        | ISP-applied RGBA, uint16 x 4                  |
  | others    | 2-8      | intermediate stages (pruned)                  |

The RAW is only available as a file: the pre-ISP RenderVar cannot be read in-process.

A mono sensor (`econ:raw:cfa = MONO`) gets the same response on all four CFA cells, so its
RAW is already monochrome: no demosaic, and the sidecar says so.

Exposure is scene-wide (`/rtx/post/tonemap/exposureTime`, `filmIso`); per-camera exposure
attributes are ignored by the renderer.
"""
import base64
import glob
import json
import os
import re
import time

import carb

# raw_pipeline_schema is imported lazily: it needs omni.replicator.core, which is not loaded
# yet when Kit starts this extension.

DEPTH_SCHEMA = "OmniSensorDepthSensorSingleViewAPI"
# the pipeline's own cameras (session layer only; see SensorCapture.pipeline_camera)
PIPE_ROOT = "/econ_camera_control/Pipeline"
DEPTH_ANNOTATOR = "DepthSensorDistance"          # the RenderVar name doubles as the annotator
DEPTH_ATTR_PREFIX = "omni:rtx:post:depthSensor:"

STAGE_RAW = "comp"                 # the RAW output stage
STAGE_ISP = "isp"                  # ISP-applied RGBA
RAW_ALIGNMENT = 15                 # companding alignment: data is MSB-aligned in uint16
EXPOSURE_KEY = "/rtx/post/tonemap/exposureTime"
ISO_KEY = "/rtx/post/tonemap/filmIso"
SENSOR_CORE_SCHEMA = "OmniSensorGenericCameraCoreAPI"
SENSOR_EXT = "omni.sensors.nv.camera"
ISP_PROGRAM = "isp_program_example_3848_2168_r16.ispprg"

# Without an ISP program the ISP stage logs an error per sensor per frame on these channels.
ISP_LOG_CHANNELS = ("rtx.cameraisp.plugin",
                    "omni.sensors.nv.camera.cameraisp_generic.plugin")


def quieten_isp_log():
    """Silence the ISP stage's log when this build has no ISP program (its per-frame
    errors then carry no information). Returns (silenced, why)."""
    program, why = isp_program_b64()
    if program:
        return False, "the ISP program is present; its log is left alone"
    try:
        import omni.log
        log = omni.log.get_log()
        for channel in ISP_LOG_CHANNELS:
            log.set_channel_enabled(channel, False, omni.log.SettingBehavior.OVERRIDE)
        carb.log_info(f"[econ.camera.control] ISP log channels silenced "
                      f"({', '.join(ISP_LOG_CHANNELS)}): {why}")
        return True, why
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not silence the ISP log: {exc}")
        return False, f"{exc}"


def preload_sensor_extension():
    """Load the camera-sensor extension at startup. Enabling it later, once ROS graphs
    and their render products exist, crashes Kit."""
    try:
        import omni.kit.app
        from isaacsim.core.utils.extensions import enable_extension
        mgr = omni.kit.app.get_app().get_extension_manager()
        if mgr.is_extension_enabled(SENSOR_EXT):
            return True
        enable_extension(SENSOR_EXT)
        return mgr.is_extension_enabled(SENSOR_EXT)
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not preload {SENSOR_EXT}: {exc}")
        return False


def raw_route():
    """'schema' (Isaac Sim 6.0+, OmniSensorGenericCameraCoreAPI) or 'graph' (5.1, the
    task-node graph). Same sensor model; the graph route has no ISP stage, so colour comes
    from the simple demosaic pipeline there."""
    from pxr import Usd
    try:
        if Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(SENSOR_CORE_SCHEMA) is not None:
            return "schema"
    except Exception:                             # pragma: no cover - environment specific
        pass
    return "graph"


ASSET_ROUTE_MIN_VERSION = (6, 2)


def kit_version():
    """(major, minor) of the running Isaac Sim, or (0, 0) when unknown."""
    try:
        import omni.kit.app
        v = str(omni.kit.app.get_app().get_app_version())
        m = re.match(r"(\d+)\.(\d+)", v)
        return (int(m.group(1)), int(m.group(2))) if m else (0, 0)
    except Exception:                             # pragma: no cover - environment specific
        return (0, 0)


def asset_route_for(stage, unit, sensor):
    """The twin's own render product for this sensor when the asset route is asked for
    (ECON_RAW_ROUTE=asset, Isaac Sim 6.2+, and the twin authors one), else None.

    Default is the clone route: a runtime camera + render product of our own on the
    session layer, which the playbook allows. The asset route puts the camera-sensor
    schema on the twin's camera, and on 6.2 any HdrColor on a render product changes that
    product's LdrColor (the twin's GT image) until the stage is reloaded; before 6.2 it
    stops the camera's ROS topics. Switch the default once NVIDIA fixes that."""
    if os.environ.get("ECON_RAW_ROUTE", "clone").lower() != "asset":
        return None
    if kit_version() < ASSET_ROUTE_MIN_VERSION or raw_route() != "schema":
        return None
    from .raw_pipeline_schema import asset_render_product
    return asset_render_product(stage, sensor.path, unit.path)


def silence_isp_log(why):
    """Silence the ISP stage's per-frame log (its errors then carry no information)."""
    try:
        import omni.log
        log = omni.log.get_log()
        for channel in ISP_LOG_CHANNELS:
            log.set_channel_enabled(channel, False, omni.log.SettingBehavior.OVERRIDE)
        carb.log_info(f"[econ.camera.control] ISP log channels silenced "
                      f"({', '.join(ISP_LOG_CHANNELS)}): {why}")
        return True
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not silence the ISP log: {exc}")
        return False


def sensor_pipeline_available():
    """(available, why not). Every supported build has a route (see raw_route)."""
    try:
        raw_route()
        return True, ""
    except Exception as exc:                      # pragma: no cover - environment specific
        return False, f"could not check for {SENSOR_CORE_SCHEMA}: {exc}"


_ISP_CACHE = None


def isp_program_b64():
    """(the bundled ISP program as base64, "") or (None, why). Isaac Sim 6.2 ships it for
    x86_64 and aarch64, earlier builds for x86_64 only;
    without it only the stages up to the RAW run."""
    global _ISP_CACHE
    if _ISP_CACHE is not None:
        return _ISP_CACHE
    try:
        import omni.kit.app
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension(SENSOR_EXT)
        ext = omni.kit.app.get_app().get_extension_manager().get_extension_path_by_module(SENSOR_EXT)
        if not ext:
            return None, f"{SENSOR_EXT} path unresolved"
        prog = os.environ.get("ECON_ISP_PROGRAM") or os.path.join(ext, "bin", ISP_PROGRAM)
        prog = os.path.expanduser(prog)
        if not os.path.isfile(prog):
            _ISP_CACHE = (None, f"no ISP program at {prog} (before Isaac Sim 6.2 it ships on x86_64 only)")
        else:
            with open(prog, "rb") as f:
                _ISP_CACHE = (base64.b64encode(f.read()).decode("ascii"), "")
        return _ISP_CACHE
    except Exception as exc:                      # pragma: no cover - environment specific
        return None, f"ISP program unavailable: {exc}"


def isp_engine():
    """Which ISP makes the RGB colour output: "simple" (default) or "nvidia".

    simple: a simple ISP on the sensor's RAW -- demosaic (one pixel per 2x2 Bayer cell),
    colour matrix, white balance, gamma (images.simple_isp). Not a production camera ISP:
    no denoise, sharpening or tone mapping.
    nvidia (ECON_ISP=nvidia): the output of an ISP program run by Isaac Sim's camera model.
    By default the example program Isaac Sim ships, which is tuned for another sensor (its
    colours differ); ECON_ISP_PROGRAM=<file.ispprg> runs your own program instead.

    The program is loaded either way where Isaac ships one: the camera model always runs
    its ISP stage, and without a program that stage fails every frame (6.2; the schema has
    no switch to leave it out). With the simple ISP its output is unused."""
    v = os.environ.get("ECON_ISP", "simple").strip().lower()
    return "nvidia" if v == "nvidia" else "simple"


def runtime_params(sensor, code=None):
    """The pipeline parameters for this sensor from its camera config, at the gain
    group's current code (the gain slider) or at `code`."""
    from . import camera_config
    return camera_config.params_at(sensor, code)


def set_exposure(seconds=None, iso=None):
    """Set the scene-wide exposure. Returns what is now in effect, as (seconds, iso)."""
    settings = carb.settings.get_settings()
    if seconds is not None:
        settings.set(EXPOSURE_KEY, float(seconds))
    if iso is not None:
        settings.set(ISO_KEY, float(iso))
    return settings.get(EXPOSURE_KEY), settings.get(ISO_KEY)


# Render products waiting to be destroyed: [product, frames left]. A product is paused at
# once and destroyed a few frames later, so no in-flight GPU copy (e.g. a ROS camera helper)
# reads it after it is freed.
_DOOMED = []
_DESTROY_AFTER = 8


def retire_render_product(rp):
    """Stop this product rendering now; destroy it once the renderer has moved on."""
    if rp is None:
        return False
    _pause_render_product(rp)
    _DOOMED.append([rp, _DESTROY_AFTER])
    return True


def tick_deferred():
    """Call once per app update: destroys the render products whose wait is over."""
    if not _DOOMED:
        return 0
    done = 0
    for entry in list(_DOOMED):
        entry[1] -= 1
        if entry[1] > 0:
            continue
        _DOOMED.remove(entry)
        try:
            if hasattr(entry[0], "destroy"):
                entry[0].destroy()
            done += 1
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] render product not destroyed: {exc}")
    return done


def _pause_render_product(rp):
    """Stop a render product from rendering."""
    ht = getattr(rp, "hydra_texture", None)
    setter = getattr(ht, "set_updates_enabled", None)
    if setter is not None:
        setter(False)
        return True
    return False


def _hide_from_ui(prim):
    """Hide one of our working prims from the viewport camera list and the Stage window."""
    try:
        import omni.usd.editor as editor
        editor.set_hide_in_ui(prim, True)
        editor.set_hide_in_stage_window(prim, True)
        editor.set_no_delete(prim, True)
        return True
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not hide {prim.GetPath()}: {exc}")
        return False


def _safe(name):
    """A prim-name-safe version of a namespace or sensor id."""
    return "".join(c if c.isalnum() or c == "_" else "_" for c in str(name))


def stage_of(path):
    """The pipeline stage a bin belongs to: `0000-comp0.bin` -> `comp`."""
    base = os.path.basename(path)
    if "-" not in base:
        return ""
    return re.sub(r"\d+$", "", base.split("-", 1)[1].replace(".bin", ""))


def bins_of(directory, stage):
    """That stage's bins, by index: `0000-comp0.bin` (schema route) or `graph-comp.bin`
    (graph route)."""
    def idx(p):
        m = re.search(r"(\d+)\.bin$", os.path.basename(p))
        return int(m.group(1)) if m else 0
    return sorted((p for p in glob.glob(os.path.join(directory, "*.bin"))
                   if stage_of(p) == stage or os.path.basename(p) == f"graph-{stage}.bin"),
                  key=idx)


class SensorCapture:
    """One sensor's pipeline and where its files land."""

    def __init__(self, unit, sensor, out_dir, isp_b64):
        self.unit = unit
        self.sensor = sensor
        self.id = sensor.id
        self.size = tuple(int(v) for v in sensor.raw["size"])        # (width, height)
        self.dir = os.path.join(out_dir, unit.namespace, sensor.id)
        self.params = runtime_params(sensor)
        self.out_dir = out_dir
        self.isp_b64 = isp_b64
        self.route = raw_route()
        self.asset_rp = None
        if self.route == "schema":
            self.asset_rp = asset_route_for(unit.prim.GetStage(), unit, sensor)
            if self.asset_rp:
                self.route = "asset"
        self.pipe = None
        self._pipe_cam_path = None
        self._pose = None

    @property
    def is_mono(self):
        return str(self.sensor.raw.get("cfa", "")).upper() in ("MONO", "NONE", "Y")

    def pipeline_camera(self):
        """The camera the sensor pipeline runs on.

        Default: a copy of the sensor camera under PIPE_ROOT on the session layer (never
        saved with the stage), with its own runtime render product, so the twin's camera
        and its GT render product are never changed. The copy follows the sensor's world
        pose (sync_pose). `asset` route (opt-in, 6.2+, see asset_route_for): the twin's
        own camera and render product.
        """
        if self.route == "asset":
            return self.sensor.path
        stage = self.unit.prim.GetStage()
        path = f"{PIPE_ROOT}/{_safe(self.unit.namespace)}_{_safe(self.sensor.id)}"
        src = stage.GetPrimAtPath(self.sensor.path)
        from pxr import Sdf, Usd
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            dst = stage.GetPrimAtPath(path)
            if not (dst and dst.IsValid()):
                if not stage.GetPrimAtPath(PIPE_ROOT).IsValid():
                    scope = stage.DefinePrim(PIPE_ROOT, "Scope")
                    scope.CreateAttribute("econ:control:generated",
                                          Sdf.ValueTypeNames.Bool, custom=True).Set(True)
                    _hide_from_ui(scope)
                dst = stage.DefinePrim(path, src.GetTypeName() or "Camera")
            for schema in src.GetAppliedSchemas():
                try:
                    dst.ApplyAPI(schema)          # lens distortion
                except Exception:                 # pragma: no cover - environment specific
                    pass
            for a in src.GetAttributes():
                name = a.GetName()
                # the pose comes from sync_pose; econ:* and isaac:* would make the copy
                # look like a second sensor or give it a ROS namespace
                if name.startswith("xformOp") or name in ("xformOpOrder", "visibility"):
                    continue
                if name.startswith("econ:") or name.startswith("isaac:"):
                    continue
                if not a.HasAuthoredValue():
                    continue
                type_name = a.GetTypeName()
                if not type_name:                 # unreadable type: nothing to copy
                    carb.log_info(f"[econ.camera.control] {name} on {src.GetPath()} has no "
                                  f"resolvable type; not copied to the pipeline camera")
                    continue
                value = a.Get()
                if value is None:
                    continue
                d = dst.GetAttribute(name)
                if not (d and d.IsValid()):
                    d = dst.CreateAttribute(name, type_name, custom=a.IsCustom())
                if d and d.IsValid():
                    d.Set(value)
            mark = dst.GetAttribute("econ:control:generated")
            if not (mark and mark.IsValid()):
                dst.CreateAttribute("econ:control:generated",
                                    Sdf.ValueTypeNames.Bool, custom=True).Set(True)
            _hide_from_ui(dst)
            self._pipe_cam_path = path
            self.sync_pose()
        return path

    def sync_pose(self):
        """Move the pipeline camera to the sensor camera's world pose (only when changed)."""
        if self.route == "asset" or not self._pipe_cam_path:
            return False
        from pxr import Gf, Usd, UsdGeom
        stage = self.unit.prim.GetStage()
        src = stage.GetPrimAtPath(self.sensor.path)
        dst = stage.GetPrimAtPath(self._pipe_cam_path)
        if not (src and src.IsValid() and dst and dst.IsValid()):
            return False
        m = UsdGeom.Xformable(src).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        if self._pose is not None and Gf.IsClose(m, self._pose, 1e-9):
            return False
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            x = UsdGeom.Xformable(dst)
            op = next((o for o in x.GetOrderedXformOps()
                       if o.GetOpType() == UsdGeom.XformOp.TypeTransform), None)
            if op is None:
                x.ClearXformOpOrder()
                op = x.AddTransformOp()
            op.Set(m)
        self._pose = m
        return True

    def _pipeline(self):
        """Build the pipeline this Isaac Sim can actually run (see raw_route)."""
        tag = os.path.join(self.unit.namespace, self.sensor.id)
        cam = self.pipeline_camera()
        if self.route == "asset":
            from .raw_pipeline_schema import AssetRawPipeline
            # every sensor gets the ISP program, mono included: without one the camera
            # model fails on the product and the twin's GT topics for that camera stop
            # (measured, 6.2). Only a colour sensor's ISP output is read.
            return AssetRawPipeline(
                camera_path=cam, render_product_path=self.asset_rp, params=self.params,
                output_dir=self.out_dir, tag=tag, isp_program_b64=self.isp_b64,
                post_isp=not self.is_mono,
                each_frame_one_file=True, only_last_frame=False)
        if self.route == "graph":
            from .raw_pipeline_graph import GraphRawCamera     # 5.1: no schema to apply
            return GraphRawCamera(camera_path=cam, params=self.params,
                                  output_dir=self.dir, tag=tag, resolution=self.size)
        from .raw_pipeline_schema import RawSensorPipeline     # needs Replicator: lazy
        return RawSensorPipeline(
            camera_path=cam, params=self.params, output_dir=self.out_dir,
            tag=tag, resolution=self.size,
            isp_program_b64=self.isp_b64, each_frame_one_file=True, only_last_frame=False)

    def build(self):
        self.pipe = self._pipeline()
        self.pipe.build()
        if self.route in ("schema", "asset"):
            # one sensor tick per render, so N steps give N frames (session layer: the
            # twin's own camera is never changed in its file)
            stage = self.unit.prim.GetStage()
            prim = stage.GetPrimAtPath(self.pipeline_camera())
            from pxr import Sdf, Usd
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                a = prim.GetAttribute("omni:sensor:tickRate")
                if not a.IsValid():
                    a = prim.CreateAttribute("omni:sensor:tickRate", Sdf.ValueTypeNames.Float)
                a.Set(0.0)
        return self

    def sensor_prim(self):
        return self.unit.prim.GetStage().GetPrimAtPath(self.sensor.path)

    def set_gain(self, code=None):
        """Apply the sensor's current (or the given) gain code to the live pipeline; the
        next frame renders at the new gain."""
        self.params = runtime_params(self.sensor, code)
        if self.pipe is not None and hasattr(self.pipe, "update_params"):
            self.pipe.update_params(self.params)
            # the writer restarts its numbering, so older frames would look current
            self.clear_bins()
        # the graph route has no live update: the next build uses the new parameters
        return self.params["gain"]

    def latest(self, stage):
        """The newest bin of this stage, by modification time (the writer restarts its
        numbering, so the highest index is not always the newest)."""
        got = bins_of(self.dir, stage)
        return max(got, key=os.path.getmtime) if got else None

    def frame_count(self, stage=STAGE_RAW):
        return len(bins_of(self.dir, stage))

    def prune(self, keep_stages=(STAGE_RAW, STAGE_ISP), keep_last=None):
        """Delete the stages not in keep_stages and, with keep_last, all but the newest
        N frames of each kept stage."""
        dropped = 0
        for p in glob.glob(os.path.join(self.dir, "*.bin")):
            if stage_of(p) not in keep_stages:
                os.remove(p)
                dropped += 1
        if keep_last:
            # by modification time, like latest()
            for stage in keep_stages:
                got = sorted(bins_of(self.dir, stage), key=os.path.getmtime)
                for p in got[:-keep_last]:
                    try:
                        os.remove(p)
                        dropped += 1
                    except OSError:
                        pass
        return dropped

    def release(self):
        """Stop this sensor's writer and retire its render product."""
        pipe, self.pipe = self.pipe, None
        if pipe is None:
            return False
        try:
            pipe.set_writing(False)
        except Exception:
            pass
        if self.route == "asset":
            # the twin's own product stays: its schema and RenderVars cannot be removed from
            # a live camera, and the ROS graph renders the same product
            carb.log_info(f"[econ.camera.control] {self.id}: writer stopped")
            return True
        try:
            retire_render_product(getattr(pipe, "_render_product", None))
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] {self.id}: render product not released "
                          f"({exc}); it will keep rendering until the stage is reloaded")
        carb.log_info(f"[econ.camera.control] {self.id}: pipeline released")
        return True

    def clear_bins(self):
        """Delete every bin in this sensor's directory."""
        n = 0
        for p in glob.glob(os.path.join(self.dir, "*.bin")):
            os.remove(p)
            n += 1
        return n

    def snapshot(self, out_dir, exposure=None, iso=None, kinds=("raw",), images=None):
        """Save the newest frame in the device's own formats, with a sidecar.

        raw        headerless uint16 little-endian .raw, packed as the device's tap writes it
                   (`econ:raw:packing`: `direct` code values, or `msb_aligned` raw10 << 6)
        rectified  16-bit PNG, code values shifted into the high bits (value >> 6 = DN)
        isp        8-bit RGB PNG
        """
        from . import images as _im
        dest = os.path.join(out_dir, self.unit.namespace, self.id)
        os.makedirs(dest, exist_ok=True)
        stamp = time.strftime("%H%M%S")
        images = images or {}
        bits = int(self.sensor.raw.get("bitDepth", 10))
        packing = str(self.sensor.raw.get("packing", "msb_aligned"))
        saved = []
        if "raw" in kinds:
            src = self.latest(STAGE_RAW)
            if src:
                container = _im.read_raw(src, *self.size)
                out = _to_device_packing(container, packing, bits)
                out.astype("<u2").tofile(os.path.join(dest, f"{stamp}_raw.raw"))
                saved.append(f"{stamp}_raw.raw")
        if "rectified" in kinds and images.get("rectified") is not None:
            # MSB-aligned so image viewers show it at its real brightness
            shift = 16 - bits
            rect = (images["rectified"].astype("<u2") << shift)
            if _write_png16(os.path.join(dest, f"{stamp}_rectified.png"), rect):
                saved.append(f"{stamp}_rectified.png")
            else:
                rect.tofile(os.path.join(dest, f"{stamp}_rectified.raw"))
                saved.append(f"{stamp}_rectified.raw")
        if "isp" in kinds:
            rgb = images.get("isp")
            if rgb is None and isp_engine() == "simple" and not self.is_mono:
                src = self.latest(STAGE_RAW)              # no preview frame: build it here
                if src:
                    isp_cfg = dict(self.sensor.isp or {})
                    dn = _im.to_code_values(_im.read_raw(src, *self.size), bits)
                    rgb = _im.simple_isp(dn, self.sensor.raw.get("cfa"), bits,
                                         isp_cfg.get("whiteBalance", (1.0, 1.0, 1.0)),
                                         isp_cfg.get("ccm"), isp_cfg.get("gamma", 2.2))
            name = _write_isp(dest, stamp, rgb,
                              self.latest(STAGE_ISP) if isp_engine() == "nvidia" else None,
                              self.size)
            if name:
                saved.append(name)
        if not saved:
            return None, []
        side = _plain(self.sidecar(exposure=exposure, iso=iso, frames=1))
        side["files"] = {k: [n for n in saved if f"_{k}." in n]
                         for k in ("raw", "rectified", "isp")}
        side["rectified"] = {
            "files": side["files"]["rectified"],
            "stored_as": f"code values << {16 - bits}, MSB-aligned in uint16 so a viewer "
                         f"shows it correctly",
            "to_code_value": f"value >> {16 - bits}",
            "geometry": "the device's rectified geometry (econ:rectified)",
        }
        side["raw"]["files"] = side["files"]["raw"]
        side["raw"]["packing"] = packing
        side["raw"]["stored_as"] = (
            f"code values 0-{(1 << bits) - 1}, as the device's `direct` tap writes them"
            if _is_direct(packing) else
            f"raw{bits} << {16 - bits} -- values in the HIGH bits, as the device's tap "
            f"writes them. True DN = value >> {16 - bits}")
        side["isp"]["files"] = side["files"]["isp"]
        path = os.path.join(dest, f"{stamp}_capture.json")
        with open(path, "w") as f:
            json.dump(side, f, indent=2)
        return dest, saved

    # ── the sidecar ───────────────────────────────────────────────────────────
    def sidecar(self, exposure=None, iso=None, frames=None):
        """What a reader needs to interpret the files. For a mono sensor `cfa: MONO` is
        what counts: the renderer's own metadata carries a Bayer token even then."""
        s = self.sensor
        w, h = self.size
        raw = dict(s.raw)
        lens = _lens_model(self.sensor_prim())
        return {
            "format": "econ-raw-capture/1",
            "written": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "unit": {"prim": self.unit.path, "model": self.unit.model,
                     "vendor": self.unit.vendor, "namespace": self.unit.namespace},
            "sensor": {"id": s.id, "model": s.model, "spectrum": s.spectrum,
                       "prim": s.path},
            "raw": {
                "file_stage": STAGE_RAW,
                "files": [os.path.basename(p) for p in bins_of(self.dir, STAGE_RAW)],
                "width": w, "height": h,
                "dtype": "uint16", "channels": 1, "layout": "row-major, no padding",
                "cfa": raw.get("cfa"),
                "demosaic": raw.get("cfa") not in ("MONO", "NONE", "Y"),
                "bit_depth": int(raw.get("bitDepth", 10)),
                "black_level_dn": raw.get("blackLevel"),
                "packing": raw.get("packing"),
                "companding_alignment": RAW_ALIGNMENT,
                "to_code_value": ("value"
                                  if _is_direct(raw.get("packing", ""))
                                  else f"value >> {16 - int(raw.get('bitDepth', 10))}"),
                "note": ("monochrome: every pixel samples the same spectrum, so this RAW "
                         "must NOT be demosaiced and needs no luminance conversion"
                         if raw.get("cfa") in ("MONO", "NONE", "Y") else
                         "Bayer mosaic: demosaic with the stated pattern"),
            },
            "isp": ({"pipeline": "nvidia", "note": "the ISP program the camera model ran (ECON_ISP_PROGRAM, else Isaac Sim's example)",
                     "file_stage": STAGE_ISP, "dtype": "uint16", "channels": 4,
                     "order": "RGBA",
                     "files": [os.path.basename(p) for p in bins_of(self.dir, STAGE_ISP)]}
                    if isp_engine() == "nvidia" and self.isp_b64 else
                    {"pipeline": "simple",
                     "note": "simple ISP: 8-bit RGB at half resolution, one pixel per 2x2 "
                             "Bayer cell, colour matrix, white balance and gamma",
                     "files": []}),
            "route": {"pipeline": self.route,
                      "note": ("the NVIDIA playbook route: OmniSensorGenericCameraCoreAPI on "
                               "the twin's own camera, outputs on its own render product "
                               f"({self.asset_rp})"
                               if self.route == "asset" else
                               "the 6.0 schema route (OmniSensorGenericCameraCoreAPI) on a "
                               "pipeline copy of the camera"
                               if self.route == "schema" else
                               "the 5.1 task-node graph route; same sensor model, no ISP "
                               "stage, so colour comes from the simple demosaic pipeline")},
            "gain": {"code": (self.params.get("gain") or {}).get("code")},
            "exposure": {"seconds": exposure, "film_iso": iso,
                         "scope": "scene-wide (global tonemap); per-camera exposure "
                                  "attributes are ignored by the renderer"},
            "lens": lens,
            "rectified": dict(s.rectified) if getattr(s, "rectified", None) else None,
            "frames_requested": frames,
        }

    def write_sidecar(self, **kw):
        path = os.path.join(self.dir, "capture.json")
        os.makedirs(self.dir, exist_ok=True)
        with open(path, "w") as f:
            json.dump(_plain(self.sidecar(**kw)), f, indent=2)
        return path


def _is_direct(packing):
    return str(packing).strip().lower() in ("direct", "lsb", "lsb_aligned", "unshifted")


def _to_device_packing(container, packing, bit_depth):
    """The pipeline's MSB-aligned container -> what the device's tap stores: `direct`
    code values (0-1023 for 10-bit) or `msb_aligned` (raw10 << 6)."""
    shift = 16 - int(bit_depth)
    return (container >> shift) if (_is_direct(packing) and shift > 0) else container


def _write_png16(path, arr):
    """Lossless 16-bit grayscale PNG carrying exactly these values."""
    try:
        from PIL import Image
        import numpy as np
        Image.fromarray(np.ascontiguousarray(arr.astype("<u2")), mode="I;16").save(path)
        return True
    except Exception as exc:
        carb.log_warn(f"[econ.camera.control] 16-bit PNG unavailable ({exc}); "
                      f"the .raw beside it has the same values")
        return False


def _write_isp(dest, stamp, rgb, isp_bin, size):
    """The ISP-applied colour image as 8-bit PNG (8-bit .raw if PIL is missing)."""
    if rgb is None and isp_bin:
        try:
            from . import images as _im
            rgb = _im.isp_preview(_im.read_isp(isp_bin, *size))
        except Exception:
            rgb = None
    if rgb is None:
        return None
    name = f"{stamp}_isp.png"
    try:
        from PIL import Image
        Image.fromarray(rgb).save(os.path.join(dest, name))
        return name
    except Exception as exc:
        carb.log_warn(f"[econ.camera.control] PNG unavailable ({exc}); writing .raw instead")
        name = f"{stamp}_isp_rgb8.raw"
        rgb.astype("u1").tofile(os.path.join(dest, name))
        return name


def _plain(v):
    """USD values (Gf.Vec2i, Vt.Vec2dArray, Gf.Matrix3d ...) -> plain JSON types."""
    if v is None or isinstance(v, (str, bool, int, float)):
        return v
    if isinstance(v, dict):
        return {k: _plain(x) for k, x in v.items()}
    try:
        return [_plain(x) for x in v]
    except TypeError:
        return float(v) if hasattr(v, "__float__") else str(v)


def _lens_model(prim):
    """The camera's authored lens distortion model and parameters."""
    if not prim or not prim.IsValid():
        return None
    m = prim.GetAttribute("omni:lensdistortion:model")
    if not (m and m.Get()):
        return None
    model = str(m.Get())
    out = {"model": model}
    for a in prim.GetAttributes():
        n = a.GetName()
        if n.startswith(f"omni:lensdistortion:{model}:") and a.HasAuthoredValue():
            v = a.Get()
            out[n.rsplit(":", 1)[1]] = list(v) if hasattr(v, "__len__") else v
    return out


# pseudo-depth templates this session renders: template path -> hydra texture. Kept and
# paused rather than destroyed (destroying a texture removes its render product prim).
_TEMPLATE_TEXTURES = {}


def _set_texture_updates(tex, on):
    h = getattr(tex, "hydra_texture", None)
    setter = getattr(h, "set_updates_enabled", None)
    if setter is not None:
        setter(bool(on))


def forget_template_textures():
    """The stage was replaced: the textures belonged to the old one."""
    _TEMPLATE_TEXTURES.clear()


class PseudoDepth:
    """The twin's simulated stereo depth.

    The twin ships a RenderProduct template carrying the depth-sensor settings (baseline,
    focal length, disparity and distance limits) and the pseudo-depth camera. build() makes
    a real render product on that camera, applies OmniSensorDepthSensorSingleViewAPI to it,
    copies the template's authored settings and enables it. Only authored values are
    copied: `enabled` is left unauthored in the template and defaults to False.
    """

    def __init__(self, unit, group_key, template_path):
        self.unit = unit
        self.group_key = group_key
        self.template_path = template_path
        self.camera_path = None
        self.size = None
        self.rp = None
        self._annot = None
        self.error = ""
        self.on_template = False

    def build(self):
        import omni.replicator.core as rep
        stage = self.unit.prim.GetStage()
        tmpl = stage.GetPrimAtPath(self.template_path)
        if not (tmpl and tmpl.IsValid()):
            self.error = f"no pseudo-depth template at {self.template_path}"
            return self
        cam = tmpl.GetRelationship("camera").GetTargets()
        if not cam:
            self.error = "the pseudo-depth template names no camera"
            return self
        self.camera_path = str(cam[0])
        res_attr = tmpl.GetAttribute("resolution")
        res = res_attr.Get() if (res_attr and res_attr.IsValid()) else None
        self.size = (int(res[0]), int(res[1])) if res else (1080, 720)
        if kit_version() >= ASSET_ROUTE_MIN_VERSION:
            return self._build_on_template(stage, tmpl)
        authored = {a.GetName(): a.Get() for a in tmpl.GetAttributes()
                    if a.GetName().startswith(DEPTH_ATTR_PREFIX) and a.HasAuthoredValue()}
        self.rp = rep.create.render_product(self.camera_path, self.size, force_new=True,
                                            name=f"pseudo_depth_{self.group_key}")
        rp_prim = stage.GetPrimAtPath(self.rp.path if hasattr(self.rp, "path")
                                      else str(self.rp))
        rp_prim.ApplyAPI(DEPTH_SCHEMA)
        for name, value in authored.items():
            attr = rp_prim.GetAttribute(name)
            if attr:
                attr.Set(value)
        rp_prim.GetAttribute(DEPTH_ATTR_PREFIX + "enabled").Set(True)
        self._annot = rep.AnnotatorRegistry.get_annotator(DEPTH_ANNOTATOR)
        self._annot.attach(self.rp)
        carb.log_info(f"[econ.camera.control] pseudo depth on {self.camera_path} "
                      f"{self.size} from {self.template_path}")
        return self

    def _build_on_template(self, stage, tmpl):
        """6.2+: the template IS the depth product (the playbook layout). Switch it on, on
        the session layer, and read it; nothing is created and the twin file is untouched."""
        import omni.replicator.core as rep
        from pxr import Sdf, Usd
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            a = tmpl.GetAttribute(DEPTH_ATTR_PREFIX + "enabled")
            if not (a and a.IsValid()):
                a = tmpl.CreateAttribute(DEPTH_ATTR_PREFIX + "enabled", Sdf.ValueTypeNames.Bool)
            a.Set(True)
        self.on_template = True
        tex = _TEMPLATE_TEXTURES.get(self.template_path)
        if tex is None:
            tex = rep.vp_manager.attach_hydra_texture(self.template_path)
            _TEMPLATE_TEXTURES[self.template_path] = tex
        _set_texture_updates(tex, True)
        self._annot = rep.AnnotatorRegistry.get_annotator(DEPTH_ANNOTATOR)
        self._annot.attach(self.template_path)
        carb.log_info(f"[econ.camera.control] pseudo depth on the twin's template "
                      f"{self.template_path} ({self.camera_path} {self.size})")
        return self

    def intrinsics(self):
        """(fx, fy, cx, cy, width, height) of the depth image: the template's focal length
        in pixels and its resolution (the depth frame is an ideal pinhole)."""
        stage = self.unit.prim.GetStage()
        tmpl = stage.GetPrimAtPath(self.template_path)
        a = tmpl.GetAttribute(DEPTH_ATTR_PREFIX + "focalLengthPixel") if tmpl else None
        if not (a and a.IsValid() and a.Get()) or not self.size:
            return None
        f = float(a.Get())
        w, h = self.size
        return (f, f, w / 2.0, h / 2.0, w, h)

    def read(self):
        """Depth in metres, or None. Invalid pixels come back as 0."""
        if self._annot is None:
            return None
        import numpy as np
        d = np.asarray(self._annot.get_data())
        if d.size == 0:
            return None
        d = d.squeeze().astype("float32")
        return np.where(np.isfinite(d) & (d > 0), d, 0.0)

    def destroy(self):
        """Detach the annotator and retire the render product (on the template route:
        switch the template off and pause its texture -- the prim is the twin's)."""
        if getattr(self, "on_template", False):
            try:
                if self._annot is not None:
                    self._annot.detach()
            except Exception:
                pass
            self._annot = None
            try:
                from pxr import Usd
                stage = self.unit.prim.GetStage()
                tmpl = stage.GetPrimAtPath(self.template_path)
                with Usd.EditContext(stage, stage.GetSessionLayer()):
                    a = tmpl.GetAttribute(DEPTH_ATTR_PREFIX + "enabled")
                    if a and a.IsValid():
                        a.Set(False)
                _set_texture_updates(_TEMPLATE_TEXTURES.get(self.template_path), False)
            except Exception as exc:              # pragma: no cover - environment specific
                carb.log_warn(f"[econ.camera.control] pseudo depth not switched off: {exc}")
            return
        try:
            if self._annot is not None:
                self._annot.detach()
        except Exception:
            pass
        self._annot = None
        rp, self.rp = self.rp, None
        try:
            retire_render_product(rp)
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] pseudo depth not released: {exc}")


class Capture:
    """A RAW capture over one or more units."""

    def __init__(self, units, sensor_ids=None, out_dir=None, want_isp=True):
        self.out_dir = out_dir or os.path.expanduser("~/econ_captures")
        # the ISP program is loaded where it exists whatever isp_engine() picks for colour:
        # the model's ISP stage fails without one
        self.want_isp = want_isp
        self.isp_b64, self.isp_why = None, "not resolved yet"   # resolved in build()
        self.sensors = []
        for u in units:
            for s in u.sensors:
                if not s.raw or (sensor_ids is not None and s.id not in sensor_ids):
                    continue
                self.sensors.append(SensorCapture(u, s, self.out_dir, self.isp_b64))
        self.built = False
        self.frames_done = 0

    def build(self):
        ok, why = sensor_pipeline_available()
        if not ok:
            raise RuntimeError(why)
        # the asset route needs the program whatever is asked: without it the camera model
        # fails on the twin's own product and its GT topics stop (6.2)
        if self.want_isp or any(sc.route == "asset" for sc in self.sensors):
            self.isp_b64, self.isp_why = isp_program_b64()
        else:
            self.isp_b64, self.isp_why = None, "not requested"
        for sc in self.sensors:
            sc.isp_b64 = self.isp_b64
            sc.build()
        if any(sc.route == "asset" for sc in self.sensors) and not self.isp_b64:
            carb.log_warn(f"[econ.camera.control] no ISP program ({self.isp_why}): on the "
                          f"twin's own cameras the camera model then fails, and their GT "
                          f"image topics stop while RAW runs")
        self.built = True
        carb.log_info(f"[econ.camera.control] RAW pipelines on "
                      f"{[sc.id for sc in self.sensors]}")
        return self

    @property
    def route(self):
        return self.sensors[0].route if self.sensors else raw_route()

    def set_writing(self, on):
        for sc in self.sensors:
            if sc.pipe is not None:
                sc.pipe.set_writing(bool(on))

    async def run_async(self, frames, warmup=3, clear=True):
        if self.route == "graph":
            return await self._run_graph(frames, clear)
        return await self._run_schema(frames, warmup, clear)

    async def _run_graph(self, frames, clear=True):
        if clear:
            for sc in self.sensors:
                sc.clear_bins()
        for sc in self.sensors:
            await sc.pipe.capture_async(frames, warmup=3)
        self.frames_done = int(frames)
        return self.frames_done

    async def _run_schema(self, frames, warmup=3, clear=True):
        """Capture `frames` frames; each orchestrator step renders every sensor at once."""
        import omni.replicator.core as rep
        for _ in range(warmup):
            await rep.orchestrator.step_async()          # nothing written while settling
        if clear:
            for sc in self.sensors:
                sc.clear_bins()
        self.set_writing(True)
        for _ in range(int(frames)):
            await rep.orchestrator.step_async()
        self.set_writing(False)
        for _ in range(2):                          # flush the writer
            await rep.orchestrator.step_async()
        self.frames_done = int(frames)
        return self.frames_done

    def finish(self, exposure=None, iso=None, keep_stages=(STAGE_RAW, STAGE_ISP)):
        """Prune the stages nobody asked for and write each sensor's sidecar."""
        out = []
        for sc in self.sensors:
            sc.prune(keep_stages=keep_stages)
            out.append((sc.id, sc.frame_count(), sc.write_sidecar(
                exposure=exposure, iso=iso, frames=self.frames_done)))
        return out

    def sync_poses(self):
        """Move every pipeline camera to its sensor's pose."""
        return sum(1 for sc in self.sensors if sc.sync_pose())

    def release(self):
        """Stop every sensor's pipeline."""
        return sum(1 for sc in self.sensors if sc.release())

    def set_gain(self, sensor_ids=None):
        """Apply each sensor's current gain (camera_config) to its live pipeline."""
        return {sc.id: sc.set_gain() for sc in self.sensors
                if sensor_ids is None or sc.id in sensor_ids}

    def get(self, sensor_id):
        for sc in self.sensors:
            if sc.id == sensor_id:
                return sc
        return None
