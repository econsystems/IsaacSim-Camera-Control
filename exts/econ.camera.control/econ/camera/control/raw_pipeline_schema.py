"""RAW sensor pipeline on a camera, through OmniSensorGenericCameraCoreAPI (Isaac Sim 6.0+).

The schema runs the sensor model inside the renderer: colour correction -> CFA -> noise ->
companding. RawSensorPipeline applies it to a camera, writes the calibrated parameters as
`omni:sensor:core:*` attributes, and creates a render product requesting the pipeline's
input (HdrColor) and RAW output (OmniCameraSensorPreIsp) RenderVars.

The RAW cannot be read as a Replicator annotator; the renderer's introspection writer
writes each stage to files instead (`<output_dir>/<tag>/NNNN-<stage>N.bin`), switched with
set_writing().

params (from camera_config.params_at): ccm {Rr..Bb}, cfa_semantic, cfa_maximal_value,
dark_sigma, hdrcomb, r, and optionally mono_response.
"""
import os

import omni.replicator.core as rep
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import Sdf, Usd, UsdRender

from .cfa_utils import IDENTITY_CCM, cfa_vectors, is_mono, semantic_token


def _log(msg):
    try:
        import carb
        carb.log_info(f"[econ.camera.control] {msg}")
    except Exception:
        pass


ATTR_PREFIX = "omni:sensor:core:"
MODEL_TOKENS = {
    "omni:sensor:modelName":    "CameraCore",
    "omni:sensor:modelVendor":  "NVIDIA",
    "omni:sensor:marketName":   "Generic",
    "omni:sensor:modelVersion": "0.0.0",
}
AOV_HDR_IN = "HdrColor"                # the pipeline's input
AOV_RAW = "OmniCameraSensorPreIsp"     # RAW output (post-companding, pre-ISP)


class RawSensorPipeline:
    def __init__(self, camera_path, params, output_dir, tag, resolution=(1920, 1200),
                 each_frame_one_file=True, only_last_frame=True, isp_program_b64=None):
        """isp_program_b64: the ISP program (x86_64 only); without it only the stages up
        to the RAW produce output."""
        self.camera_path = camera_path
        self.params = params
        self.tag = tag
        self.resolution = resolution
        self.each_frame_one_file = each_frame_one_file
        self.only_last_frame = only_last_frame
        self.isp_program_b64 = isp_program_b64
        self._render_product = None
        self._writing = False
        # one directory per sensor: introspection names files by stage only
        self._eye_dir = os.path.join(output_dir, tag)
        os.makedirs(self._eye_dir, exist_ok=True)

    def build(self):
        enable_extension("omni.sensors.nv.camera")
        stage = omni.usd.get_context().get_stage()
        cam_prim = stage.GetPrimAtPath(self.camera_path)
        if not cam_prim.IsValid():
            raise RuntimeError(f"camera prim not found: {self.camera_path}")
        # the schema and its attributes on the session layer: never saved with the stage
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self._apply_schema(cam_prim)
            self._set_attributes(cam_prim, self.params)
        # force_new: a render product of our own, never one shared with a ROS graph. Kit
        # keeps its render-product prims itself (6.2: in the root layer, like the viewport's)
        self._render_product = rep.create.render_product(self.camera_path, self.resolution,
                                                         force_new=True)
        rp_path = self._render_product.path
        # requesting these RenderVars is what makes the sensor pipeline run. They go where
        # Kit keeps its render products (it mirrors them into /Render/Vars itself); on the
        # session layer the camera ISP picks its in-place output task and fails every frame
        # (measured, 6.2)
        self._add_rendervar(stage, rp_path, AOV_HDR_IN)
        self._add_rendervar(stage, rp_path, AOV_RAW)
        _log(f"[{self.tag}] sensor pipeline ready "
             f"(r={self.params['r']:.4f}, dark_sigma={self.params['dark_sigma']:.4f})")
        self.set_writing(False)
        return self

    def set_writing(self, on: bool):
        """Switch the introspection writer on or off (session layer)."""
        self._writing = on
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(self.camera_path)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self._write_attr(prim, ATTR_PREFIX + "introspectionOutputFile", bool(on))

    def update_params(self, new_params):
        """Apply new sensor-model values (e.g. a gain change) to the running pipeline."""
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(self.camera_path)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self._set_attributes(prim, new_params, model_only=True)
        self.params = new_params
        _log(f"[{self.tag}] params updated (r={new_params['r']:.4f})")

    # ── internals ─────────────────────────────────────────────────────────────
    def _add_rendervar(self, stage, rp_path, aov_name):
        rp_prim = stage.GetPrimAtPath(rp_path)
        if not rp_prim.IsValid():
            _log(f"[{self.tag}] render product prim invalid at {rp_path}")
            return
        var_path = f"{str(rp_path).rsplit('/', 1)[0]}/Vars/{aov_name}"
        var_prim = stage.GetPrimAtPath(var_path)
        if not var_prim.IsValid():
            var_prim = stage.DefinePrim(var_path, "RenderVar")
            var_prim.CreateAttribute("sourceName", Sdf.ValueTypeNames.String).Set(aov_name)
        ordered = UsdRender.Product(rp_prim).GetOrderedVarsRel()
        if Sdf.Path(var_path) not in ordered.GetTargets():
            ordered.AddTarget(Sdf.Path(var_path))

    def _apply_schema(self, prim):
        # apiSchemas metadata written directly, independent of schema registration timing
        layer = prim.GetStage().GetEditTarget().GetLayer()
        spec = layer.GetPrimAtPath(prim.GetPath()) or Sdf.CreatePrimInLayer(layer, prim.GetPath())
        schemas = spec.GetInfo("apiSchemas")
        prepended = list(schemas.prependedItems) if isinstance(schemas, Sdf.TokenListOp) else []
        if not isinstance(schemas, Sdf.TokenListOp):
            schemas = Sdf.TokenListOp()
        if "OmniSensorGenericCameraCoreAPI" not in prepended:
            schemas.prependedItems = ["OmniSensorGenericCameraCoreAPI"] + prepended
            spec.SetInfo("apiSchemas", schemas)
        for name, value in MODEL_TOKENS.items():
            attr = prim.GetAttribute(name)
            if not attr.IsValid():
                attr = prim.CreateAttribute(name, Sdf.ValueTypeNames.String)
            attr.Set(value)

    def _set_attributes(self, prim, p, model_only=False):
        ccm = p["ccm"]
        # The colour stage runs before the CFA, so on a mono sensor a colour matrix would
        # reweight what its single channel sees: mono gets the identity. A scaled identity
        # (s x I) is kept -- that is how analog gain is applied.
        if is_mono(p["cfa_semantic"]):
            s = ccm["Rr"]
            scaled_identity = s > 0 and all(
                abs(ccm[a + b] - s * IDENTITY_CCM[a + b]) <= 1e-9 * max(1.0, s)
                for a in "RGB" for b in "rgb")
            if not scaled_identity:
                _log(f"[{self.tag}] mono sensor: colour matrix replaced by identity")
                ccm = IDENTITY_CCM
        attrs = {
            "colorCorrectionOutputFloat16":   True,
            "colorCorrectionMatrixRr": ccm["Rr"], "colorCorrectionMatrixRg": ccm["Rg"],
            "colorCorrectionMatrixRb": ccm["Rb"], "colorCorrectionMatrixGr": ccm["Gr"],
            "colorCorrectionMatrixGg": ccm["Gg"], "colorCorrectionMatrixGb": ccm["Gb"],
            "colorCorrectionMatrixBr": ccm["Br"], "colorCorrectionMatrixBg": ccm["Bg"],
            "colorCorrectionMatrixBb": ccm["Bb"],
            "colorCorrectionWhiteBalance":    [1.0, 1.0, 1.0],
            # per-cell response vectors; for MONO all four cells are equal (cfa_utils)
            **cfa_vectors(p["cfa_semantic"], mono_response=p.get("mono_response")),
            # the plugin rejects a MONO token, so mono is given a Bayer token here; the
            # vectors above are what make it monochrome
            "colorFilterArrayCfaSemantic":    semantic_token(p["cfa_semantic"]),
            "colorFilterArrayMaximalValue":   p["cfa_maximal_value"],
            "colorFilterArrayFlipHorizontal": False,
            "colorFilterArrayFlipVertical":   False,
            "noiseDarkShotNoiseGain":         1.0,
            "noiseDarkShotNoiseSigma":        p["dark_sigma"],
            "noiseHdrCombinationData":        p["hdrcomb"],
            "compandingAlignment":            15,
            "compandingPrePedestal":          0,
            "compandingPostPedestal":         0,
            "compandingLinearCompandCoeff":   [[0, 0], [1023, 1023]],
        }
        if not model_only:
            # writer and ISP settings only at build: any write in this namespace rebuilds
            # the sensor model, so a live update leaves them alone
            if self.isp_program_b64:
                attrs["ispSmodelCameraProgram"] = self.isp_program_b64
            attrs.update({
                "introspectionOutputFile":                 True,
                "introspectionOutputFileDirectory":        self._eye_dir + "/",
                "introspectionOutputFileEachFrameOneFile": self.each_frame_one_file,
                "introspectionOutputFileOnlyLastFrame":    self.only_last_frame,
            })
        for short, value in attrs.items():
            self._write_attr(prim, ATTR_PREFIX + short, value)

    @staticmethod
    def _write_attr(prim, name, value):
        attr = prim.GetAttribute(name)            # schema attributes carry their type
        if not attr.IsValid():
            attr = prim.CreateAttribute(name, _infer_sdf_type(value))
        attr.Set(value)


AOV_POST_ISP = "OmniCameraSensorPostIsp"   # ISP output (colour sensors with an ISP program)


def asset_render_product(stage, camera_path, root_path=None):
    """The twin's own RenderProduct for this camera (NVIDIA Rendered Sensor Asset Playbook:
    one authored product per sensing prim), or None. Depth-sensor templates are skipped."""
    from pxr import Usd
    root = stage.GetPrimAtPath(root_path) if root_path else stage.GetPseudoRoot()
    for p in Usd.PrimRange(root):
        if p.GetTypeName() != "RenderProduct" or str(p.GetPath()).startswith("/Render"):
            continue
        if "OmniSensorDepthSensorSingleViewAPI" in p.GetAppliedSchemas():
            continue
        targets = p.GetRelationship("camera").GetTargets() if p.HasRelationship("camera") else []
        if len(targets) == 1 and str(targets[0]) == str(camera_path):
            return str(p.GetPath())
    return None


class AssetRawPipeline(RawSensorPipeline):
    """The playbook's camera-sensor route: the sensor model on the twin's OWN camera and its
    outputs on the twin's OWN render product (Isaac Sim 6.2+).

    Everything is authored on the session layer, so the twin file is never changed and
    nothing is saved with the user's stage. Once built it stays for the session: removing the
    schema or the RenderVars from a live camera breaks that camera's render product until the
    stage is reloaded (measured on 6.0.1 and 6.2), so release() only stops the writer.

    The ROS graph of a 6.2 twin renders this same product, so its GT image keeps flowing --
    provided the ISP program is set: without one the camera model fails on the product and
    the GT topics of that camera stop. Known 6.2 behaviour: while the camera model runs on a
    product, that product's LdrColorSD (the ROS `rgb` image) carries the ISP's in-place
    output instead of the tonemapped colour.

    post_isp: request the ISP's output as a RenderVar (colour sensors; a mono sensor runs
    the ISP only so that its product stays valid).
    """

    def __init__(self, camera_path, render_product_path, params, output_dir, tag,
                 isp_program_b64=None, post_isp=True, **kw):
        stage = omni.usd.get_context().get_stage()
        res = stage.GetPrimAtPath(render_product_path).GetAttribute("resolution").Get()
        super().__init__(camera_path, params, output_dir, tag,
                         resolution=(int(res[0]), int(res[1])),
                         isp_program_b64=isp_program_b64, **kw)
        self.render_product_path = render_product_path
        self.post_isp = bool(post_isp)
        self._hydra_texture = None

    @property
    def _render_product(self):            # read by SensorCapture.release(): never retire it
        return None

    @_render_product.setter
    def _render_product(self, value):
        pass

    def build(self):
        from pxr import Usd
        enable_extension("omni.sensors.nv.camera")
        stage = omni.usd.get_context().get_stage()
        cam_prim = stage.GetPrimAtPath(self.camera_path)
        if not cam_prim.IsValid():
            raise RuntimeError(f"camera prim not found: {self.camera_path}")
        aovs = [AOV_HDR_IN, AOV_RAW] + (
            [AOV_POST_ISP] if (self.isp_program_b64 and self.post_isp) else [])
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            if "OmniSensorGenericCameraCoreAPI" not in cam_prim.GetAppliedSchemas():
                self._apply_schema(cam_prim)
            else:
                for name, value in MODEL_TOKENS.items():
                    self._write_attr(cam_prim, name, value)
            self._set_attributes(cam_prim, self.params)
            for aov in aovs:
                self._ensure_rendervar(stage, aov)
        self._ensure_rendering()
        _log(f"[{self.tag}] sensor pipeline on the twin's own product {self.render_product_path} "
             f"(isp={'on' if self.isp_program_b64 else 'off'})")
        self.set_writing(False)
        return self

    def _ensure_rendervar(self, stage, aov):
        """A RenderVar directly beneath the product, added to its orderedVars (playbook)."""
        rp_path = Sdf.Path(self.render_product_path)
        ordered = UsdRender.Product(stage.GetPrimAtPath(rp_path)).GetOrderedVarsRel()
        targets = ordered.GetTargets()
        for t in targets:
            var = stage.GetPrimAtPath(t)
            if var and var.GetAttribute("sourceName").Get() == aov:
                return
        var_path = rp_path.AppendChild(aov)
        var = stage.GetPrimAtPath(var_path)
        if not var.IsValid():
            var = stage.DefinePrim(var_path, "RenderVar")
            var.CreateAttribute("sourceName", Sdf.ValueTypeNames.String).Set(aov)
        ordered.AddTarget(var_path)

    def _ensure_rendering(self):
        """Make sure something renders the product. With the twin's ROS graph running it is
        already rendered (6.2 adopts the authored product) and Replicator hands back that
        texture; otherwise a texture is attached here. Never paused or destroyed: pausing
        a shared texture stops the ROS image, destroying it deletes the twin's prim."""
        try:
            self._hydra_texture = rep.vp_manager.attach_hydra_texture(self.render_product_path)
        except Exception as exc:                  # pragma: no cover - environment specific
            _log(f"[{self.tag}] could not attach a texture to {self.render_product_path}: {exc}")


def _infer_sdf_type(value):
    if isinstance(value, bool):
        return Sdf.ValueTypeNames.Bool
    if isinstance(value, int):
        return Sdf.ValueTypeNames.Int
    if isinstance(value, float):
        return Sdf.ValueTypeNames.Float
    if isinstance(value, str):
        return Sdf.ValueTypeNames.Token
    if isinstance(value, (list, tuple)):
        if not value:
            return Sdf.ValueTypeNames.FloatArray
        first = value[0]
        if isinstance(first, (list, tuple)):
            return Sdf.ValueTypeNames.Float2Array
        if isinstance(first, bool):
            return Sdf.ValueTypeNames.BoolArray
        if isinstance(first, int):
            return Sdf.ValueTypeNames.IntArray
        return Sdf.ValueTypeNames.FloatArray
    raise TypeError(f"cannot infer Sdf type for {type(value).__name__}")
