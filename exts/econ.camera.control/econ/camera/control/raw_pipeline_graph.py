"""RAW sensor pipeline on Isaac Sim 5.1, as an explicit task-node graph.

5.1 has no OmniSensorGenericCameraCoreAPI, so the same sensor model is built as an
OmniGraph chain in the render product's PostRender graph:

    entry -> texture read -> colour correction -> CFA -> noise -> companding -> writer

The CFA vectors come from the sensor's pattern (cfa_utils), so mono sensors stay mono. The
writer appends to `<output_dir>/graph-comp.bin` while enabled. There is no ISP stage on this
route; colour comes from the simple demosaic pipeline in images.py.
"""

import os

import omni.graph.core as og
import omni.replicator.core as rep
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from omni.syntheticdata import SyntheticData, SyntheticDataStage

from .cfa_utils import cfa_vectors, semantic_token

CAMERA_CORE_EXT = "omni.sensors.nv.camera"
NODE_TYPES = {
    "entry": "omni.graph.nodes.GpuInteropRenderProductEntry",
    "tex":   f"{CAMERA_CORE_EXT}.CamTextureReadTaskNode",
    "cc":    f"{CAMERA_CORE_EXT}.ColorCorrectionTaskNode",
    "cfa":   f"{CAMERA_CORE_EXT}.CamCfa2x2EncoderTaskNode",
    "noise": f"{CAMERA_CORE_EXT}.CamGeneralPurposeNoiseTask",
    "com":   f"{CAMERA_CORE_EXT}.CamCompandingTaskNode",
    "writer": f"{CAMERA_CORE_EXT}.CamFileWriterTaskNode",
}


def _log(msg):
    try:
        import carb
        carb.log_info(f"[econ.camera.control] {msg}")
    except Exception:
        pass


def _cfa_cells(params):
    """The four 2x2 cell response vectors for this sensor."""
    vecs = cfa_vectors(params.get("cfa_semantic", "GRBG"),
                       mono_response=params.get("mono_response"))
    return {"CF00": vecs["colorFilterArrayCfaCf00"],
            "CF01": vecs["colorFilterArrayCfaCf01"],
            "CF10": vecs["colorFilterArrayCfaCf10"],
            "CF11": vecs["colorFilterArrayCfaCf11"]}


class GraphRawCamera:
    """One camera's RAW pipeline. The writer node is off until set_writing(True) or
    capture_async(n)."""

    def __init__(self, camera_path, params, output_dir, tag,
                 resolution=(1920, 1200)):
        self.camera_path = camera_path
        self.params = params
        self.output_dir = output_dir
        self.tag = tag                     # e.g. "NetraVis6L_USB/ir_left"
        # node names unique per instance: pipelines on one camera share a PostRender graph
        global _INSTANCE
        _INSTANCE += 1
        self.node_prefix = f"{_safe_prefix(tag)}_{_INSTANCE}"
        self.resolution = resolution
        self._graph = None
        self._rp_path = None
        self._writer_node = None
        self._writing = False
        os.makedirs(output_dir, exist_ok=True)

    def build(self):
        enable_extension(CAMERA_CORE_EXT)
        stage = omni.usd.get_context().get_stage()
        assert stage.GetPrimAtPath(self.camera_path).IsValid(), \
            f"Camera not found: {self.camera_path}"

        # force_new: a render product of our own, never one shared with a ROS graph
        rp = rep.create.render_product(self.camera_path, self.resolution, force_new=True)
        rp_path = rp.path
        self._rp_path = rp_path
        SyntheticData.Get().enable_rendervar(rp_path, "HdrColor")

        # the PostRender graph only exists once the render pipeline has ticked
        rep.orchestrator.step(rt_subframes=1)

        wrapper = SyntheticData.Get().get_graph(SyntheticDataStage.POST_RENDER, rp_path)
        self._graph = wrapper.get_wrapped_graph()

        if self._graph is None or not self._graph.get_path_to_graph():
            raise RuntimeError(f"PostRender graph for {rp_path} not built after one step")

        p = self.params
        os.makedirs(self.output_dir, exist_ok=True)
        raw_file = os.path.join(self.output_dir, "graph-comp.bin")

        px = self.node_prefix
        keys = og.Controller.Keys
        og.Controller.edit(
            self._graph,
            {
                keys.CREATE_NODES: [
                    (f"{px}_entry", NODE_TYPES["entry"]),
                    (f"{px}_tex",   NODE_TYPES["tex"]),
                    (f"{px}_cc",    NODE_TYPES["cc"]),
                    (f"{px}_cfa",   NODE_TYPES["cfa"]),
                    (f"{px}_noise", NODE_TYPES["noise"]),
                    (f"{px}_com",   NODE_TYPES["com"]),
                    (f"{px}_writeRaw", NODE_TYPES["writer"]),
                ],
                keys.CONNECT: self._connections(px),
                keys.SET_VALUES: self._values(px, p, raw_file),
            },
        )
        self._writer_node = og.Controller.node(f"{px}_writeRaw", self._graph)
        self.set_writing(False)
        _log(f"[{self.tag}] pipeline built (r={p['r']:.4f}, "
              f"dark_sigma={p['dark_sigma']:.4f}) writer={raw_file}")
        return self

    def _connections(self, px):
        chain = ["tex", "cc", "cfa", "noise", "com"]
        conns = []
        for sig in ("gpu", "rp", "simTime", "hydraTime"):         # entry -> tex
            conns.append((f"{px}_entry.outputs:{sig}", f"{px}_tex.inputs:{sig}"))
        for a, b in zip(chain, chain[1:]):
            conns += [
                (f"{px}_{a}.outputs:gpu",        f"{px}_{b}.inputs:gpu"),
                (f"{px}_{a}.outputs:rp",         f"{px}_{b}.inputs:rp"),
                (f"{px}_{a}.outputs:simTimeOut", f"{px}_{b}.inputs:simTimeIn"),
                (f"{px}_{a}.outputs:hydraTimeOut", f"{px}_{b}.inputs:hydraTimeIn"),
                (f"{px}_{a}.outputs:dest",       f"{px}_{b}.inputs:src"),
            ]
        # com -> writeRaw
        conns += [
            (f"{px}_com.outputs:gpu",        f"{px}_writeRaw.inputs:gpu"),
            (f"{px}_com.outputs:rp",         f"{px}_writeRaw.inputs:rp"),
            (f"{px}_com.outputs:simTimeOut", f"{px}_writeRaw.inputs:simTimeIn"),
            (f"{px}_com.outputs:hydraTimeOut", f"{px}_writeRaw.inputs:hydraTimeIn"),
            (f"{px}_com.outputs:dest",       f"{px}_writeRaw.inputs:src"),
        ]
        return conns

    def _values(self, px, p, raw_file):
        ccm = p["ccm"]
        cells = _cfa_cells(p)
        return [
            (f"{px}_tex.inputs:aov", "HDR"),
            (f"{px}_cc.inputs:output_float16", True),
            # analog gain is folded into the matrix (linear, before the CFA)
            (f"{px}_cc.inputs:Rr", ccm["Rr"]), (f"{px}_cc.inputs:Rg", ccm["Rg"]), (f"{px}_cc.inputs:Rb", ccm["Rb"]),
            (f"{px}_cc.inputs:Gr", ccm["Gr"]), (f"{px}_cc.inputs:Gg", ccm["Gg"]), (f"{px}_cc.inputs:Gb", ccm["Gb"]),
            (f"{px}_cc.inputs:Br", ccm["Br"]), (f"{px}_cc.inputs:Bg", ccm["Bg"]), (f"{px}_cc.inputs:Bb", ccm["Bb"]),
            (f"{px}_cc.inputs:whiteBalance", [1.0, 1.0, 1.0]),
            (f"{px}_cfa.inputs:CFA_CF00", cells["CF00"]),
            (f"{px}_cfa.inputs:CFA_CF01", cells["CF01"]),
            (f"{px}_cfa.inputs:CFA_CF10", cells["CF10"]),
            (f"{px}_cfa.inputs:CFA_CF11", cells["CF11"]),
            # the plugin takes only Bayer tokens; a mono sensor's identical cells make it mono
            (f"{px}_cfa.inputs:cfaSemantic", semantic_token(p["cfa_semantic"])),
            (f"{px}_cfa.inputs:maximalValue", p["cfa_maximal_value"]),
            (f"{px}_cfa.inputs:flipHorizontal", 0),
            (f"{px}_cfa.inputs:flipVertical", 0),
            (f"{px}_noise.inputs:darkShotNoiseGain", 1.0),
            (f"{px}_noise.inputs:darkShotNoiseSigma", p["dark_sigma"]),
            (f"{px}_noise.inputs:hdrCombinationData", p["hdrcomb"]),
            (f"{px}_com.inputs:Alignment", 15),
            (f"{px}_com.inputs:LinearCompandCoeff", [[0, 0], [1023, 1023]]),
            # one appending file; writing is switched by disabling the node
            (f"{px}_writeRaw.inputs:filename", raw_file),
            (f"{px}_writeRaw.inputs:eachFrameOneFile", False),
            (f"{px}_writeRaw.inputs:onlyLastFrame", False),
        ]

    def set_writing(self, on: bool):
        """Enable or disable the RAW writer node."""
        if self._writer_node is None:
            raise RuntimeError("build() first")
        self._writer_node.set_disabled(not on)
        self._writing = on

    async def capture_async(self, n=1, warmup=3):
        """Write exactly n frames: `warmup` updates with the writer off, then n with it on."""
        import omni.kit.app
        app = omni.kit.app.get_app()
        self.set_writing(False)
        for _ in range(max(0, int(warmup))):
            await app.next_update_async()
        self.set_writing(True)
        for _ in range(max(1, int(n))):
            await app.next_update_async()
        self.set_writing(False)
        return n


_INSTANCE = 0


def _safe_prefix(tag):
    """`NetraVis6L_USB/ir_left` -> `NetraVis6L_USB_ir_left` (a legal node name)."""
    return "".join(c if c.isalnum() or c == "_" else "_" for c in str(tag))
