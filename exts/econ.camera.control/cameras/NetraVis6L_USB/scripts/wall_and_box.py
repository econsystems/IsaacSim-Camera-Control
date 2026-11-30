"""NetraVis6L_USB projector check: a plain grey wall WALL_M in front of the camera and a 0.3 m cube
0.3 m in front of the wall, for seeing the IR dot projector (and pseudo depth) on a known surface.
Run in Window > Script Editor (File > Open > Run) with a NetraVis6L_USB in the stage, then switch the
projector on in the e-con camera control window. Re-run with another WALL_M to move the wall."""
# --- find the NetraVis (self-contained: the Script Editor runs a temp copy of this file)
import omni.usd
from pxr import Usd, UsdGeom


def netravis():
    """(stage, IREmitter prim, IR_Right camera prim) of the first NetraVis in the stage."""
    stage = omni.usd.get_context().get_stage()
    ir = next((p for p in stage.Traverse() if p.GetName() == "IREmitter"
               and p.GetAttribute("info:projector:on_intensity").IsValid()), None)
    assert ir is not None, "no NetraVis in the stage: add one from the Create menu first"
    unit = ir
    while unit.GetParent() and not unit.GetAttribute("econ:unit:model").IsValid() and str(unit.GetParent().GetPath()) != "/":
        unit = unit.GetParent()
    cam = next((p for p in Usd.PrimRange(unit) if p.GetName() == "IR_Right" and p.IsA(UsdGeom.Camera)), None)
    return stage, ir, cam
# ---
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
WALL_M = 1.5                     # wall distance from the camera, metres (try 1.0, 1.5, 2.0, 3.0)
stage, ir, cam = netravis()
cam_pos = UsdGeom.Xformable(cam).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
fwd = Gf.Vec3d(0, 1, 0)          # the asset faces +Y (up +Z), as placed by the Create menu
mat = UsdShade.Material.Define(stage, "/World/ProjectorCheck/Grey")
sh = UsdShade.Shader.Define(stage, "/World/ProjectorCheck/Grey/S"); sh.CreateIdAttr("UsdPreviewSurface")
sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.6, 0.6, 0.6))
sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
for name, size, scale, dist in (("Wall", 1.0, Gf.Vec3f(6, 0.02, 4), WALL_M), ("Box", 0.3, Gf.Vec3f(1, 1, 1), WALL_M - 0.3)):
    c = UsdGeom.Cube.Define(stage, f"/World/ProjectorCheck/{name}"); c.CreateSizeAttr(size)
    x = UsdGeom.Xformable(c); x.ClearXformOpOrder()
    p = cam_pos + fwd * dist + (Gf.Vec3d(0.25, 0, -0.05) if name == "Box" else Gf.Vec3d(0, 0, 0))
    x.AddTranslateOp().Set(p); x.AddScaleOp().Set(scale)
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
print(f"[step 1] wall at {WALL_M} m, box at {WALL_M - 0.3} m in front of IR_Right {tuple(round(v, 3) for v in cam_pos)}")
