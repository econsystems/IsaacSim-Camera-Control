"""Find e-con camera units in the stage and give each one a ROS namespace.

A unit is any prim carrying the econ contract (`econ:schemaVersion` + `econ:unit:sensors`),
read with `econ_twin_contract.discover()`. This module adds what the control window needs:
the ROS variant, the namespace prims, and each sensor's ROS graph.

Namespaces: the base is the unit's `econ:unit:rosNamespace`; units sharing a base are
numbered in prim-path order, the first keeping the bare name (NetraVis6L_USB,
NetraVis6L_USB_01, ...). Each model is numbered independently.
"""
import omni.usd
import carb
from pxr import Sdf, Usd, UsdGeom

from . import econ_twin_contract as contract
from . import camera_config

VSET = "ROS"                       # the variant set the twin ships (Disabled | Enabled)
NS_ATTR = "isaac:namespace"

# Recorded on a camera graph while it is active, so its camera and topics are still known
# once it is deactivated (a deactivated graph has no child nodes to read).
MARK_CAMERA = "econ:control:cameraPrim"
MARK_KEYS = "econ:control:outputKeys"
MARK_TOPICS = "econ:control:outputTopics"


def stage():
    ctx = omni.usd.get_context()
    return ctx.get_stage() if ctx else None


class Unit:
    """One e-con camera in the stage: the contract's view of it plus stage facts."""

    def __init__(self, info, prim):
        self.info = info                       # econ_twin_contract.Unit
        self.prim = prim
        self.path = str(prim.GetPath())
        self.base_ns = info.namespace          # before numbering
        self.namespace = info.namespace        # filled in by assign_namespaces()
        self.index = 0

    @property
    def model(self):
        return (self.info.model or self.prim.GetName()).strip()

    @property
    def vendor(self):
        return (self.info.vendor or "e-con").strip()

    @property
    def sensors(self):
        return self.info.sensors

    @property
    def has_ros_variant(self):
        return VSET in self.prim.GetVariantSets().GetNames()

    @property
    def ros_enabled(self):
        return (self.has_ros_variant
                and self.prim.GetVariantSets().GetVariantSet(VSET).GetVariantSelection() == "Enabled")


def units(stg=None, platform=None):
    """Every econ-contract unit in the stage, numbered, ordered by prim path."""
    stg = stg or stage()
    if stg is None:
        return []
    found = []
    for info in contract.discover(stg, platform, configure=camera_config.attach):
        prim = stg.GetPrimAtPath(Sdf.Path(info.path))
        if prim and prim.IsValid():
            found.append(Unit(info, prim))
    found.sort(key=lambda u: u.path)
    assign_namespaces(found, stg)
    return found


def assign_namespaces(unit_list, stg=None):
    """Number units that share a base namespace in prim-path order: the first keeps the
    bare name, then `_01`, `_02`, ..."""
    by_base = {}
    for u in unit_list:
        base = (_authored(u.prim, "econ:unit:rosNamespace") or u.base_ns or u.prim.GetName())
        u.base_ns = base
        by_base.setdefault(base, []).append(u)
    for base, same in by_base.items():
        for i, u in enumerate(sorted(same, key=lambda x: x.path)):
            u.index = i
            u.namespace = base if i == 0 else f"{base}_{i:02d}"
    return unit_list


def _authored(prim, name):
    a = prim.GetAttribute(name)
    return a.Get() if a and a.HasAuthoredValue() else None


def namespace_prims(unit):
    """Every non-camera prim under the unit that authors `isaac:namespace` (the camera
    body in the baked ROS layer), or [unit prim] if none does. Sensor cameras carry their
    own sensor-level namespace and are excluded."""
    out = []
    for p in Usd.PrimRange(unit.prim, Usd.TraverseInstanceProxies()):
        if p.GetTypeName() == "Camera":
            continue
        a = p.GetAttribute(NS_ATTR)
        if a and a.HasAuthoredValue():
            out.append(p)
    return out or [unit.prim]


def composed_namespace(prim):
    """The namespace parts Isaac prefixes to a topic published from this prim: every
    `isaac:namespace` from the prim up to the root, outermost first."""
    parts = []
    p = prim
    while p and p.IsValid() and p.GetPath() != Sdf.Path.absoluteRootPath:
        a = p.GetAttribute(NS_ATTR)
        if a and a.HasAuthoredValue():
            value = a.Get()
            if value:
                parts.append(str(value))
        p = p.GetParent()
    return list(reversed(parts))


def composed_topics(unit, enabled_only=True):
    """{topic: node path} for every ROS publisher of this unit, named as Isaac names
    it (the node's `inputs:topicName` under its composed namespace)."""
    out = {}
    if not alive(unit):
        return out
    graphs = list(sensor_graphs(unit).items()) + [(None, g) for g in unit_graphs(unit)]
    for cam_path, graph in graphs:
        if not graph or not graph.IsValid() or not graph.IsActive():
            continue
        stage = unit.prim.GetStage()
        for node in graph.GetAllChildren():
            t = node.GetAttribute("node:type")
            t = t.Get() if (t and t.IsValid()) else None
            if not t or "ros2" not in str(t).lower():
                continue
            name = node.GetAttribute("inputs:topicName")
            name = name.Get() if (name and name.HasAuthoredValue()) else None
            if not name:
                continue
            if enabled_only and not node_enabled(node):
                continue
            # the namespace is composed from the CAMERA for a camera publisher, and from
            # the node's own prim otherwise (IMU, TF, clock)
            anchor = None
            if cam_path:
                anchor = stage.GetPrimAtPath(Sdf.Path(cam_path))
            if anchor is None or not anchor.IsValid():
                anchor = node
            parts = composed_namespace(anchor)
            topic = "/" + "/".join(parts + [str(name).strip("/")])
            out[topic] = str(node.GetPath())
    return out


def namespace_target(unit):
    """The prim that should carry the unit's namespace: the ancestor of its sensor
    cameras directly under the unit prim (the camera body, e.g. `Stereo_Camera`). None if
    the cameras sit directly under the unit."""
    cams = [p for p in sensor_camera_paths(unit).values() if p]
    if not cams or not alive(unit):
        return None
    common = Sdf.Path(cams[0])
    for c in cams[1:]:
        common = common.GetCommonPrefix(Sdf.Path(c))
    unit_path = Sdf.Path(unit.path)
    path = common
    while path != Sdf.Path.absoluteRootPath and path.GetParentPath() != unit_path:
        path = path.GetParentPath()
    if path == Sdf.Path.absoluteRootPath or path == unit_path:
        return None                 # the cameras hang straight off the unit: no body prim
    prim = unit.prim.GetStage().GetPrimAtPath(path)
    return prim if (prim and prim.IsValid()) else None


def namespace_prim(unit):
    """The top-most prim carrying the unit's namespace (see namespace_prims)."""
    prims = namespace_prims(unit)
    return min(prims, key=lambda p: len(str(p.GetPath())))


def alive(unit):
    """Is this unit's prim still valid? Prims expire when the stage is reopened (e.g.
    by Save As)."""
    try:
        prim = getattr(unit, "prim", None)
        return bool(prim and prim.IsValid())
    except Exception:                             # pragma: no cover - environment specific
        return False


def sensor_graphs(unit):
    """{camera prim path: OmniGraph prim} for the unit's per-camera ROS graphs,
    deactivated ones included."""
    out = {}
    if not alive(unit):
        return out
    for g in Usd.PrimRange(unit.prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
        if g.GetTypeName() != "OmniGraph":
            continue
        cam = graph_camera_path(g, unit)
        if cam:
            out[cam] = g
    return out


def graph_camera_path(graph_prim, unit=None):
    """The camera a ROS graph drives, or None for a non-camera graph: its render-product
    node's `inputs:cameraPrim` while active, else what remember_graph() recorded, else
    the baked name `ROS2_Camera_<sensor id>`."""
    if graph_prim.IsActive():
        return _render_product_camera(graph_prim)
    a = graph_prim.GetAttribute(MARK_CAMERA)
    if a and a.HasAuthoredValue() and a.Get():
        return a.Get()
    if unit is not None:
        name = graph_prim.GetName()
        cams = sensor_camera_paths(unit)
        for sid in sorted(cams, key=len, reverse=True):     # longest id wins: ir_left != left
            if name.endswith(sid):
                return cams[sid]
    return None


def remember_graph(graph_prim, camera_path=None):
    """Record the graph's camera and topic names on the graph itself (only when they
    change), so they remain known after it is deactivated."""
    if not graph_prim.IsActive():
        return False
    cam = camera_path or _render_product_camera(graph_prim)
    outs = graph_outputs(graph_prim)
    keys = sorted(outs)
    wrote = _set(graph_prim, MARK_CAMERA, Sdf.ValueTypeNames.String, cam)
    wrote |= _set(graph_prim, MARK_KEYS, Sdf.ValueTypeNames.StringArray, keys)
    wrote |= _set(graph_prim, MARK_TOPICS, Sdf.ValueTypeNames.StringArray,
                  [outs[k] for k in keys])
    return wrote


def graph_outputs(graph_prim):
    """{output key: ROS topic name} for a camera graph, from its publisher nodes while
    active, else from what remember_graph() recorded."""
    if graph_prim.IsActive():
        return {key: _topic_name(node, key)
                for key, node in publisher_nodes(graph_prim).items()}
    keys = _array(graph_prim, MARK_KEYS)
    names = _array(graph_prim, MARK_TOPICS)
    return {k: (names[i] if i < len(names) else k) for i, k in enumerate(keys)}


def render_product_node(graph_prim):
    """The graph's IsaacCreateRenderProduct node (whether the camera is rendered at all)."""
    for node in graph_prim.GetAllChildren():
        t = node.GetAttribute("node:type")
        if t and t.Get() == "isaacsim.core.nodes.IsaacCreateRenderProduct":
            return node
    return None


def _render_product_camera(graph_prim):
    node = render_product_node(graph_prim)
    rel = node.GetRelationship("inputs:cameraPrim") if node else None
    targets = rel.GetTargets() if rel else []
    return str(targets[0]) if targets else None


# A graph node's own on/off switch. Deactivating a prim does not stop a ROS camera helper
# that is already running; `inputs:enabled = false` does (it also stops the render product
# from being created). The baked layer leaves it unauthored, i.e. on.
ENABLED_ATTR = "inputs:enabled"


def node_enabled(node_prim):
    """Whether a graph node will run. Unauthored means yes: every node type defaults
    `inputs:enabled` to true."""
    if node_prim is None or not node_prim.IsValid() or not node_prim.IsActive():
        return False
    a = node_prim.GetAttribute(ENABLED_ATTR)
    return bool(a.Get()) if a and a.HasAuthoredValue() else True


def set_node_enabled(node_prim, on):
    """Author `inputs:enabled`. True if it changed. Skips nodes whose attribute cannot
    be authored (e.g. while the ROS payload is still composing)."""
    if node_prim is None or not node_prim.IsValid():
        return False
    a = node_prim.GetAttribute(ENABLED_ATTR)
    if not (a and a.IsValid()):
        a = node_prim.CreateAttribute(ENABLED_ATTR, Sdf.ValueTypeNames.Bool)
    if not (a and a.IsValid()):
        carb.log_warn(f"[econ.camera.control] cannot author {ENABLED_ATTR} on "
                      f"{node_prim.GetPath()}")
        return False
    if a.HasAuthoredValue() and a.Get() == bool(on):
        return False
    a.Set(bool(on))
    return True


def sensor_on(graph_prim):
    """Is this camera being rendered and published at all?"""
    return bool(graph_prim) and graph_prim.IsActive() and node_enabled(render_product_node(graph_prim))


def _topic_name(node, key):
    a = node.GetAttribute("inputs:topicName")
    return (a.Get() if a and a.Get() else key)


def _array(prim, name):
    a = prim.GetAttribute(name)
    return [str(v) for v in (a.Get() or [])] if a else []


def _set(prim, name, type_name, value):
    """Author `value` only if it differs from what is there. True if it wrote."""
    if value in (None, "", []):
        return False
    attr = prim.GetAttribute(name) or prim.CreateAttribute(name, type_name)
    current = attr.Get()
    if isinstance(value, list):
        current = [str(v) for v in (current or [])]
    if current == value:
        return False
    attr.Set(value)
    return True


def publisher_nodes(graph_prim):
    """{output key: node prim} in one camera graph (image, camera_info, depth, points),
    keyed by what each node publishes."""
    out = {}
    for node in graph_prim.GetAllChildren():      # deactivated publishers stay visible
        t = node.GetAttribute("node:type")
        t = t.Get() if t else None
        if t == "isaacsim.ros2.bridge.ROS2CameraInfoHelper":
            out["camera_info"] = node
        elif t == "isaacsim.ros2.bridge.ROS2CameraHelper":
            kind = node.GetAttribute("inputs:type")
            kind = kind.Get() if kind else None
            out[{"rgb": "image", "depth": "depth", "depth_pcl": "points"}.get(kind, kind or "image")] = node
    return out


def unit_graphs(unit):
    """The unit's graphs that drive no camera (IMU, TF)."""
    out = []
    if not alive(unit):
        return out
    for g in Usd.PrimRange(unit.prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
        if g.GetTypeName() != "OmniGraph":
            continue
        if graph_camera_path(g, unit):
            continue
        out.append(g)
    return out


def sensor_groups(unit):
    """[(key, label, [sensor ids])] as the window offers them: each stereo pair
    (`econ:stereo:group`) is one entry, every other sensor its own."""
    out, grouped = [], set()
    for g in unit.info.groups:
        ids = [s.id for s in (getattr(g, "left", None), getattr(g, "right", None)) if s]
        if len(ids) < 2:
            continue
        grouped.update(ids)
        base = (g.name or "stereo").upper()
        out.append((g.name or "stereo", f"{base} stereo pair ({' + '.join(ids)})", ids))
    for s in unit.sensors:
        if s.id and s.id not in grouped:
            out.append((s.id, f"{s.id.upper()} ({s.spectrum or 'sensor'})", [s.id]))
    return out


def sensor_camera_paths(unit):
    """{econ sensor id: camera prim path} for the unit."""
    return {s.id: s.path for s in unit.sensors if s.id}


def extra_camera_graphs(unit):
    """{camera prim path: OmniGraph prim} for the unit's camera graphs whose camera is not one
    of its sensors -- e.g. the ground-truth depth camera (Depth_GT). They publish with the GT
    topics."""
    sensors = set(sensor_camera_paths(unit).values())
    return {cam: g for cam, g in sensor_graphs(unit).items() if cam not in sensors}


def projector_prims(unit):
    """The unit's projector light prims (empty when the twin has none)."""
    if not alive(unit):
        return []
    stg = unit.prim.GetStage()
    out = []
    for p in unit.info.projectors:
        prim = stg.GetPrimAtPath(Sdf.Path(p))
        if prim and prim.IsValid():
            out.append(prim)
    return out


PROJECTOR_ON_INTENSITY = "info:projector:on_intensity"
PROJECTOR_INTENSITY = "inputs:intensity"


def _projector_on_intensity(prim):
    """The intensity that means "on" for this emitter, from `info:projector:on_intensity`
    on the emitter or an ancestor (the twin keeps it on IREmitter). None when the twin does
    not declare one -- an older twin, switched by visibility."""
    p = prim
    while p and p.IsValid() and not p.IsPseudoRoot():
        a = p.GetAttribute(PROJECTOR_ON_INTENSITY)
        if a and a.IsValid() and a.HasAuthoredValue():
            return float(a.Get())
        p = p.GetParent()
    return None


def projector_on(unit):
    """Are the unit's projector emitters on? A twin that declares
    `info:projector:on_intensity` ships its emitters visible at intensity 0 and is on when
    they emit; an older twin ships them invisible and is on when they are visible."""
    prims = projector_prims(unit)
    if not prims:
        return False
    for p in prims:
        if UsdGeom.Imageable(p).ComputeVisibility() == UsdGeom.Tokens.invisible:
            return False
        if _projector_on_intensity(p) is not None:
            a = p.GetAttribute(PROJECTOR_INTENSITY)
            if not (a and a.IsValid() and float(a.Get() or 0.0) > 0.0):
                return False
    return True


# ── scene lights while a projector is on ────────────────────────────────────
# The sim has no IR band: every visible light reaches the IR cameras and washes the dots
# out, and pseudo depth then has nothing to match. While any projector is on, every other
# light is held at intensity 0 by an override on the SESSION layer; the user's own values
# stay untouched in their layer (a save keeps them), and switching the last projector off
# removes the overrides, so the scene comes back exactly as the user had it.
_DARK = {"units": set(), "saved": {}, "stage": None}
_UNSET = object()


def _is_projector_light(prim):
    a = prim.GetAttribute("isProjector")
    return bool(a and a.IsValid() and a.Get())


def scene_lights(stage):
    """Every light in the stage that is not a projector emitter."""
    from pxr import UsdLux
    for p in stage.Traverse():
        if _is_projector_light(p):
            continue
        if p.HasAPI(UsdLux.LightAPI) or p.IsA(UsdLux.BoundableLightBase) or \
                p.IsA(UsdLux.NonboundableLightBase):
            a = p.GetAttribute(PROJECTOR_INTENSITY)
            if a and a.IsValid():
                yield p, a


def darken_scene(stage, unit_path):
    """Hold every non-projector light at 0 (session layer) for this unit's projector.
    Returns the lights darkened by this call."""
    if _DARK["stage"] is not stage:
        _DARK.update(units=set(), saved={}, stage=stage)
    session = stage.GetSessionLayer()
    done = []
    with Usd.EditContext(stage, session):
        for prim, a in scene_lights(stage):
            key = str(a.GetPath())
            if key not in _DARK["saved"]:
                spec = session.GetAttributeAtPath(a.GetPath())
                _DARK["saved"][key] = spec.default if (spec and spec.HasDefaultValue()) else _UNSET
            if a.Get() != 0.0:
                a.Set(0.0)
                done.append(str(prim.GetPath()))
    _DARK["units"].add(unit_path)
    return done


def restore_scene(stage, unit_path):
    """Drop this unit's hold on the scene lights; with no projector left on, remove the
    session overrides so every light is back at the user's own value. Returns the lights
    restored."""
    _DARK["units"].discard(unit_path)
    if _DARK["units"] or _DARK["stage"] is not stage:
        return []
    session = stage.GetSessionLayer()
    back = []
    with Usd.EditContext(stage, session):
        for key, prev in _DARK["saved"].items():
            a = stage.GetAttributeAtPath(Sdf.Path(key))
            if not (a and a.IsValid()):
                continue
            if prev is _UNSET:
                a.Clear()                       # the session override only
            else:
                a.Set(prev)                     # a light that lives on the session layer
            back.append(key.rsplit(".", 1)[0])
    _DARK["saved"] = {}
    return back


def forget_scene_lights():
    """The stage was replaced: nothing to restore any more."""
    _DARK.update(units=set(), saved={}, stage=None)


def set_projector(unit, on, scene=True):
    """Switch all of the unit's projector emitters on or off: `inputs:intensity` set to the
    twin's on-intensity / 0, and visibility inherited so an older twin (switched by
    visibility) follows too. With `scene`, every other light is held at 0 while it is on
    and given back when it goes off (darken_scene / restore_scene). Returns how many
    emitters changed."""
    if scene and alive(unit):
        stage = unit.prim.GetStage()
        if on:
            darken_scene(stage, unit.path)
        else:
            restore_scene(stage, unit.path)
    n = 0
    for p in projector_prims(unit):
        changed = False
        img = UsdGeom.Imageable(p)
        vis = img.GetVisibilityAttr() or img.CreateVisibilityAttr()
        level = _projector_on_intensity(p)
        if level is None:
            want = UsdGeom.Tokens.inherited if on else UsdGeom.Tokens.invisible
        else:
            # an intensity-switched emitter stays visible; intensity is the switch
            want = UsdGeom.Tokens.inherited
            a = p.GetAttribute(PROJECTOR_INTENSITY)
            if not (a and a.IsValid()):
                a = p.CreateAttribute(PROJECTOR_INTENSITY, Sdf.ValueTypeNames.Float)
            target = level if on else 0.0
            if a.Get() is None or abs(float(a.Get()) - target) > 1e-9:
                a.Set(target)
                changed = True
        if vis.Get() != want:
            vis.Set(want)
            changed = True
        n += int(changed)
    return n


def diagnostics(stg=None):
    """(units, units with a ROS variant, OmniGraphs in the stage) for the status line."""
    stg = stg or stage()
    if stg is None:
        return (0, 0, 0)
    us = units(stg)
    graphs = sum(1 for p in stg.Traverse() if p.GetTypeName() == "OmniGraph")
    return (len(us), sum(1 for u in us if u.has_ros_variant), graphs)
