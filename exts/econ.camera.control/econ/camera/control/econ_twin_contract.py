"""
VENDORED COPY of e-con's twin contract: the camera assets are written against the same file,
and it is kept identical to that canonical copy.

econ twin contract — how a camera twin USD describes itself to a generic extension.

THE IDEA
  The extension knows nothing about any particular camera module. Everything it
  needs — which sensors exist, which are stereo pairs, what the raw format is,
  whether rectification / ISP / pseudo depth / a projector are available — is read
  from `econ:*` attributes authored on the twin's prims. A different module (RGB
  stereo, IR only, mono RGB, …) or a recalibrated unit is just a different USD; the
  extension discovers it and builds its UI from what it finds.

  CAPABILITY = PRESENCE OF A BLOCK. A sensor that carries a `econ:rectified:*` block
  can be rectified; one without it cannot, and the UI simply does not offer it.

WHY PLAIN CUSTOM ATTRIBUTES, NOT A REGISTERED USD SCHEMA
  A registered schema needs a plugin loaded by every Isaac Sim version that opens
  the file — the opposite of the backward compatibility the plain UsdGeom twin
  exists for. Custom attributes are ordinary USD: readable by pure pxr and any Isaac
  version, visible in the Property panel, carried along when the twin is referenced
  into a scene, and overridable per instance. The cost is that USD does not validate
  them, so `discover()` validates as it reads, and `econ:schemaVersion` versions
  the contract.

LAYOUT (schema version 1)

  unit root prim (the asset's default prim)
    int     econ:schemaVersion
    string  econ:unit:vendor, econ:unit:model, econ:unit:serial
    string  econ:unit:rosNamespace            default ROS namespace
    string  econ:unit:calibrationSource       provenance, free text
    rel     econ:unit:sensors                 -> camera prims   (REQUIRED)
    rel     econ:unit:projectors              -> light prims    (optional)
    rel     econ:unit:imu                     -> IMU prim       (optional)

  each camera prim listed in econ:unit:sensors
    string  econ:sensor:id                    topic key, unique in the unit  (REQUIRED)
    token   econ:sensor:spectrum              nir | visible                  (REQUIRED)
    string  econ:sensor:model                 e.g. "SmartSens SC132GS"
    float   econ:sensor:frameRate

    RAW simulation (sensor format, exposure and gain ranges, noise, colour) is not in the
    twin: it is the camera config `<twin>.camera.json` beside it, written by the
    calibration tool. Without one a sensor has no RAW capability.

    block   econ:rectified:*  -> capability RECTIFIED  (the VirtualCamera)
      int2      econ:rectified:size
      double4   econ:rectified:intrinsics   fx, fy, cx, cy
      matrix3d  econ:rectified:rotation

    block   econ:stereo:*     -> capability DEPTH, per group
      string  econ:stereo:group         pairs are sensors sharing a group name
      token   econ:stereo:role          left | right
      double  econ:stereo:baselineMM    from calibration; checked against the prims

  pseudo depth: a RenderProduct inside the unit, with OmniSensorDepthSensorSingleViewAPI
  applied, is the template (the RealSense pattern). It belongs to a stereo group when
    string econ:stereo:group    names the group            (preferred), or
    its `camera` relationship targets the group's LEFT sensor.
  Its presence -> capability PSEUDO_DEPTH. Point it at a dedicated depth camera prim (at
  the left sensor's pose), not the left sensor itself: a render product on a camera that a
  ROS graph also renders breaks that graph's image topic.

OVERRIDING A TWIN IN A SCENE
  Attributes and relationships can be overridden in the scene layer on a referenced
  twin -- that is how a user recalibrates or trims one unit. To REMOVE a relationship
  (e.g. drop the projector), author an explicitly EMPTY target list
  (`rel.SetTargets([])`). `ClearTargets()` only deletes the local opinion, so the
  twin's own targets show through again.

Pure pxr. No Isaac imports: cad2twin writes it, the extension reads it.
"""

from dataclasses import dataclass, field

from pxr import Gf, Sdf, Usd, UsdGeom

SCHEMA_VERSION = 1
BAYER = ("RGGB", "BGGR", "GRBG", "GBRG")
SPECTRA = ("nir", "visible")
ROLES = ("left", "right")

T = Sdf.ValueTypeNames


# ═══ WRITER (cad2twin) ════════════════════════════════════════════════════════

def _set(prim, name, vtype, value):
    prim.CreateAttribute(name, vtype, custom=True).Set(value)


def write_unit(root, *, vendor, model, sensors, serial="", ros_namespace=None,
               calibration_source="", projectors=(), imu=None):
    """Author the unit block on the asset's root prim."""
    _set(root, "econ:schemaVersion", T.Int, SCHEMA_VERSION)
    _set(root, "econ:unit:vendor", T.String, vendor)
    _set(root, "econ:unit:model", T.String, model)
    _set(root, "econ:unit:serial", T.String, serial)
    _set(root, "econ:unit:rosNamespace", T.String, ros_namespace or root.GetName())
    _set(root, "econ:unit:calibrationSource", T.String, calibration_source)
    root.CreateRelationship("econ:unit:sensors", custom=True).SetTargets(
        [Sdf.Path(str(p)) for p in sensors])
    if projectors:
        root.CreateRelationship("econ:unit:projectors", custom=True).SetTargets(
            [Sdf.Path(str(p)) for p in projectors])
    if imu:
        root.CreateRelationship("econ:unit:imu", custom=True).SetTargets([Sdf.Path(str(imu))])


def write_sensor(cam, *, id, spectrum, model="", frame_rate=None,
                 exposure_range_us=None, gain_range=None,   # refused: camera config
                 raw=None, noise=None, isp=None, rectified=None, stereo=None):
    """Author one camera's blocks. Pass None for a block the sensor does not have —
    that capability is then simply absent."""
    _set(cam, "econ:sensor:id", T.String, id)
    _set(cam, "econ:sensor:spectrum", T.Token, spectrum)
    _set(cam, "econ:sensor:model", T.String, model)
    if frame_rate is not None:
        _set(cam, "econ:sensor:frameRate", T.Float, float(frame_rate))
    if exposure_range_us or gain_range:
        raise ValueError("exposure and gain ranges belong in the camera config "
                         "(<twin>.camera.json, sensors.<id>.sensor), not the twin USD")
    if raw or noise or isp:
        raise ValueError("raw / noise / isp blocks belong in the camera config "
                         "(<twin>.camera.json), not the twin USD")
    if rectified:
        _set(cam, "econ:rectified:size", T.Int2, Gf.Vec2i(*rectified["size"]))
        _set(cam, "econ:rectified:intrinsics", T.Double4, Gf.Vec4d(*rectified["intrinsics"]))
        _set(cam, "econ:rectified:rotation", T.Matrix3d,
             Gf.Matrix3d(*[float(v) for row in rectified["rotation"] for v in row]))
    if stereo:
        _set(cam, "econ:stereo:group", T.String, stereo["group"])
        _set(cam, "econ:stereo:role", T.Token, stereo["role"])
        if "baselineMM" in stereo:
            _set(cam, "econ:stereo:baselineMM", T.Double, float(stereo["baselineMM"]))


def write_pseudo_depth_template(stage, unit_root, left_camera, depth_attrs, name="depth",
                                resolution=None, group=None):
    """Author a pseudo-depth TEMPLATE the way NVIDIA's RealSense assets do: a
    RenderProduct inside the unit, OmniSensorDepthSensorSingleViewAPI applied, its
    `camera` relationship on the stereo group's LEFT sensor, carrying the
    `omni:rtx:post:depthSensor:*` settings. At runtime the extension creates a real
    render product on that camera and copies these attributes onto it.

    Written as an apiSchemas listOp (not ApplyAPI) so it works in pure pxr, where the
    Omni schema is not registered. `depth_attrs` keys are the short names, e.g.
    {"baselineMM": 100.086, "focalLengthPixel": 559.2, "minDistance": 0.38}. Values are
    authored as float, the schema's type. Leave out `outlierRemovalEnabled` and
    `effectiveDistance`: the first is int in Isaac Sim 5.1 and bool in 6.0.1, the second
    exists only in 6.0.1. `resolution` (width, height) is read by 5.1's
    SingleViewDepthSensorAsset. `left_camera` may be a dedicated depth camera rather
    than the left sensor; then pass `group` so the reader can place the template."""
    path = Sdf.Path(str(unit_root.GetPath())).AppendChild("econ_PseudoDepth_" + name)
    prim = stage.DefinePrim(path, "RenderProduct")
    layer = stage.GetEditTarget().GetLayer()
    spec = layer.GetPrimAtPath(path)
    lo = spec.GetInfo("apiSchemas")
    if not isinstance(lo, Sdf.TokenListOp):
        lo = Sdf.TokenListOp()
    if "OmniSensorDepthSensorSingleViewAPI" not in lo.prependedItems:
        lo.prependedItems = list(lo.prependedItems) + ["OmniSensorDepthSensorSingleViewAPI"]
        spec.SetInfo("apiSchemas", lo)
    prim.CreateRelationship("camera").SetTargets([Sdf.Path(str(left_camera.GetPath()))])
    if resolution:
        prim.CreateAttribute("resolution", T.Int2, custom=False).Set(Gf.Vec2i(*resolution))
    if group:
        _set(prim, "econ:stereo:group", T.String, group)
    types = {bool: T.Bool, int: T.Int, float: T.Float}
    for k, v in depth_attrs.items():
        _set(prim, f"omni:rtx:post:depthSensor:{k}", types.get(type(v), T.Float), v)
    return prim


# ═══ READER (the extension) ═══════════════════════════════════════════════════

@dataclass
class Sensor:
    path: str
    id: str = ""
    spectrum: str = ""
    model: str = ""
    raw: dict = field(default_factory=dict)
    noise: dict = field(default_factory=dict)
    isp: dict = field(default_factory=dict)
    rectified: dict = field(default_factory=dict)
    stereo: dict = field(default_factory=dict)
    frame_rate: float = None
    gain: dict = field(default_factory=dict)           # from the camera config
    color: dict = field(default_factory=dict)          # from the camera config
    limits: dict = field(default_factory=dict)         # from the camera config
    unit_path: str = ""
    capabilities: dict = field(default_factory=dict)   # name -> (available, reason)
    issues: list = field(default_factory=list)


@dataclass
class StereoGroup:
    name: str
    left: Sensor = None
    right: Sensor = None
    baseline_mm: float = None
    pseudo_depth_template: str = None                  # RenderProduct path, if any
    capabilities: dict = field(default_factory=dict)
    issues: list = field(default_factory=list)


@dataclass
class Unit:
    path: str
    schema_version: int
    vendor: str = ""
    model: str = ""
    serial: str = ""
    namespace: str = ""
    sensors: list = field(default_factory=list)
    groups: list = field(default_factory=list)
    projectors: list = field(default_factory=list)
    imu: str = None
    issues: list = field(default_factory=list)
    config_path: str = None          # the camera config the RAW blocks came from
    config_issue: str = ""           # why there is no RAW, when there is none


def _get(prim, name, default=None):
    a = prim.GetAttribute(name)
    if a and a.IsValid() and a.HasAuthoredValue():
        return a.Get()
    return default


def _block(prim, prefix):
    """Every authored attribute under `prefix:`, keyed by the short name."""
    out = {}
    for a in prim.GetAttributes():
        n = a.GetName()
        if n.startswith(prefix + ":") and a.HasAuthoredValue():
            out[n[len(prefix) + 1:]] = a.Get()
    return out


def _targets(prim, rel_name):
    r = prim.GetRelationship(rel_name)
    return [str(t) for t in r.GetTargets()] if r and r.IsValid() else []


def _read_sensor(stage, path):
    s = Sensor(path=path)
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        s.issues.append("relationship target does not exist in the stage")
        return s
    if prim.GetTypeName() != "Camera":
        s.issues.append(f"not a Camera prim ({prim.GetTypeName()})")
    s.id = _get(prim, "econ:sensor:id", "")
    s.spectrum = _get(prim, "econ:sensor:spectrum", "")
    s.model = _get(prim, "econ:sensor:model", "")
    s.frame_rate = _get(prim, "econ:sensor:frameRate")
    # raw / noise / isp come from the camera config (the `configure` hook of discover)
    s.rectified = _block(prim, "econ:rectified")
    s.stereo = _block(prim, "econ:stereo")
    if not s.id:
        s.issues.append("missing required econ:sensor:id")
    if s.spectrum not in SPECTRA:
        s.issues.append(f"econ:sensor:spectrum must be one of {SPECTRA}, got {s.spectrum!r}")
    return s


def discover(stage, platform=None, configure=None):
    """Every econ unit in the stage, with its sensors, stereo groups, capabilities
    and issues. `platform` = {"x86_64": bool, "sensor_ext": bool}; defaults assume a
    capable x86_64 host. `configure(unit, prim)` fills the sensors' raw / noise / isp /
    gain from the camera config before capabilities are decided."""
    platform = {"x86_64": True, "sensor_ext": True, **(platform or {})}
    units = []
    # instance proxies too, so an instanceable twin is still found
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        ver = _get(prim, "econ:schemaVersion")
        if ver is None:
            continue
        u = Unit(path=str(prim.GetPath()), schema_version=int(ver),
                 vendor=_get(prim, "econ:unit:vendor", ""),
                 model=_get(prim, "econ:unit:model", ""),
                 serial=_get(prim, "econ:unit:serial", ""),
                 namespace=_get(prim, "econ:unit:rosNamespace", prim.GetName()))
        if u.schema_version > SCHEMA_VERSION:
            u.issues.append(f"twin uses contract v{u.schema_version}, this reader knows "
                            f"v{SCHEMA_VERSION} -- reading best effort")
        sensor_paths = _targets(prim, "econ:unit:sensors")
        if not sensor_paths:
            u.issues.append("econ:unit:sensors is empty -- no cameras to offer")
        u.sensors = [_read_sensor(stage, p) for p in sensor_paths]
        u.projectors = [p for p in _targets(prim, "econ:unit:projectors")
                        if stage.GetPrimAtPath(p).IsValid()]
        imu = _targets(prim, "econ:unit:imu")
        u.imu = imu[0] if imu and stage.GetPrimAtPath(imu[0]).IsValid() else None

        ids = [s.id for s in u.sensors if s.id]
        for dup in sorted({i for i in ids if ids.count(i) > 1}):
            u.issues.append(f"duplicate econ:sensor:id {dup!r} -- topics would collide")

        _stereo_groups(stage, u)
        if configure is not None:
            configure(u, prim)
        _sensor_capabilities(stage, u, platform)
        units.append(u)

    _dedupe_namespaces(units)
    return units


def _stereo_groups(stage, u):
    groups = {}
    for s in u.sensors:
        g = s.stereo.get("group")
        if not g:
            continue
        grp = groups.setdefault(g, StereoGroup(name=g))
        role = s.stereo.get("role")
        if role not in ROLES:
            grp.issues.append(f"{s.id}: econ:stereo:role must be left|right, got {role!r}")
        elif getattr(grp, role) is not None:
            grp.issues.append(f"two {role} sensors ({getattr(grp, role).id}, {s.id})")
        else:
            setattr(grp, role, s)
    for grp in groups.values():
        if grp.left and grp.right:
            cal = grp.left.stereo.get("baselineMM") or grp.right.stereo.get("baselineMM")
            xc = UsdGeom.XformCache()
            pl = xc.GetLocalToWorldTransform(stage.GetPrimAtPath(grp.left.path)).ExtractTranslation()
            pr = xc.GetLocalToWorldTransform(stage.GetPrimAtPath(grp.right.path)).ExtractTranslation()
            mpu = UsdGeom.GetStageMetersPerUnit(stage) or 1.0
            measured = (pr - pl).GetLength() * mpu * 1000.0
            grp.baseline_mm = cal if cal else measured
            if cal and abs(cal - measured) > 0.5:
                grp.issues.append(f"baseline: calibration {cal:.3f} mm but the prims are "
                                  f"{measured:.3f} mm apart -- the rig is seated wrong")
        u.groups.append(grp)


def _cap(ok, reason=""):
    return (bool(ok), "" if ok else reason)


def _sensor_capabilities(stage, u, platform):
    templates = {}        # camera path -> template prim path (pseudo-depth render products)
    group_templates = {}  # econ:stereo:group -> template prim path
    for p in Usd.PrimRange(stage.GetPrimAtPath(u.path), Usd.TraverseInstanceProxies()):
        if (p.GetTypeName() == "RenderProduct"
                and "OmniSensorDepthSensorSingleViewAPI" in _list_api(p)):
            for t in _targets(p, "camera"):
                templates[t] = str(p.GetPath())
            if _get(p, "econ:stereo:group"):
                group_templates[_get(p, "econ:stereo:group")] = str(p.GetPath())

    for s in u.sensors:
        if s.issues:
            # one root cause, not a reason per capability
            why = "; ".join(s.issues)
            for k in ("preview", "ros", "raw", "isp", "rectified"):
                s.capabilities[k] = (False, why if k == "preview" else "")
            continue
        raw_ok = {"cfa", "size", "bitDepth"} <= set(s.raw)
        s.capabilities["preview"] = _cap(True)
        s.capabilities["ros"] = _cap(True)
        s.capabilities["raw"] = (
            _cap(False, getattr(u, "config_issue", "") or "no camera config entry") if not raw_ok else
            _cap(False, "omni.sensors.nv.camera not available in this Isaac Sim")
            if not platform["sensor_ext"] else _cap(True))
        s.capabilities["isp"] = (
            _cap(False, "") if not s.capabilities["raw"][0] else   # reason given on raw
            _cap(False, f"{s.raw.get('cfa')} sensor has no colour filter to demosaic")
            if s.raw.get("cfa") not in BAYER else _cap(True))
        s.capabilities["rectified"] = _cap(
            {"size", "intrinsics", "rotation"} <= set(s.rectified),
            "twin has no econ:rectified block (VirtualCamera)")

    for g in u.groups:
        pair = bool(g.left and g.right and not g.issues)
        g.capabilities["depth"] = _cap(pair, "; ".join(g.issues) or "needs one left and one right")
        if not pair:                         # one root cause, reported once on depth
            g.capabilities["pseudo_depth"] = (False, "")
            g.capabilities["pattern"] = (False, "")
            continue
        g.pseudo_depth_template = group_templates.get(g.name) or templates.get(g.left.path)
        has_tpl = bool(g.pseudo_depth_template)
        g.capabilities["pseudo_depth"] = (
            _cap(False, "twin has no pseudo-depth template RenderProduct") if not has_tpl else
            _cap(False, "crashes on aarch64 (GB10)") if not platform["x86_64"] else _cap(True))
        nir = g.left.spectrum == "nir" and g.right.spectrum == "nir"
        g.capabilities["pattern"] = (
            _cap(False, "no projector in this unit") if not u.projectors else
            _cap(False, "pattern mode is for NIR pairs") if not nir else _cap(True))


def _list_api(prim):
    info = prim.GetMetadata("apiSchemas")
    if info is None:
        return []
    return list(info.GetAddedOrExplicitItems())


def _dedupe_namespaces(units):
    """Units that ask for the same namespace get deterministic _01, _02 suffixes,
    ordered by prim path, so the mapping is stable across sessions."""
    by_ns = {}
    for u in units:
        by_ns.setdefault(u.namespace, []).append(u)
    for ns, same in by_ns.items():
        if len(same) > 1:
            for i, u in enumerate(sorted(same, key=lambda x: x.path), 1):
                u.namespace = f"{ns}_{i:02d}"


def topics(unit):
    """The ROS topic names a unit's capabilities give, derived from the contract alone."""
    ns = f"/{unit.namespace}"
    out = []
    for s in unit.sensors:
        if not s.capabilities.get("ros", (False,))[0]:
            continue
        out += [f"{ns}/{s.id}/image", f"{ns}/{s.id}/camera_info"]
        if s.capabilities["rectified"][0]:
            out += [f"{ns}/{s.id}/rectified/image", f"{ns}/{s.id}/rectified/camera_info"]
        if s.capabilities["isp"][0]:
            out.append(f"{ns}/{s.id}/isp/image")
    for g in unit.groups:
        if g.capabilities["depth"][0]:
            out += [f"{ns}/depth/image", f"{ns}/depth/camera_info"]   # GT, rectified depth frame
    if unit.imu:
        out.append(f"{ns}/imu")
    return out


def render_ui(units):
    """Text rendering of the panel the extension would build. [x] offered, [-] not."""
    L = []
    if not units:
        return "no econ camera units in this stage"
    for u in units:
        L.append(f"UNIT {u.vendor} {u.model}  ns=/{u.namespace}  ({u.path})")
        for i in u.issues:
            L.append(f"  ! {i}")
        in_group = set()
        for g in u.groups:
            caps = "  ".join(f"[{'x' if ok else '-'}] {k}" for k, (ok, _) in g.capabilities.items())
            base = f"{g.baseline_mm:.3f} mm" if g.baseline_mm else "?"
            L.append(f"  STEREO '{g.name}'  baseline {base}   {caps}")
            for i in g.issues:
                L.append(f"    ! {i}")
            for s in (g.left, g.right):
                if s:
                    in_group.add(s.path)
                    L.append(_sensor_line(s, indent="    "))
        for s in u.sensors:
            if s.path not in in_group:
                L.append(_sensor_line(s, indent="  "))
        if u.projectors:
            L.append(f"  PROJECTOR x{len(u.projectors)}")
        L.append(f"  IMU {'yes' if u.imu else 'none'}")
        why = [(s.id or s.path, k, r) for s in u.sensors
               for k, (ok, r) in s.capabilities.items() if not ok and r]
        why += [(g.name, k, r) for g in u.groups for k, (ok, r) in g.capabilities.items()
                if not ok and r]
        if why:
            L.append("  not offered:")
            for who, k, r in why:
                L.append(f"    {who}.{k}: {r}")
    return "\n".join(L)


def _sensor_line(s, indent):
    sz = s.raw.get("size")
    fmt = f"{sz[0]}x{sz[1]} {s.raw.get('cfa')}" if sz else "no raw block"
    caps = "  ".join(f"[{'x' if ok else '-'}] {k}" for k, (ok, _) in s.capabilities.items())
    return f"{indent}{(s.id or '?'):<10} {s.spectrum:<8} {fmt:<20} {caps}"
