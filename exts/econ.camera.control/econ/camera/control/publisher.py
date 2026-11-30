"""ROS 2 publishing through the twin's own ROS graphs.

Each e-con twin ships a `ROS = {Disabled, Enabled}` variant; Enabled adds ready-made
graphs (per-camera image / camera_info / depth, IMU, TF, /clock). Publishing is: select the
variant, write the unit's namespace, switch the chosen sensors and outputs on, set the ROS
domain, and Play.

What this module changes in the stage:
  * the `ROS` variant selection on the unit prim
  * `isaac:namespace` on the unit's camera body prim
  * `inputs:enabled` on each camera graph's render-product and publisher nodes
  * `inputs:domain_id` on the ROS2Context nodes
IMU and TF nodes are switched through OmniGraph (they have no `inputs:enabled`).
"""
import carb
from pxr import Sdf

from . import discovery

OUTPUTS = ("image", "camera_info", "depth", "points")   # publisher kinds we switch
# ground truth: what the renderer gives, through the twin's own graphs
GT_OUTPUTS = ("image", "camera_info", "depth")


def stop_timeline():
    """Stop playback (needed before a variant changes). True if it was playing."""
    try:
        import omni.timeline
        tl = omni.timeline.get_timeline_interface()
        if tl.is_playing():
            tl.stop()
            return True
    except Exception:
        pass
    return False


def play_timeline():
    """Start playback: the ROS graphs and Replicator's capture run with the timeline."""
    try:
        import omni.timeline
        tl = omni.timeline.get_timeline_interface()
        if not tl.is_playing():
            tl.play()
        return True
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not start playback: {exc}")
        return False


def apply_namespace(unit):
    """Write the unit's numbered namespace on its camera body prim, and remove it from
    every other prim of the unit. Isaac concatenates every `isaac:namespace` above a
    camera, so exactly one level may carry it. Returns the carrier's path, or None."""
    target = discovery.namespace_target(unit)
    carriers = discovery.namespace_prims(unit)
    if target is None:
        # no camera body: a value on the unit prim would also prefix /clock and TF, so
        # nothing is written, and any value left on the unit prim is removed
        for prim in carriers:
            a = prim.GetAttribute(discovery.NS_ATTR)
            if str(prim.GetPath()) == unit.path and a and a.HasAuthoredValue():
                prim.RemoveProperty(discovery.NS_ATTR)
                carb.log_info(f"[econ.camera.control] removed a stale namespace from "
                              f"{prim.GetPath()}")
        return None
    attr = target.GetAttribute(discovery.NS_ATTR)
    if not (attr and attr.IsValid()):
        attr = target.CreateAttribute(discovery.NS_ATTR, Sdf.ValueTypeNames.String)
    if not (attr and attr.IsValid()):
        carb.log_warn(f"[econ.camera.control] cannot author a namespace on "
                      f"{target.GetPath()}")
        return str(target.GetPath())
    if not attr.HasAuthoredValue() or attr.Get() != unit.namespace:
        attr.Set(unit.namespace)
    for prim in carriers:
        if prim.GetPath() == target.GetPath():
            continue
        a = prim.GetAttribute(discovery.NS_ATTR)
        if a and a.HasAuthoredValue():
            prim.RemoveProperty(discovery.NS_ATTR)
    return str(target.GetPath())


def _apply_domain(stage, domain):
    n = 0
    for p in stage.Traverse():
        t = p.GetAttribute("node:type")
        if t and t.Get() == "isaacsim.ros2.bridge.ROS2Context":
            a = p.GetAttribute("inputs:domain_id")
            if a:
                a.Set(int(domain))
                n += 1
    return n


def select_map(unit, per_sensor):
    """Apply {sensor id: [outputs]}: each listed sensor publishes exactly those outputs,
    every other sensor is switched off. Returns how many sensors are on."""
    cams = discovery.sensor_camera_paths(unit)
    graphs = discovery.sensor_graphs(unit)
    on = 0
    for sid, cam_path in cams.items():
        g = graphs.get(cam_path)
        if g is None:
            continue
        if not g.IsActive():
            g.SetActive(True)
        discovery.remember_graph(g, cam_path)
        wanted = per_sensor.get(sid)
        sensor_on = wanted is not None
        rp_node = discovery.render_product_node(g)
        for key, node in discovery.publisher_nodes(g).items():
            discovery.set_node_enabled(node, sensor_on and key in (wanted or ()))
        if sensor_on:
            discovery.set_node_enabled(rp_node, True)
        else:
            # a ROS camera helper only detaches its writer when it computes with
            # enabled = false, which needs the render product node upstream still running;
            # so that node is switched off a few frames later (tick_deferred)
            _defer_disable(rp_node)
        on += bool(sensor_on)
    _switch_extra_graphs(unit, on > 0)
    return on


def _switch_extra_graphs(unit, on):
    """Camera graphs that belong to no sensor (the ground-truth depth camera) publish while any
    sensor publishes its GT topics, and stop with them."""
    for cam_path, g in discovery.extra_camera_graphs(unit).items():
        if not g.IsActive():
            g.SetActive(True)
        discovery.remember_graph(g, cam_path)
        for node in discovery.publisher_nodes(g).values():
            discovery.set_node_enabled(node, on)
        rp_node = discovery.render_product_node(g)
        if on:
            discovery.set_node_enabled(rp_node, True)
        else:
            _defer_disable(rp_node)


def extra_topics(unit):
    """[(topic, publisher node)] of the unit's camera graphs that belong to no sensor."""
    out = []
    for cam_path, g in discovery.extra_camera_graphs(unit).items():
        ns = _camera_namespace(unit, cam_path) or cam_path.rsplit("/", 1)[-1]
        nodes = discovery.publisher_nodes(g)
        for key, name in sorted(discovery.graph_outputs(g).items()):
            out.append((f"/{unit.namespace}/{ns}/{name}", nodes.get(key)))
    return out


_PENDING = []          # [(node prim, frames left)] -- render products to switch off later


def unit_publisher_nodes_og(unit):
    """This unit's IMU and TF publisher nodes, as OmniGraph node objects. These graphs
    live outside the ROS variant, so disabling the variant does not stop them."""
    try:
        import omni.graph.core as og
    except Exception as exc:                      # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] OmniGraph unavailable: {exc}")
        return []
    prefix = unit.path.rstrip("/") + "/"
    out = []
    for graph in og.get_all_graphs():
        try:
            nodes = graph.get_nodes()
        except Exception:                         # pragma: no cover - environment specific
            continue
        for node in nodes:
            try:
                kind = str(node.get_type_name())
                if not any(k in kind for k in ("PublishImu", "PublishTransformTree")):
                    continue
                if str(node.get_prim_path()).startswith(prefix):
                    out.append(node)
            except Exception:                     # pragma: no cover - environment specific
                continue
    return out


def set_unit_publishers(unit, on):
    """Switch the unit's IMU and TF publishers on or off (`node.set_disabled`)."""
    n = 0
    for graph in discovery.unit_graphs(unit):
        if on and not graph.IsActive():
            graph.SetActive(True)
            n += 1
    for node in unit_publisher_nodes_og(unit):
        try:
            node.set_disabled(not on)
            n += 1
        except Exception as exc:                  # pragma: no cover - environment specific
            carb.log_warn(f"[econ.camera.control] could not "
                          f"{'enable' if on else 'disable'} "
                          f"{node.get_prim_path()}: {exc}")
    if n:
        carb.log_info(f"[econ.camera.control] {unit.namespace}: IMU/TF "
                      f"{'on' if on else 'off'} ({n} node(s))")
    return n


def set_camera_gt(unit, on, outputs=GT_OUTPUTS):
    """Switch this camera's GT topics and its IMU/TF on or off, live."""
    per_sensor = {}
    if on:
        cams = discovery.sensor_camera_paths(unit)
        per_sensor = {sid: list(outputs) for sid in cams}
    n = select_map(unit, per_sensor)
    set_unit_publishers(unit, on)
    return n


def enable_unit(unit, domain=0):
    """Enable the ROS variant of this one camera, with its namespace and the domain."""
    if not unit.has_ros_variant:
        carb.log_warn(f"[econ.camera.control] {unit.path} has no '{discovery.VSET}' variant")
        return False
    if not unit.ros_enabled:
        unit.prim.GetVariantSets().GetVariantSet(discovery.VSET).SetVariantSelection("Enabled")
        unit.prim.Load()
    apply_namespace(unit)
    _apply_domain(unit.prim.GetStage(), domain)
    capture_on_play()
    return True


def _defer_disable(node, frames=4):
    if node is None or not node.IsValid():
        return
    _PENDING.append([node, int(frames)])


def forget_pending():
    """Drop the pending switch-offs (they hold prims of a stage that is closing)."""
    n = len(_PENDING)
    _PENDING.clear()
    return n


def tick_deferred():
    """Call once per app update: applies the deferred render-product switch-offs."""
    if not _PENDING:
        return 0
    done = 0
    for entry in list(_PENDING):
        entry[1] -= 1
        if entry[1] <= 0:
            _PENDING.remove(entry)
            try:
                discovery.set_node_enabled(entry[0], False)
                done += 1
            except Exception:                     # pragma: no cover - environment specific
                pass
    return done


def select(unit, sensor_ids=None, outputs=None):
    """Switch on the chosen sensors' graphs and, in them, the chosen outputs
    (None = all). Outputs a sensor's graph does not have are ignored."""
    cams = discovery.sensor_camera_paths(unit)
    graphs = discovery.sensor_graphs(unit)
    want_sensors = set(cams) if sensor_ids is None else set(sensor_ids)
    want_outputs = set(OUTPUTS) if outputs is None else set(outputs)
    on = 0
    for sid, cam_path in cams.items():
        g = graphs.get(cam_path)
        if g is None:                      # no ROS graph for this sensor
            continue
        if not g.IsActive():
            g.SetActive(True)
        discovery.remember_graph(g, cam_path)
        sensor_on = sid in want_sensors
        # an off render-product node means the camera is not rendered at all
        discovery.set_node_enabled(discovery.render_product_node(g), sensor_on)
        for key, node in discovery.publisher_nodes(g).items():
            discovery.set_node_enabled(node, sensor_on and key in want_outputs)
        on += bool(sensor_on)
    _switch_extra_graphs(unit, on > 0)
    return on


BRIDGE_EXT = "isaacsim.ros2.bridge"

BRIDGE_HINT = ("the ROS 2 bridge did not start, so nothing will publish. It needs the ROS 2 "
               "libraries on LD_LIBRARY_PATH before Isaac Sim starts. Launch with "
               "econ-camera-control/scripts/isaac-sim-with-ros.sh, which uses the libraries "
               "Isaac Sim ships (exts/isaacsim.ros2.core/<distro>/lib). A sourced system ROS 2 "
               "works only if its Python matches Kit's")


def enable_ros_bridge():
    """Enable the ROS 2 bridge on demand (a hard dependency would take this extension down
    on machines without ROS libraries). Returns "" or why enabling failed."""
    try:
        from isaacsim.core.utils.extensions import enable_extension
        import omni.kit.app
        mgr = omni.kit.app.get_app().get_extension_manager()
        if not mgr.is_extension_enabled(BRIDGE_EXT):
            enable_extension(BRIDGE_EXT)
        return ""
    except Exception as exc:                       # pragma: no cover - environment specific
        return f"the ROS 2 bridge could not be enabled: {exc}"


def bridge_status():
    """(running, message) for the bridge as it stands right now."""
    try:
        import omni.kit.app
        mgr = omni.kit.app.get_app().get_extension_manager()
        ok = mgr.is_extension_enabled(BRIDGE_EXT)
        return ok, ("" if ok else BRIDGE_HINT)
    except Exception as exc:                       # pragma: no cover - environment specific
        return False, f"the ROS 2 bridge state could not be read: {exc}"


def ros_bridge_ready(pump=None, frames=12):
    """Enable the bridge and report (running, message) after `frames` calls of `pump`
    (e.g. app.update): a bridge whose libraries are missing reads as enabled at first and
    shuts down a moment later."""
    err = enable_ros_bridge()
    if err:
        return False, err
    for _ in range(frames if pump else 0):
        pump()
    return bridge_status()


def start_selection(units, per_unit, domain=0, disable_others=None):
    """Enable ROS on `units` with a per-sensor selection ({unit path: {sensor id:
    [outputs]}}), and disable it on `disable_others`. Returns (count, [(unit, namespace)])."""
    done = []
    for u in units:
        if not u.has_ros_variant:
            carb.log_warn(f"[econ.camera.control] {u.path} has no '{discovery.VSET}' variant")
            continue
        u.prim.GetVariantSets().GetVariantSet(discovery.VSET).SetVariantSelection("Enabled")
        u.prim.Load()
    for u in units:
        if not u.ros_enabled:
            continue
        apply_namespace(u)
        select_map(u, per_unit.get(u.path, {}))
        done.append((u, u.namespace))
    for u in (disable_others or []):
        if u.has_ros_variant and u.ros_enabled:
            u.prim.GetVariantSets().GetVariantSet(discovery.VSET).SetVariantSelection("Disabled")
            carb.log_info(f"[econ.camera.control] {u.namespace}: not selected -> ROS off")
    if units:
        _apply_domain(units[0].prim.GetStage(), domain)
    capture_on_play()
    return len(done), done


def start(units, sensor_ids=None, outputs=None, domain=0):
    """Enable ROS on the given units with one selection for all of them.
    Returns (units switched on, [(unit, namespace)])."""
    if not units:
        return 0, []
    stage = units[0].prim.GetStage()
    for u in units:
        if not u.has_ros_variant:
            carb.log_warn(f"[econ.camera.control] {u.path} has no '{discovery.VSET}' "
                          f"variant -- rebuild the twin with a ros: block")
            continue
        u.prim.GetVariantSets().GetVariantSet(discovery.VSET).SetVariantSelection("Enabled")
        u.prim.Load()                      # compose the variant's payload
    done = []
    for u in units:
        if not u.ros_enabled:
            continue
        apply_namespace(u)                 # after Load: the body prim exists now
        select(u, sensor_ids, outputs)
        done.append((u, u.namespace))
    _apply_domain(stage, domain)
    capture_on_play()
    carb.log_info(f"[econ.camera.control] ROS on {len(done)} unit(s), domain {domain}")
    return len(done), done


def capture_on_play():
    """Have Play drive Replicator, so the graphs' render products produce frames."""
    try:
        import omni.replicator.core as rep
        rep.orchestrator.set_capture_on_play(True)
        return True
    except Exception as exc:                       # pragma: no cover - environment specific
        carb.log_warn(f"[econ.camera.control] could not set capture-on-play: {exc}")
        return False


def stop(units):
    """Disable ROS on the given units (the twin goes back to graph-free)."""
    n = 0
    for u in units:
        if u.has_ros_variant:
            u.prim.GetVariantSets().GetVariantSet(discovery.VSET).SetVariantSelection("Disabled")
            n += 1
    return n


def topics(unit, sensor_ids=None, outputs=None):
    """The full topic names this selection publishes."""
    cams = discovery.sensor_camera_paths(unit)
    graphs = discovery.sensor_graphs(unit)
    want_sensors = set(cams) if sensor_ids is None else set(sensor_ids)
    want_outputs = set(OUTPUTS) if outputs is None else set(outputs)
    out = []
    for sid, cam_path in sorted(cams.items()):
        g = graphs.get(cam_path)
        if sid not in want_sensors:
            continue
        if g is None:
            # ROS disabled: no graph to read, the baked names follow the output key
            for key in sorted(want_outputs):
                out.append(f"/{unit.namespace}/{sid}/{key}")
            continue
        cam_ns = _camera_namespace(unit, cam_path) or sid
        for key, name in sorted(discovery.graph_outputs(g).items()):
            if key not in want_outputs:
                continue
            out.append(f"/{unit.namespace}/{cam_ns}/{name}")
    return out


def _camera_namespace(unit, cam_path):
    prim = unit.prim.GetStage().GetPrimAtPath(Sdf.Path(cam_path))
    a = prim.GetAttribute(discovery.NS_ATTR) if prim and prim.IsValid() else None
    return a.Get() if a and a.HasAuthoredValue() else None
