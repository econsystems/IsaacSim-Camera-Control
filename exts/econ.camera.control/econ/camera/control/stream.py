"""Publishing images this extension computes (not ones a render product produces).

Each topic is a small OmniGraph, OnImpulseEvent -> ROS2PublishImage (+ ROS2Context), whose
data, size and encoding are written from Python and then pulsed: one message per new frame.
Geometric outputs also carry a ROS2PublishCameraInfo in the same graph, pulsed by the same
impulse with the same stamp, so an image and its camera_info always pair.

ROS2PublishImage takes rgb8, rgba8, 32FC1 and 32SC1 (no mono16), so IR goes out as 32FC1
carrying code values, which keeps the full bit depth.

  /<ns>/<sensor>/rectified/image        32FC1  rectified IR, code values
  /<ns>/<sensor>/rectified/camera_info         rectified intrinsics, R = I, D = 0, stereo P
  /<ns>/<sensor>/isp/image              rgb8   ISP-applied colour (geometry = the sensor's
                                               own camera_info)
  /<ns>/pseudo_depth/image              32FC1  simulated stereo depth, metres
  /<ns>/pseudo_depth/camera_info               the depth frame's pinhole intrinsics
"""
import numpy as np

GRAPH_ROOT = "/econ_camera_control/Streams"
PUBLISH_NODE = "isaacsim.ros2.bridge.ROS2PublishImage"
CONTEXT_NODE = "isaacsim.ros2.bridge.ROS2Context"
INFO_NODE = "isaacsim.ros2.bridge.ROS2PublishCameraInfo"
IMPULSE_NODE = "omni.graph.action.OnImpulseEvent"

# what can be published, and how (RAW is saved, never published)
ENCODINGS = {"rectified": "32FC1", "isp": "rgb8", "pseudo_depth": "32FC1"}


class Stream:
    """One topic, fed from numpy."""

    def __init__(self, key, topic, frame_id, domain=0, info=None):
        self.key = key                      # rectified | isp | pseudo_depth
        self.topic = topic
        self.info = info                    # camera_info for this image, or None
        self.info_topic = info_topic_name(topic) if info else None
        self.frame_id = frame_id
        self.domain = int(domain)
        self.graph_path = f"{GRAPH_ROOT}/{_sanitise(topic)}"
        self._keys = None
        self.frames = 0
        self.error = ""

    def build(self):
        import omni.graph.core as og
        keys = og.Controller.Keys
        try:
            nodes = [("Impulse", IMPULSE_NODE), ("Context", CONTEXT_NODE),
                     ("Publish", PUBLISH_NODE)]
            connect = [("Impulse.outputs:execOut", "Publish.inputs:execIn"),
                       ("Context.outputs:context", "Publish.inputs:context")]
            values = [("Context.inputs:domain_id", self.domain),
                      ("Publish.inputs:topicName", self.topic),
                      ("Publish.inputs:frameId", self.frame_id),
                      ("Publish.inputs:encoding", ENCODINGS[self.key])]
            if self.info:
                i = self.info
                nodes.append(("Info", INFO_NODE))
                connect += [("Impulse.outputs:execOut", "Info.inputs:execIn"),
                            ("Context.outputs:context", "Info.inputs:context")]
                values += [("Info.inputs:topicName", self.info_topic),
                           ("Info.inputs:frameId", self.frame_id),
                           ("Info.inputs:width", int(i["width"])),
                           ("Info.inputs:height", int(i["height"])),
                           ("Info.inputs:k", [float(v) for v in i["k"]]),
                           ("Info.inputs:r", [float(v) for v in i["r"]]),
                           ("Info.inputs:p", [float(v) for v in i["p"]]),
                           ("Info.inputs:physicalDistortionModel", i.get("distortion_model", "plumb_bob")),
                           ("Info.inputs:physicalDistortionCoefficients",
                            [float(v) for v in i.get("d", [0.0] * 5)])]
            og.Controller.edit({"graph_path": self.graph_path, "evaluator_name": "execution"},
                               {keys.CREATE_NODES: nodes, keys.CONNECT: connect,
                                keys.SET_VALUES: values})
            self._keys = og.Controller
            self.error = ""
        except Exception as exc:                  # pragma: no cover - environment specific
            self.error = f"{exc}"
        return self

    def publish(self, img, timestamp=None):
        """Publish one frame: uint8 RGB for `isp`, anything numeric for the 32FC1 streams."""
        if self._keys is None or self.error:
            return False
        import omni.graph.core as og
        if self.key == "isp":
            data = np.ascontiguousarray(img, dtype=np.uint8)
            h, w = data.shape[:2]
        else:
            data = np.ascontiguousarray(img, dtype=np.float32)
            h, w = data.shape[:2]
        payload = data.view(np.uint8).reshape(-1)
        try:
            og.Controller.set(og.Controller.attribute(f"{self.graph_path}/Publish.inputs:data"),
                              payload)
            og.Controller.set(og.Controller.attribute(f"{self.graph_path}/Publish.inputs:width"), int(w))
            og.Controller.set(og.Controller.attribute(f"{self.graph_path}/Publish.inputs:height"), int(h))
            if timestamp is not None:
                og.Controller.set(
                    og.Controller.attribute(f"{self.graph_path}/Publish.inputs:timeStamp"),
                    float(timestamp))
                if self.info:
                    og.Controller.set(
                        og.Controller.attribute(f"{self.graph_path}/Info.inputs:timeStamp"),
                        float(timestamp))
            og.Controller.set(
                og.Controller.attribute(f"{self.graph_path}/Impulse.state:enableImpulse"), True)
            og.Controller.evaluate_sync(og.get_graph_by_path(self.graph_path))
            self.frames += 1
            return True
        except Exception as exc:                  # pragma: no cover - environment specific
            self.error = f"{exc}"
            return False

    def destroy(self):
        try:
            import omni.usd
            stage = omni.usd.get_context().get_stage()
            prim = stage.GetPrimAtPath(self.graph_path)
            if prim and prim.IsValid():
                stage.RemovePrim(self.graph_path)
        except Exception:
            pass
        self._keys = None


class Streams:
    """The streams currently being published, keyed by topic."""

    def __init__(self):
        self.streams = {}

    def ensure(self, namespace, sensor_id, key, domain=0, info=None):
        topic = topic_name(namespace, sensor_id, key)
        st = self.streams.get(topic)
        if st is None:
            st = Stream(key, topic, sensor_id, domain, info=info).build()
            self.streams[topic] = st
        return st

    def publish(self, namespace, sensor_id, key, img, domain=0, timestamp=None, info=None):
        return self.ensure(namespace, sensor_id, key, domain, info).publish(img, timestamp)

    def drop(self, topics):
        """Destroy these topics' graphs, so they disappear from `ros2 topic list`."""
        gone = 0
        for t in list(topics):
            st = self.streams.pop(t, None)
            if st is not None:
                st.destroy()
                gone += 1
        return gone

    def topics(self):
        """Every topic being published, camera_info included."""
        return sorted(list(self.streams) + [s.info_topic for s in self.streams.values()
                                            if s.info_topic])

    def errors(self):
        return {t: s.error for t, s in self.streams.items() if s.error}

    def forget(self):
        """Drop every stream without touching USD (the stage has been replaced)."""
        self.streams = {}

    def clear(self):
        for s in self.streams.values():
            s.destroy()
        self.streams = {}


def topic_name(namespace, sensor_id, key):
    """The image topic. Every image ends in `/image` so its camera_info is the sibling
    `/camera_info` that ROS tools (image_transport, stereo_image_proc, RViz) look for."""
    if key == "pseudo_depth":                  # one per stereo pair, not per eye
        return f"/{namespace}/pseudo_depth/image"
    tail = {"rectified": "rectified/image", "isp": "isp/image"}[key]
    return f"/{namespace}/{sensor_id}/{tail}"


def info_topic_name(image_topic):
    """`.../image` -> `.../camera_info`."""
    return image_topic.rsplit("/", 1)[0] + "/camera_info"


def pinhole_info(fx, fy, cx, cy, width, height, tx=0.0):
    """A camera_info for an undistorted pinhole image: D = 0 (plumb_bob), R = I, and
    P = [K | (tx, 0, 0)] with tx = -fx * baseline for the right eye of a rectified pair
    (ROS convention, left eye 0)."""
    return {"width": int(width), "height": int(height),
            "k": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
            "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "p": [fx, 0.0, cx, tx, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            "distortion_model": "plumb_bob", "d": [0.0] * 5}


def rectified_info(sensor):
    """camera_info of a sensor's rectified image, from `econ:rectified` and `econ:stereo`;
    None when the twin does not describe the rectified frame."""
    rect = getattr(sensor, "rectified", None) or {}
    if "intrinsics" not in rect or "size" not in rect:
        return None
    fx, fy, cx, cy = (float(v) for v in rect["intrinsics"])
    w, h = (int(v) for v in rect["size"])
    stereo = getattr(sensor, "stereo", None) or {}
    tx = 0.0
    if str(stereo.get("role", "")).lower() == "right" and stereo.get("baselineMM"):
        tx = -fx * float(stereo["baselineMM"]) / 1000.0
    return pinhole_info(fx, fy, cx, cy, w, h, tx)


def _sanitise(topic):
    return topic.strip("/").replace("/", "_")
