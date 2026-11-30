#!/usr/bin/env python3
"""Check an e-con camera's ROS 2 topics from any machine on the network.

Subscribes to every topic under the camera's namespace for a few seconds and prints, per topic:
messages received, rate, and for images the size, encoding and whether there is a real picture in
it; for camera_info the size, fx, cx and the stereo P[3] (Tx).

    source /opt/ros/humble/setup.bash          # or jazzy
    export ROS_DOMAIN_ID=0                     # the Domain ID in the e-con Camera Control window
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    python3 check_ros_topics.py                       # namespace NetraVis6L_USB, 10 s
    python3 check_ros_topics.py NetraVis6L_USB_01 20  # another camera, 20 s

Images are a few MB each: on Linux raise the receive buffer once, or they never arrive while the
small topics (camera_info, imu, tf) do:
    sudo sysctl -w net.core.rmem_max=16777216
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu

NS = "/" + (sys.argv[1] if len(sys.argv) > 1 else "NetraVis6L_USB").strip("/")
SECONDS = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
TYPES = {"sensor_msgs/msg/Image": Image, "sensor_msgs/msg/CameraInfo": CameraInfo,
         "sensor_msgs/msg/Imu": Imu}


def rmem_warning():
    try:
        v = int(open("/proc/sys/net/core/rmem_max").read())
        if v < 8 * 1024 * 1024:
            print(f"WARNING net.core.rmem_max = {v}: images (MB each) will likely not arrive.\n"
                  f"        sudo sysctl -w net.core.rmem_max=16777216\n")
    except OSError:
        pass


def image_info(m):
    ch = {"mono8": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "32FC1": 1, "16UC1": 1, "mono16": 1}.get(m.encoding)
    dt = np.float32 if m.encoding == "32FC1" else np.uint16 if m.encoding in ("16UC1", "mono16") else np.uint8
    try:
        a = np.frombuffer(bytes(m.data), dt).astype(np.float64)
        a = a[np.isfinite(a)]
        real = a.size and a.std() > 0
        return f"{m.width}x{m.height} {m.encoding:6s} mean {a.mean():8.2f} std {a.std():7.2f} " \
               f"{'OK' if real else 'FLAT (no picture)'}" + ("" if ch else "")
    except Exception as exc:
        return f"{m.width}x{m.height} {m.encoding} ({exc})"


def main():
    rmem_warning()
    rclpy.init()
    node = rclpy.create_node("econ_topic_check")
    time.sleep(2.0)                                   # discovery
    topics = {}
    deadline = time.time() + 5
    while time.time() < deadline and not topics:
        for name, types in node.get_topic_names_and_types():
            if name.startswith(NS + "/") and types[0] in TYPES:
                topics[name] = TYPES[types[0]]
        if not topics:
            rclpy.spin_once(node, timeout_sec=0.5)
    if not topics:
        print(f"No topics under {NS}. Check: same ROS_DOMAIN_ID as the window, "
              f"RMW_IMPLEMENTATION=rmw_fastrtps_cpp, both machines on the same network, "
              f"and that publishing is on (Enable ROS + Publish GT, or a camera's Publish).")
        all_ns = sorted({n.split('/')[1] for n, _t in node.get_topic_names_and_types() if n.count('/') > 1})
        print(f"Namespaces seen: {all_ns or 'none'}")
        return 1
    got = {t: [] for t in topics}
    subs = [node.create_subscription(cls, t, (lambda m, t=t: got[t].append((time.time(), m))),
                                     qos_profile_sensor_data) for t, cls in topics.items()]
    print(f"Listening to {len(topics)} topics under {NS} for {SECONDS:g} s ...\n")
    t_end = time.time() + SECONDS
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    silent = 0
    for t in sorted(topics):
        rows = got[t]
        if not rows:
            print(f"  {t:52s}   0 msgs   SILENT")
            silent += 1
            continue
        dur = max(rows[-1][0] - rows[0][0], 1e-6)
        hz = (len(rows) - 1) / dur if len(rows) > 1 else 0.0
        m = rows[-1][1]
        if isinstance(m, Image):
            extra = image_info(m)
        elif isinstance(m, CameraInfo):
            extra = f"{m.width}x{m.height} fx {m.k[0]:.1f} cx {m.k[2]:.1f} Tx {m.p[3]:.3f} " \
                    f"model {m.distortion_model or '-'}"
        else:
            extra = ""
        print(f"  {t:52s} {len(rows):4d} msgs {hz:5.1f} Hz  {extra}")
    print(f"\n{len(topics) - silent} of {len(topics)} topics delivering"
          + ("" if not silent else " -- a silent image topic with its camera_info arriving is "
                                   "almost always net.core.rmem_max (see the top of this script)"))
    for s in subs:
        node.destroy_subscription(s)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if not silent else 2


if __name__ == "__main__":
    sys.exit(main())
