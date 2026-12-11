#!/usr/bin/env python3
"""
nav_replay_tf_static.py

rosbag の /tf_static を読み、まとめて /tf_static に出し続ける (transient local)。
/tf_static は記録の先頭に 1 回だけあるので、途中から再生すると届かない。`ros2 bag play` で流すと、
再生が終わると配信者が消えて、後から起動したノードが受け取れない。そのため終了するまで配信者を残す。
"""

import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
from tools.common.bag import MessageDeserializer, open_reader  # noqa: E402


def read_static_transforms(bag_path: str) -> TFMessage:
    reader = open_reader(bag_path, topics=["/tf_static"])
    deserializer = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    merged = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        for transform in deserializer.deserialize(topic, data).transforms:
            merged[transform.child_frame_id] = transform
    return TFMessage(transforms=list(merged.values()))


def main() -> None:
    if len(sys.argv) != 2:
        print("使い方: nav_replay_tf_static.py <rosbag>", file=sys.stderr)
        sys.exit(2)
    message = read_static_transforms(sys.argv[1])
    rclpy.init()
    node = Node("nav_replay_tf_static")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(TFMessage, "/tf_static", qos)
    publisher.publish(message)
    node.get_logger().info(f"/tf_static を出しました: {len(message.transforms)} 件")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
