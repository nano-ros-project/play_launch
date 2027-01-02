#!/usr/bin/env python3
"""Queue overwrite fixture (#700).

`pub`: publishes std_msgs/Header at 100 Hz, each with a fresh stamp.
`slow`: a depth-1 subscription that sleeps 50 ms per message, so its queue
is full almost always and samples are overwritten before they are taken.
`fast`: a depth-10 subscription that returns at once, so nothing waits.
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header


def main():
    role = sys.argv[1]
    rclpy.init()
    node = Node(f"queue_{role}")
    if role == "pub":
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        pub = node.create_publisher(Header, "queue_probe", qos)

        def tick():
            msg = Header()
            msg.stamp = node.get_clock().now().to_msg()
            msg.frame_id = "probe"
            pub.publish(msg)

        node.create_timer(0.01, tick)
    elif role == "slow":
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Header, "queue_probe", lambda _m: time.sleep(0.05), qos)
    else:
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Header, "queue_probe", lambda _m: None, qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
