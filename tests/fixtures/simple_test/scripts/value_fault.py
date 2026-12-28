#!/usr/bin/env python3
"""A value fault on a guard topic (play_launch #55, M2 (b)).

`sensor`: publishes std_msgs/Int32 on /vf_level at 10 Hz, counting 0, 1, 2,
    3, 4 and round again, so `data >= 3` holds on two messages of every five.
`guard`: takes /vf_level and publishes std_msgs/Int32 on /vf_cmd for each
    message, 0 while the level is below 3 and 1 from it on: the reaction.
"""

import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


def main():
    role = sys.argv[1]
    rclpy.init()
    node = Node(f"vf_{role}")
    if role == "sensor":
        pub = node.create_publisher(Int32, "vf_level", 10)
        count = [0]

        def tick():
            pub.publish(Int32(data=count[0] % 5))
            count[0] += 1

        node.create_timer(0.1, tick)
    else:
        pub = node.create_publisher(Int32, "vf_cmd", 10)
        node.create_subscription(
            Int32, "vf_level", lambda m: pub.publish(Int32(data=int(m.data >= 3))), 10
        )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
