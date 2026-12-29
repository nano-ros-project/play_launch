#!/usr/bin/env python3
"""The reaction to a reported fault (play_launch #545).

`guard`: publishes std_msgs/Header on vr_status at 10 Hz with fresh stamps;
    every twentieth message's frame_id is "fault", the others "ok". Two
    seconds apart, each fault's FTTI (a second) ends before the next: a
    fault recurring while one is owed shares its reaction, and an answer to
    an "ok" message after the fault may be a reaction (a node that latches).
`answers`: on a "fault" message, publishes a Header carrying ITS stamp on
    vr_cmd_answers: the reaction answers the reported message.
`stale`: on a "fault" message, publishes the stamp of the message before
    it (an "ok" one) on vr_cmd_stale: it answers data from before the fault.
`react`: on a "fault" message, publishes its stamp on vr_mid; `relay`
    re-publishes each vr_mid message on vr_cmd_relay with a fresh stamp, so
    the reaction is real and timely, but nothing on vr_cmd_relay links to
    the fault.
"""

import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header


def main():
    role = sys.argv[1]
    rclpy.init()
    node = Node(f"vr_{role}")
    if role == "guard":
        pub = node.create_publisher(Header, "vr_status", 10)
        count = [0]

        def tick():
            count[0] += 1
            frame = "fault" if count[0] % 20 == 0 else "ok"
            pub.publish(Header(stamp=node.get_clock().now().to_msg(), frame_id=frame))

        node.create_timer(0.1, tick)
    elif role == "relay":
        pub = node.create_publisher(Header, "vr_cmd_relay", 10)
        node.create_subscription(
            Header,
            "vr_mid",
            lambda m: pub.publish(
                Header(stamp=node.get_clock().now().to_msg(), frame_id="stop")
            ),
            10,
        )
    else:
        topic = {"answers": "vr_cmd_answers", "stale": "vr_cmd_stale", "react": "vr_mid"}[role]
        pub = node.create_publisher(Header, topic, 10)
        last = [None]

        def on_status(m):
            if m.frame_id == "fault":
                stamp = last[0] if role == "stale" else m.stamp
                if stamp is not None:
                    pub.publish(Header(stamp=stamp, frame_id="stop"))
            last[0] = m.stamp

        node.create_subscription(Header, "vr_status", on_status, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
