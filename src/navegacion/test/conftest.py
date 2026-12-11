"""Isolate the node tests from any real robot on the network.

The tests create real rclpy nodes that publish (status, maps, plans; some of them cmd_vel
through the action tests). On a network where the robot runs on the default domain, that would
reach it: run them on a private domain, discovered only on this machine.
"""

import os

os.environ["ROS_DOMAIN_ID"] = os.environ.get("NAVEGACION_TEST_DOMAIN_ID", "87")
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ["ROS_STATIC_PEERS"] = ""
