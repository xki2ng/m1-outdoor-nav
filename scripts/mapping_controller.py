#!/usr/bin/env python3
"""Mapping control service: start/stop FAST-LIO map publishing."""

import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


class MappingController(Node):
    def __init__(self):
        super().__init__("mapping_controller")
        self.srv = self.create_service(
            SetBool, "~/mapping_control", self.handle
        )
        self.get_logger().info("Mapping control ready: ros2 service call /mapping_control std_srvs/srv/SetBool")

    def handle(self, req, resp):
        target_node = "/laser_mapping"
        if req.data:
            self.set_param(target_node, "publish.map_en", True)
            self.set_param(target_node, "publish.scan_publish_en", True)
            self.set_param(target_node, "publish.dense_publish_en", True)
            self.set_param(target_node, "publish.scan_bodyframe_pub_en", True)
            resp.message = "Mapping ON — map + clouds publishing"
        else:
            self.set_param(target_node, "publish.map_en", False)
            self.set_param(target_node, "publish.scan_publish_en", False)
            self.set_param(target_node, "publish.dense_publish_en", False)
            self.set_param(target_node, "publish.scan_bodyframe_pub_en", False)
            resp.message = "Mapping OFF — publishing paused"
        resp.success = True
        return resp

    def set_param(self, node, name, value):
        from rclpy.parameter import Parameter
        from rcl_interfaces.srv import SetParameters
        from rclpy.parameter_service import _describe_parameter

        client = self.create_client(SetParameters, f"{node}/set_parameters")
        if not client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f"Cannot reach {node}")
            return
        req = SetParameters.Request()
        req.parameters = [Parameter(name, value=value).to_parameter_msg()]
        client.call_async(req)
        self.get_logger().info(f"  {name} = {value}")


def main():
    rclpy.init()
    node = MappingController()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
