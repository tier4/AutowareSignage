# This Python file uses the following encoding: utf-8
import os

import rclpy
from rclpy.node import Node

import requests
from signage_fms_client.fms_api import FmsApi
from std_msgs.msg import String


class FMSClient(Node):
    def __init__(self, node):
        self._node = node
        node.declare_parameter("post_request_time", 8.0)
        self._post_request_time = (
            node.get_parameter("post_request_time").get_parameter_value().double_value
        )
        self.AUTOWARE_IP = os.getenv("AUTOWARE_IP", "localhost")
        self.AUTOWARE_PORT = os.getenv("AUTOWARE_PORT", "")
        self._fms_api = FmsApi(
            os.getenv("FMS_URL", ""),
            self._post_order,
            node.get_logger(),
            self._post_request_time,
        )
        self.schedule_pub_ = node.create_publisher(String, "/signage/active_schedule", 10)
        self.timer = node.create_timer(self._post_request_time + 0.5, self.pub_schedule)

    def _post_order(self, url, timeout):
        # Web.Auto Agent に FMS API の呼び出しを中継してもらう
        respond = requests.post(
            "http://{}:{}/v1/services/order".format(self.AUTOWARE_IP, self.AUTOWARE_PORT),
            json={"method": "get", "url": url, "body": {}},
            timeout=timeout,
        )
        return respond.status_code, respond.text

    def pub_schedule(self):
        try:
            msg = String()
            msg.data = self._fms_api.fetch_schedule()
            self.schedule_pub_.publish(msg)
        except Exception as e:
            self._node.get_logger().warning(
                "Unable to get the task from FMS, ERROR: " + str(e), throttle_duration_sec=5
            )


def main(args=None):

    rclpy.init(args=args)
    node = Node("signage_fms_client")

    signage_fms_client = FMSClient(node)

    while True:
        rclpy.spin_once(node, timeout_sec=0.01)


if __name__ == "__main__":
    main()
