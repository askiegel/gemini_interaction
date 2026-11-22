#!/usr/bin/env python3

import os
import socket
import uuid
import threading
import time

import rclpy
from flask import Flask, Response, jsonify
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


HOST = "0.0.0.0"
PORT = 8091
IMAGE_TOPIC = "/image_raw/compressed"
FRAME_TIMEOUT_SECONDS = 3.0


app = Flask(__name__)

lock = threading.Lock()

latest_jpeg = None
latest_timestamp = None
latest_source_stamp = None
latest_frame_monotonic = None

ros_ready = False
identity = {"robot_id": os.getenv("CAMERA_ROBOT_ID"), "hostname": socket.gethostname(),
            "domain_id": int(os.getenv("ROS_DOMAIN_ID", "0")), "session": str(uuid.uuid4())}
graph_snapshot = {}
graph_received = None
latest_publisher_gid = None


def publisher_gids(node, topic):
    return sorted(bytes(info.endpoint_gid).hex() for info in node.get_publishers_info_by_topic(topic))


def graph_status():
    with lock:
        result = dict(graph_snapshot)
        received = graph_received
    result["fresh"] = received is not None and 0 <= time.monotonic() - received < 1.5
    return result



class CameraRelayNode(Node):

    def __init__(self):
        super().__init__(
            "camera_http_relay"
        )

        self.subscription = self.create_subscription(
            CompressedImage,
            IMAGE_TOPIC,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.graph_timer = self.create_timer(0.5, self.refresh_graph)
        self.refresh_graph()

        self.get_logger().info(
            f"Camera HTTP relay subscribed to {IMAGE_TOPIC}"
        )

    def refresh_graph(self):
        global graph_snapshot, graph_received
        snapshot = {"domain_id": identity["domain_id"],
                    "camera_publishers": publisher_gids(self, IMAGE_TOPIC),
                    "lidar_publishers": publisher_gids(self, "/scan"),
                    "cmd_vel_publishers": publisher_gids(self, "/cmd_vel"),
                    "cmd_vel_subscribers": sorted(bytes(info.endpoint_gid).hex()
                        for info in self.get_subscriptions_info_by_topic("/cmd_vel"))}
        with lock:
            graph_snapshot = snapshot
            graph_received = time.monotonic()

    def image_callback(self, message):
        global latest_jpeg
        global latest_timestamp
        global latest_source_stamp
        global latest_frame_monotonic
        global latest_publisher_gid

        try:
            publishers = publisher_gids(self, IMAGE_TOPIC)
            if len(publishers) != 1:
                with lock:
                    latest_jpeg = None
                    latest_source_stamp = None
                    latest_frame_monotonic = None
                    latest_publisher_gid = None
                return
            jpeg = bytes(
                message.data
            )

            if not jpeg:
                self.get_logger().warning(
                    "Received empty compressed camera frame."
                )
                return

            timestamp = (
                f"{message.header.stamp.sec}."
                f"{message.header.stamp.nanosec:09d}"
            )
            source_stamp = (
                int(message.header.stamp.sec),
                int(message.header.stamp.nanosec),
            )

            now = time.monotonic()

            with lock:
                latest_publisher_gid = publishers[0]
                latest_jpeg = jpeg
                latest_timestamp = timestamp
                latest_source_stamp = source_stamp
                latest_frame_monotonic = now

        except Exception as exc:
            self.get_logger().error(
                f"Camera frame processing failed: {exc}"
            )


def ros_spin():
    global ros_ready

    rclpy.init(args=None)
    identity["domain_id"] = rclpy.get_default_context().get_domain_id()

    node = CameraRelayNode()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    ros_ready = True

    try:
        executor.spin()

    finally:
        ros_ready = False

        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


def camera_is_running():
    with lock:
        last_frame = latest_frame_monotonic

    if last_frame is None:
        return False

    return (
        time.monotonic() - last_frame
        <= FRAME_TIMEOUT_SECONDS
    )


@app.get("/")
def root():
    return jsonify(
        {
            "ok": True,
            "service":
                "mini_pupper_camera_relay",
            "image_topic":
                IMAGE_TOPIC,
            "camera_running":
                camera_is_running(),
            "ros_ready":
                ros_ready,
            "endpoints": [
                "/status",
                "/camera/latest.jpg",
            ],
        }
    )


@app.get("/status")
def status():
    with lock:
        timestamp = latest_timestamp
        has_frame = (
            latest_jpeg is not None
        )

    return jsonify(
        {
            "ok": True,
            "service":
                "mini_pupper_camera_relay",
            "image_topic":
                IMAGE_TOPIC,
            "camera_running":
                camera_is_running(),
            "ros_ready":
                ros_ready,
            "has_frame":
                has_frame,
            "latest_timestamp":
                timestamp,
            "identity": identity,
            "graph": graph_status(),
        }
    )


@app.get("/camera/latest.jpg")
def latest_camera_frame():
    with lock:
        jpeg = latest_jpeg
        source_stamp = latest_source_stamp
        received = latest_frame_monotonic
        publisher_gid = latest_publisher_gid

    age = time.monotonic() - received if received is not None else None
    graph = graph_status()
    if (jpeg is None or age is None or not 0 <= age < 1.5 or graph.get("fresh") is not True
            or graph.get("camera_publishers") != [publisher_gid]):
        return jsonify(
            {
                "ok": False,
                "error":
                    "No camera frame received yet.",
                "camera_running":
                    False,
            }
        ), 503

    headers = {
        "Cache-Control":
            "no-store, no-cache, "
            "must-revalidate",
    }
    headers.update({"X-Robot-Id": identity["robot_id"] or "unconfigured",
                    "X-ROS-Domain-Id": str(identity["domain_id"]),
                    "X-Camera-Session": identity["session"],
                    "X-Camera-Publisher-Gid": publisher_gid,
                    "X-Frame-Age-Seconds": str(age)})
    if source_stamp is not None:
        sec, nanosec = source_stamp
        headers.update({
            "X-Mayday-Source-Stamp-Sec": str(sec),
            "X-Mayday-Source-Stamp-Nanosec": str(nanosec),
            "X-Mayday-Source-Stamp-Ns": str(
                sec * 1_000_000_000 + nanosec
            ),
        })
    return Response(jpeg, mimetype="image/jpeg", headers=headers)


def main():
    ros_thread = threading.Thread(
        target=ros_spin,
        daemon=True,
        name="camera-relay-ros",
    )

    ros_thread.start()

    app.run(
        host=HOST,
        port=PORT,
        debug=False,
        threaded=True,
    )


if __name__ == "__main__":
    main()
