#!/usr/bin/env python3
"""Subscribe to existing /imu/data only; no control publishers or ROS clients."""
import json
import math
import time
import uuid


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    node = Node('marvin_imu_yaw_observer', enable_rosout=False, start_parameter_services=False)
    epoch = uuid.uuid4().hex

    def receive(message):
        # Humble's existing callback API supplies only the message. Require a
        # sole expected graph publisher on EVERY callback; include helper epoch
        # so cached endpoints cannot join across helper restarts.
        publishers = node.get_publishers_info_by_topic('/imu/data')
        producer = None
        if len(publishers) == 1:
            p = publishers[0]
            producer = p.node_namespace.rstrip('/')+'/'+p.node_name+':'+bytes(p.endpoint_gid).hex()+':'+epoch
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        rate = message.angular_velocity
        receipt, wall = time.monotonic(), time.time_ns()
        ros_wall = node.get_clock().now().nanoseconds
        sample = dict(source_stamp_ns=stamp, received_monotonic_seconds=receipt,
            received_wall_ns=wall, source_age_seconds=(wall-stamp)/1e9,
            receiver_clock_matches_wall=abs(ros_wall-wall) <= 5_000_000,
            frame_id=message.header.frame_id, angular_velocity=[rate.x,rate.y,rate.z],
            angular_velocity_covariance=list(message.angular_velocity_covariance),
            publisher_count=len(publishers), producer=producer)
        # Nonfinite data is still reported as a rejection, never silently lost.
        if not all(math.isfinite(v) for v in sample['angular_velocity']+sample['angular_velocity_covariance']):
            sample['angular_velocity'] = None
            sample['angular_velocity_covariance'] = None
        print(json.dumps(sample, allow_nan=False), flush=True)

    node.create_subscription(Imu, '/imu/data', receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
