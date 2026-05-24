#!/usr/bin/env python3
"""
DM-IMU-L1 ROS2 节点 — 适配 Point-LIO
发布 topic: /livox/imu (sensor_msgs/Imu)

启动:
  ros2 run dm_imu dm_imu_ros.py
  或直接:
  python3 dm_imu_ros.py

参数 (通过 ROS2 param / 命令行):
  --port /dev/ttyACM0       串口设备路径
  --imu_topic /livox/imu    发布话题名
  --frame_id body           IMU 坐标系名
  --hz 0                    发布频率限制 (0=不限制, 按原始数据率)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from dm_imu.dm_imu import DMIMU


class DMIMUNode(Node):
    def __init__(self):
        super().__init__("dm_imu_node")

        # 声明参数
        self.declare_parameter("port", "")
        self.declare_parameter("imu_topic", "/livox/imu")
        self.declare_parameter("frame_id", "body")
        self.declare_parameter("hz", 0)

        port = self.get_parameter("port").value or None
        imu_topic = self.get_parameter("imu_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.pub_hz = self.get_parameter("hz").value

        # 连接 IMU
        self.get_logger().info(f"正在连接 DM-IMU-L1 ...")
        self.imu = DMIMU(port=port)
        self.imu.open()
        self.get_logger().info(f"已连接 {self.imu.port}")

        # 发布者
        self.pub = self.create_publisher(Imu, imu_topic, 10)

        # 定时器
        period = 1.0 / self.pub_hz if self.pub_hz > 0 else 0.002
        self.timer = self.create_timer(period, self._publish_callback)

        self.last_pub_time = 0.0

        self.get_logger().info(
            f"DM-IMU 节点已启动 | topic={imu_topic} frame={self.frame_id}"
        )

    def _publish_callback(self):
        try:
            self.imu.read_data()
        except Exception:
            return
        data = self.imu.latest

        # 避免重复发布同一帧
        if data.timestamp == self.last_pub_time:
            return
        self.last_pub_time = data.timestamp

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # 四元数: DM-IMU 输出 W,X,Y,Z → ROS Imu 用 X,Y,Z,W
        qw, qx, qy, qz = data.quat
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw

        # 角速度 (rad/s)
        gx, gy, gz = data.gyro
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz

        # 加速度 (m/s^2)
        ax, ay, az = data.accel
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        # 协方差 (Point-LIO 不做硬依赖，设 -1 表示未知)
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity_covariance[0] = -1.0
        msg.linear_acceleration_covariance[0] = -1.0

        self.pub.publish(msg)

    def destroy_node(self):
        self.imu.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    # 命令行覆盖参数 (ros2 run dm_imu node --ros-args -p port:=/dev/ttyACM1)
    node = DMIMUNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
