#!/usr/bin/env python3
"""Publish AIDIN AFT200 readings as geometry_msgs/WrenchStamped.

Run:  python3 ft_ros2_node.py
      python3 ft_ros2_node.py --ros-args -p bias:=true -p rate:=200
Plot: ros2 run rqt_plot rqt_plot /aft200/wrench/wrench/force/x
Noise: 1 s mean/std/p-p of the raw samples always go to logs/ft_noise/ (off: -p noise_log:=false);
       summary: python3 ft_noise_report.py
"""
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from ft_noise_log import NoiseLogger
from ft_reader import DEFAULT_IP, DEFAULT_PORT, NoDataError, open_sensor, report_no_data


class FtPublisher(Node):
    def __init__(self):
        super().__init__("aft200_publisher")
        self.ip = self.declare_parameter("ip", DEFAULT_IP).value
        self.port = self.declare_parameter("port", DEFAULT_PORT).value
        self.can = self.declare_parameter("can_interface", "none").value  # e.g. "can0" (CANable); none = eCAN
        self.can = "" if self.can in ("", "none") else self.can
        self.sensor_id = self.declare_parameter("sensor_id", 1).value
        self.temp_comp = self.declare_parameter("temp_comp", True).value
        self.bias = self.declare_parameter("bias", False).value
        self.rate = self.declare_parameter("rate", 0).value  # 0 keeps the sensor's current rate
        self.frame_id = self.declare_parameter("frame_id", "aft200").value
        self.topic = self.declare_parameter("topic", "aft200/wrench").value  # 2nd sensor: aft200_2/wrench
        self.publisher = self.create_publisher(WrenchStamped, self.topic, 10)
        self.noise_log = NoiseLogger(self.can or "ecan") if self.declare_parameter("noise_log", True).value else None

    def publish_wrench(self, wrench):
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.wrench.force.x = wrench.fx
        msg.wrench.force.y = wrench.fy
        msg.wrench.force.z = wrench.fz
        msg.wrench.torque.x = wrench.tx
        msg.wrench.torque.y = wrench.ty
        msg.wrench.torque.z = wrench.tz
        self.publisher.publish(msg)

    def run(self):
        with open_sensor(self.ip, self.port, self.sensor_id, self.temp_comp, 2.0, self.can) as sensor:
            if self.rate:
                sensor.set_sample_rate(self.rate)
            if self.bias:
                sensor.bias()
            sensor.start()
            self.get_logger().info(f"{self.can or f'{self.ip}:{self.port}'} -> /{self.topic}")
            while rclpy.ok():
                try:
                    wrench = sensor.read()
                    self.publish_wrench(wrench)
                    if self.noise_log:
                        self.noise_log.add(wrench)
                except NoDataError:
                    self.get_logger().warning("no F/T data for 2 s")
                    report_no_data(sensor)
                except Exception:
                    if not rclpy.ok():  # Ctrl+C shut ROS down between read and publish
                        break
                    raise


def main():
    rclpy.init()
    node = FtPublisher()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except OSError as exc:
        if node.can:
            node.get_logger().error(
                f"{node.can}: {exc}. CANable이 꽂혀 있고 `sudo ip link set {node.can} up type can bitrate 1000000` "
                "을 했는지 확인하세요.")
        else:
            node.get_logger().error(
                f"eCAN {node.ip}:{node.port}: {exc}. 경로와 다른 프로그램의 접속 여부를 확인하세요."
            )
    finally:
        if node.noise_log:
            node.noise_log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
