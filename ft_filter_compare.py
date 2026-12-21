#!/usr/bin/env python3
"""Republish /aft200/wrench three ways so filters can be compared live.

  /ft_compare/raw   unfiltered (same values as /aft200/wrench, optionally tared)
  /ft_compare/lpf   2nd-order Butterworth low-pass, cutoff lpf_cutoff_hz
  /ft_compare/ema   exponential moving average y += alpha * (x - y)
  /ft_compare/oneeuro         One Euro filter: an EMA whose cutoff rises with the signal's speed
                              (smooth when still, fast when pressing/releasing)
  /ft_compare/oneeuro_cutoff  the One Euro cutoff [Hz] it is using right now, per channel

All three share the input's header stamp, so they line up sample for sample.

Run (with ft_ros2_node.py or the contact launch already running):
  python3 ft_filter_compare.py
  python3 ft_filter_compare.py --ros-args -p lpf_cutoff_hz:=5.0 -p ema_alpha:=0.03 -p tare:=true

Change while running (any of these; the other two stay in sync):
  ros2 topic pub --once /ft_compare/set_ema_alpha std_msgs/msg/Float64 "{data: 0.03}"
  ros2 topic pub --once /ft_compare/set_lpf_cutoff_hz std_msgs/msg/Float64 "{data: 5.0}"
  ros2 param set /ft_filter_compare ema_alpha 0.03
  ros2 param set /ft_filter_compare oneeuro_min_cutoff_hz 1.0
  ros2 param set /ft_filter_compare oneeuro_beta 0.1
  ros2 topic pub --once /ft_compare/set_oneeuro_min_cutoff_hz std_msgs/msg/Float64 "{data: 1.0}"
  ros2 topic pub --once /ft_compare/set_oneeuro_beta std_msgs/msg/Float64 "{data: 0.1}"
  ros2 run rqt_reconfigure rqt_reconfigure          (sliders)
  Current values are echoed on /ft_compare/settings (std_msgs/String, latched).

Parameters:
  lpf_cutoff_hz   Butterworth cutoff [Hz] (default 15), changeable at runtime
  ema_alpha       EMA weight 0..1 (default 0.1, about 17 Hz at 1000 Hz), changeable at runtime
  oneeuro_min_cutoff_hz  cutoff when the signal is still [Hz] (default 1.0; lower = less jitter)
  oneeuro_beta           cutoff increase per N/s of force change (default 0.1; higher = less lag)
  oneeuro_beta_torque    cutoff increase per Nm/s of torque change (default 2.0, about beta / 0.05 m)
  oneeuro_d_cutoff_hz    smoothing of the speed estimate [Hz] (default 1.0)
  (all One Euro values changeable at runtime)
  sample_rate_hz  sensor rate used to design the Butterworth (default 1000)
  tare            subtract the mean of the first tare_seconds from all three (default false)
  tare_seconds    default 1.0
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String


def butterworth2(cutoff_hz, fs_hz):
    """Biquad coefficients (b0, b1, b2, a1, a2) of a 2nd-order Butterworth low-pass (bilinear transform)."""
    k = math.tan(math.pi * cutoff_hz / fs_hz)
    norm = 1.0 / (1.0 + math.sqrt(2.0) * k + k * k)
    b0 = k * k * norm
    return b0, 2.0 * b0, b0, 2.0 * (k * k - 1.0) * norm, (1.0 - math.sqrt(2.0) * k + k * k) * norm


def to_array(msg):
    f, t = msg.wrench.force, msg.wrench.torque
    return np.array([f.x, f.y, f.z, t.x, t.y, t.z])


def to_msg(header, values):
    msg = WrenchStamped()
    msg.header = header
    w = msg.wrench
    w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z = map(float, values)
    return msg


class FilterCompare(Node):
    def __init__(self):
        super().__init__("ft_filter_compare")
        self.fs = float(self.declare_parameter("sample_rate_hz", 1000.0).value)
        self.cutoff = float(self.declare_parameter(
            "lpf_cutoff_hz", 15.0,
            ParameterDescriptor(description="Butterworth cutoff [Hz]",
                                floating_point_range=[FloatingPointRange(from_value=0.1, to_value=self.fs / 2 - 1, step=0.0)]),
        ).value)
        self.alpha = float(self.declare_parameter(
            "ema_alpha", 0.1,
            ParameterDescriptor(description="EMA weight: y += alpha * (x - y)",
                                floating_point_range=[FloatingPointRange(from_value=0.001, to_value=1.0, step=0.0)]),
        ).value)
        def positive(name, default, text):
            return float(self.declare_parameter(name, default, ParameterDescriptor(
                description=text, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=100.0, step=0.0)])).value)
        self.oe_min_cutoff = positive("oneeuro_min_cutoff_hz", 1.0, "One Euro cutoff when still [Hz]")
        self.oe_beta = positive("oneeuro_beta", 0.1, "One Euro: cutoff increase per N/s")
        self.oe_beta_torque = positive("oneeuro_beta_torque", 2.0, "One Euro: cutoff increase per Nm/s")
        self.oe_d_cutoff = positive("oneeuro_d_cutoff_hz", 1.0, "One Euro: speed estimate smoothing [Hz]")
        self.tare = bool(self.declare_parameter("tare", False).value)
        self.tare_seconds = float(self.declare_parameter("tare_seconds", 1.0).value)
        input_topic = self.declare_parameter("input_topic", "/aft200/wrench").value
        if not 0.0 < self.cutoff < self.fs / 2:
            raise ValueError(f"lpf_cutoff_hz must be between 0 and {self.fs / 2} Hz")
        if not 0.0 < self.alpha <= 1.0:
            raise ValueError("ema_alpha must be in (0, 1]")

        self.b0, self.b1, self.b2, self.a1, self.a2 = butterworth2(self.cutoff, self.fs)
        self.z1 = self.z2 = None  # biquad state per channel (transposed direct form II)
        self.ema = None
        self.last_lpf = None
        self.oe = None       # One Euro output per channel
        self.oe_speed = None  # smoothed |dx/dt| estimate per channel
        self.offset = np.zeros(6)
        self.tare_samples = [] if self.tare else None
        self.tare_start = None
        self.count = 0

        self.pub_raw = self.create_publisher(WrenchStamped, "/ft_compare/raw", 100)
        self.pub_lpf = self.create_publisher(WrenchStamped, "/ft_compare/lpf", 100)
        self.pub_ema = self.create_publisher(WrenchStamped, "/ft_compare/ema", 100)
        self.pub_oe = self.create_publisher(WrenchStamped, "/ft_compare/oneeuro", 100)
        self.pub_oe_cut = self.create_publisher(WrenchStamped, "/ft_compare/oneeuro_cutoff", 100)
        self.create_subscription(WrenchStamped, input_topic, self.on_wrench, 1000)
        self.create_timer(5.0, self.report_rate)

        # Runtime changes: topics forward to set_parameters, so params, topics and rqt_reconfigure agree.
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.create_subscription(Float64, "/ft_compare/set_ema_alpha",
                                 lambda m: self.request("ema_alpha", m.data), 10)
        self.create_subscription(Float64, "/ft_compare/set_lpf_cutoff_hz",
                                 lambda m: self.request("lpf_cutoff_hz", m.data), 10)
        self.create_subscription(Float64, "/ft_compare/set_oneeuro_min_cutoff_hz",
                                 lambda m: self.request("oneeuro_min_cutoff_hz", m.data), 10)
        self.create_subscription(Float64, "/ft_compare/set_oneeuro_beta",
                                 lambda m: self.request("oneeuro_beta", m.data), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_settings = self.create_publisher(String, "/ft_compare/settings", latched)
        self.get_logger().info(f"{input_topic} -> /ft_compare/raw, lpf, ema, oneeuro, oneeuro_cutoff, tare={self.tare}")
        self.announce()

    def ema_cutoff_hz(self, alpha):
        return -math.log(1.0 - alpha) * self.fs / (2 * math.pi) if alpha < 1 else math.inf

    def announce(self):
        text = (f"LPF Butterworth 2nd order {self.cutoff:g} Hz | "
                f"EMA alpha {self.alpha:g} (about {self.ema_cutoff_hz(self.alpha):.1f} Hz at {self.fs:g} Hz) | "
                f"OneEuro min_cutoff {self.oe_min_cutoff:g} Hz, beta {self.oe_beta:g} (torque {self.oe_beta_torque:g}), "
                f"d_cutoff {self.oe_d_cutoff:g} Hz")
        self.pub_settings.publish(String(data=text))
        self.get_logger().info(text)

    def request(self, name, value):
        result = self.set_parameters([Parameter(name, Parameter.Type.DOUBLE, float(value))])[0]
        if not result.successful:
            self.get_logger().error(f"{name}={value} 거부: {result.reason}")

    def on_set_parameters(self, params):
        changes = {}
        for p in params:
            if p.name == "ema_alpha":
                v = float(p.value)
                if not 0.0 < v <= 1.0:
                    return SetParametersResult(successful=False, reason="ema_alpha must be in (0, 1]")
                changes["alpha"] = v
            elif p.name == "lpf_cutoff_hz":
                v = float(p.value)
                if not 0.0 < v < self.fs / 2:
                    return SetParametersResult(successful=False, reason=f"lpf_cutoff_hz must be in (0, {self.fs / 2:g})")
                changes["cutoff"] = v
            elif p.name in ("oneeuro_min_cutoff_hz", "oneeuro_d_cutoff_hz"):
                if not float(p.value) > 0.0:
                    return SetParametersResult(successful=False, reason=f"{p.name} must be > 0")
                changes[p.name] = float(p.value)
            elif p.name in ("oneeuro_beta", "oneeuro_beta_torque"):
                if not float(p.value) >= 0.0:
                    return SetParametersResult(successful=False, reason=f"{p.name} must be >= 0")
                changes[p.name] = float(p.value)
            elif p.name in ("sample_rate_hz", "tare", "tare_seconds", "input_topic"):
                return SetParametersResult(successful=False, reason=f"{p.name} is fixed at start; restart the node")
        self.oe_min_cutoff = changes.get("oneeuro_min_cutoff_hz", self.oe_min_cutoff)
        self.oe_d_cutoff = changes.get("oneeuro_d_cutoff_hz", self.oe_d_cutoff)
        self.oe_beta = changes.get("oneeuro_beta", self.oe_beta)
        self.oe_beta_torque = changes.get("oneeuro_beta_torque", self.oe_beta_torque)
        if "alpha" in changes:
            self.alpha = changes["alpha"]  # EMA state is kept, so the output does not jump
        if "cutoff" in changes:
            self.cutoff = changes["cutoff"]
            self.b0, self.b1, self.b2, self.a1, self.a2 = butterworth2(self.cutoff, self.fs)
            self.z1 = None  # restart the biquad from the next sample to avoid a transient
        if changes:
            self.announce()
        return SetParametersResult(successful=True)

    def on_wrench(self, msg):
        x = to_array(msg)
        if self.tare_samples is not None:  # still taring: collect, publish nothing
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.tare_start is None:
                self.tare_start = now
                self.get_logger().warning(f"영점 측정 중: {self.tare_seconds:g}초 동안 센서를 건드리지 마세요")
            self.tare_samples.append(x)
            if now - self.tare_start < self.tare_seconds:
                return
            self.offset = np.mean(self.tare_samples, axis=0)
            self.get_logger().info(f"영점 완료 ({len(self.tare_samples)} samples)")
            self.tare_samples = None
            return
        x = x - self.offset

        if self.ema is None:  # start the EMA at the first sample to avoid a step from zero
            self.ema = x.copy()
        if self.z1 is None:  # (re)start the biquad in steady state at its last output (or the first sample)
            start = self.last_lpf if self.last_lpf is not None else x
            self.z1 = start * (1.0 - self.b0)
            self.z2 = start * (self.b2 - self.a2)
        lpf = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * lpf + self.z2
        self.z2 = self.b2 * x - self.a2 * lpf
        self.last_lpf = lpf
        self.ema += self.alpha * (x - self.ema)
        oe, cutoff = self.one_euro(x)

        self.pub_raw.publish(to_msg(msg.header, x))
        self.pub_lpf.publish(to_msg(msg.header, lpf))
        self.pub_ema.publish(to_msg(msg.header, self.ema))
        self.pub_oe.publish(to_msg(msg.header, oe))
        self.pub_oe_cut.publish(to_msg(msg.header, cutoff))
        self.count += 1

    def one_euro(self, x):
        """One Euro filter (Casiez et al., CHI 2012), all 6 channels at once, fixed dt = 1 / sample_rate_hz."""
        dt = 1.0 / self.fs
        alpha = lambda fc: 1.0 / (1.0 + 1.0 / (2.0 * math.pi * fc * dt))
        if self.oe is None:
            self.oe = x.copy()
            self.oe_speed = np.zeros(6)
            return self.oe.copy(), np.full(6, self.oe_min_cutoff)
        speed = (x - self.oe) / dt
        self.oe_speed += alpha(self.oe_d_cutoff) * (speed - self.oe_speed)
        beta = np.array([self.oe_beta] * 3 + [self.oe_beta_torque] * 3)
        cutoff = self.oe_min_cutoff + beta * np.abs(self.oe_speed)
        a = 1.0 / (1.0 + 1.0 / (2.0 * math.pi * cutoff * dt))
        self.oe += a * (x - self.oe)
        return self.oe.copy(), cutoff

    def report_rate(self):
        if self.count == 0:
            self.get_logger().warning("입력 없음: /aft200/wrench 가 발행 중인지 확인하세요", throttle_duration_sec=10.0)
        else:
            rate = self.count / 5.0
            self.get_logger().info(f"{rate:.0f} Hz", throttle_duration_sec=30.0)
            if abs(rate - self.fs) > 0.2 * self.fs:
                self.get_logger().warning(
                    f"입력 {rate:.0f} Hz 가 sample_rate_hz {self.fs:g} 와 다릅니다. "
                    f"-p sample_rate_hz:={rate:.0f} 로 다시 실행해야 LPF 차단 주파수가 맞습니다",
                    throttle_duration_sec=30.0,
                )
        self.count = 0


def main():
    rclpy.init()
    node = FilterCompare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
