#!/usr/bin/env python3

import math
import time

import rclpy
from can_msgs.msg import Epsvcu, Motorcommands
from rclpy.node import Node


class EpsStepTest(Node):
    def __init__(self):
        super().__init__("eps_step_test")
        self.declare_parameter("step_angle_deg", 3.0)
        self.declare_parameter("baseline_sec", 2.0)
        self.declare_parameter("step_sec", 3.0)
        self.declare_parameter("return_sec", 2.0)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("feedback_timeout_sec", 1.0)

        self.step_angle_deg = self.get_parameter("step_angle_deg").value
        self.baseline_sec = self.get_parameter("baseline_sec").value
        self.step_sec = self.get_parameter("step_sec").value
        self.return_sec = self.get_parameter("return_sec").value
        self.publish_rate_hz = self.get_parameter("publish_rate_hz").value
        self.feedback_timeout_sec = self.get_parameter("feedback_timeout_sec").value

        if not all(math.isfinite(v) for v in (
                self.step_angle_deg, self.baseline_sec, self.step_sec,
                self.return_sec, self.publish_rate_hz,
                self.feedback_timeout_sec)):
            raise ValueError("All numeric parameters must be finite")
        if abs(self.step_angle_deg) < 0.1 or abs(self.step_angle_deg) > 5.0:
            raise ValueError("step_angle_deg must be between 0.1 and 5 degrees")
        if min(self.baseline_sec, self.step_sec, self.return_sec) <= 0.0:
            raise ValueError("All phase durations must be positive")
        if self.publish_rate_hz < 20.0 or self.feedback_timeout_sec <= 0.0:
            raise ValueError("publish_rate_hz must be >=20 and feedback timeout >0")

        self.feedback = None
        self.feedback_time = None
        self.publisher = self.create_publisher(Motorcommands, "/motorcommands", 10)
        self.subscription = self.create_subscription(
            Epsvcu, "/eps/data", self.feedback_callback, 10)
        self.get_logger().warn(
            f"EPS step test active: {self.step_angle_deg:.2f} deg step; ensure vehicle is secured")

    def feedback_callback(self, msg):
        self.feedback = msg
        self.feedback_time = time.monotonic()

    def wait_for_feedback(self):
        deadline = time.monotonic() + self.feedback_timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.feedback is not None:
                if self.feedback.eps_fault_code != 0:
                    raise RuntimeError(
                        f"EPS fault code is {self.feedback.eps_fault_code}; aborting")
                return self.feedback.eps_actual_angle
        raise TimeoutError("No EPS feedback received on /eps/data")

    def publish_command(self, enabled, angle_deg=0.0):
        msg = Motorcommands()
        msg.eps_motor_enable = enabled
        msg.eps_motor_control_mode = 1
        msg.eps_motor_target_torque = 0.0
        msg.eps_motor_target_angle = float(angle_deg)
        self.publisher.publish(msg)

    def hold_angle(self, angle_deg, duration_sec):
        deadline = time.monotonic() + duration_sec
        period = 1.0 / self.publish_rate_hz
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            if self.feedback_time is None or (
                    time.monotonic() - self.feedback_time > self.feedback_timeout_sec):
                raise TimeoutError("EPS feedback timed out during test")
            if self.feedback.eps_fault_code != 0:
                raise RuntimeError(
                    f"EPS fault code is {self.feedback.eps_fault_code}; aborting")
            self.publish_command(True, angle_deg)
            time.sleep(period)

    def run_test(self):
        baseline = self.wait_for_feedback()
        step_target = baseline + self.step_angle_deg
        if abs(step_target) > 90.0:
            raise ValueError("Step target exceeds EPS feedback range of +/-90 degrees")

        self.get_logger().info(f"Initial feedback angle: {baseline:.3f} deg")
        self.get_logger().info(f"Holding baseline for {self.baseline_sec:.2f} s")
        self.hold_angle(baseline, self.baseline_sec)
        self.get_logger().info(f"Step target: {step_target:.3f} deg")
        self.hold_angle(step_target, self.step_sec)
        self.get_logger().info(f"Returning to baseline: {baseline:.3f} deg")
        self.hold_angle(baseline, self.return_sec)

    def stop_eps(self):
        self.publish_command(False)
        rclpy.spin_once(self, timeout_sec=0.05)


def main():
    print("EPS 阶跃测试将向 EPS 发送目标转角命令。")
    print("请确认车辆已固定、转向机构周围无障碍，且平衡控制器未运行。")
    try:
        answer = input("确认开始阶跃测试？请输入 true 继续，其他输入取消: ")
    except EOFError:
        print("未收到确认输入，测试已取消。")
        return

    if answer.strip().lower() not in ("true", "t", "yes", "y", "1"):
        print("未确认，测试已取消。")
        return

    rclpy.init()
    node = None
    try:
        node = EpsStepTest()
        node.run_test()
        node.get_logger().info("EPS step test completed")
    except (ValueError, RuntimeError, TimeoutError) as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f"EPS step test not started: {exc}")
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warn("Interrupted; disabling EPS")
    finally:
        if node is not None:
            node.stop_eps()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
