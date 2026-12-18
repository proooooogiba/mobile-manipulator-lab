#!/usr/bin/env python3
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import rclpy
from motion import AXES, DRIVE, HOME, targets
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


class Arm(Node):
    def __init__(self):
        super().__init__("arm_demo")
        self.commands = [self.create_publisher(Float64, f"/arm/{axis}/cmd", 1) for axis in AXES]
        self.joints = {}
        self.pose = None
        self.create_subscription(JointState, "/joint_states", self.on_state, 1)
        self.create_subscription(Odometry, "/odom", self.on_pose, 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def on_state(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def on_pose(self, msg):
        self.pose = msg.pose.pose

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, values):
        for pub, value in zip(self.commands, values):
            pub.publish(Float64(data=value))

    def wait_ready(self):
        # MAVProxy startup can take several seconds without spinning the ROS executor.
        self.pose = None
        self.joints.clear()
        initial_time = self.seconds()
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.pose
                and self.seconds() > initial_time + 0.15
                and set(AXES) <= self.joints.keys()
                and all(p.get_subscription_count() for p in self.commands)
                and self.tf.can_transform("odom", "tool", Time())
            ):
                return
        raise RuntimeError(
            f"Нет данных стенда. odom={self.pose is not None}, "
            f"joints={list(self.joints)}, clock={self.seconds()}. См. run/launch.log"
        )

    def move(self, console, writer):
        start = self.seconds()
        deadline = time.monotonic() + 100
        next_sample = 0.0
        step = -1
        while rclpy.ok():
            if time.monotonic() > deadline:
                raise TimeoutError("Остановилось время симуляции")
            rclpy.spin_once(self, timeout_sec=0.05)
            t = self.seconds() - start
            if t < next_sample:
                continue
            next_sample = t + 0.032
            if step + 1 < len(DRIVE) and t >= DRIVE[step + 1][0]:
                step += 1
                _, rc1, rc3 = DRIVE[step]
                if console:
                    console.sendline(f"rc 1 {rc1}")
                    console.sendline(f"rc 3 {rc3}")
            cmd = targets(t)
            self.send(cmd)
            q = self.pose.orientation
            p = self.pose.position
            tilt = math.degrees(math.acos(max(-1, 1 - 2 * (q.x * q.x + q.y * q.y))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if writer:
                writer.writerow(
                    [
                        time.time(),
                        t,
                        rc1,
                        rc3,
                        p.x,
                        p.y,
                        p.z,
                        yaw,
                        tilt,
                        *(self.joints[a] for a in AXES),
                        *cmd,
                    ]
                )
            if t >= 13:
                return


def drive(node, script):
    import pexpect

    out = Path("run")
    out.mkdir(exist_ok=True)
    with (out / "console.log").open("w") as log, (out / "telemetry.csv").open("w") as data:
        writer = csv.writer(data)
        writer.writerow(
            [
                "unix",
                "t",
                "rc1",
                "rc3",
                "x",
                "y",
                "z",
                "yaw",
                "tilt_deg",
                *AXES,
                *("cmd_" + a for a in AXES),
            ]
        )
        cli = pexpect.spawn(script, encoding="utf-8", codec_errors="replace", timeout=45)
        cli.logfile_read = log
        cli.delaybeforesend = 0.008
        stopped = False
        try:
            cli.expect("ArduPilot Ready")
            cli.sendline("set flushlogs true")
            cli.sendline("mode MANUAL")
            cli.expect("DO_SET_MODE: ACCEPTED")
            cli.sendline("rc 1 1500")
            cli.sendline("rc 3 1500")
            cli.expect("EKF3 IMU0 origin set", timeout=75)
            # MAV_SYS_STATUS_PREARM_CHECK becomes healthy after the IMUs agree.
            for _ in range(30):
                cli.sendline("status SYS_STATUS")
                cli.expect(r"onboard_control_sensors_health\s*:\s*(\d+)", timeout=5)
                if int(cli.match.group(1)) & (1 << 28):
                    break
                time.sleep(1)
            else:
                raise RuntimeError("SITL не прошёл проверки. См. run/console.log")
            cli.sendline("param show ARMING_SKIPCHK")
            cli.sendline("arm throttle")
            cli.expect(r"\bARMED\b", timeout=12)
            node.get_logger().info("MAVProxy → MANUAL, ARMED. Запускаю траекторию ROS 2.")
            node.wait_ready()
            node.move(cli, writer)
            cli.sendline("disarm")
            cli.expect("DISARMED", timeout=10)
            stopped = True
        finally:
            if cli.isalive():
                if not stopped:
                    cli.sendline("rc 3 1500")
                    cli.sendline("rc 1 1500")
                    cli.sendline("disarm")
                time.sleep(0.5)
                cli.sendeof()
                result = cli.expect([pexpect.EOF, pexpect.TIMEOUT], timeout=6)
                cli.close(force=True)
                # MAVProxy 1.8.71 returns 1 even on normal EOF.
                if stopped and (
                    result or cli.exitstatus not in (0, 1) or "Traceback" in cli.before
                ):
                    raise RuntimeError("Ошибка закрытия MAVProxy. См. run/console.log")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", help="Start a local simulation via sitl-start.sh")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Arm()
    try:
        node.wait_ready()
        if args.sitl:
            drive(node, args.sitl)
        else:
            node.move(None, None)
    finally:
        if rclpy.ok():
            node.send(HOME)
            rclpy.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
