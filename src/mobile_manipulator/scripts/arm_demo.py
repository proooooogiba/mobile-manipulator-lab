#!/usr/bin/env python3
import argparse
import csv
import math
from pathlib import Path
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

AXES = ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "tool_roll")
HOME = (0.0,) * 6
KEYS = [
    (0.0, HOME),
    (2.6, (-1.05, 0.43, 0.22, -0.70, 0.54, 1.10)),
    (5.0, (0.05, -0.29, -0.39, 0.56, -0.42, -0.25)),
    (7.8, (1.15, 0.36, 0.26, 1.00, 0.70, -1.20)),
    (10.2, (0.45, -0.20, -0.53, -0.28, 0.05, 0.20)),
    (12.0, HOME),
]
# Simulation seconds, RC1 steering and RC3 throttle in microseconds.
DRIVE = [(0, 1500, 1630), (3, 1680, 1660), (5, 1500, 1630),
         (7, 1330, 1650), (9, 1500, 1610), (11, 1500, 1500)]


def targets(t):
    for (start, a), (end, b) in zip(KEYS, KEYS[1:]):
        if t <= end:
            u = (t - start) / (end - start)
            s = u * u * (3 - 2 * u)
            return tuple(x + s * (y - x) for x, y in zip(a, b))
    return HOME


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
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.pose and self.seconds() > 0 and set(AXES) <= self.joints.keys()
                    and all(p.get_subscription_count() for p in self.commands)
                    and self.tf.can_transform("odom", "tool", Time())):
                return
        raise RuntimeError(f"Нет данных стенда. odom={self.pose is not None}, "
                           f"joints={list(self.joints)}, clock={self.seconds()}. См. run/launch.log")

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
            tilt = math.degrees(math.acos(max(-1, 1 - 2 * (q.x*q.x + q.y*q.y))))
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            if writer:
                writer.writerow([time.time(), t, rc1, rc3, p.x, p.y, p.z, yaw, tilt,
                                 *(self.joints[a] for a in AXES), *cmd])
            if t >= 13:
                return


def drive(node, script):
    import pexpect

    out = Path("run")
    out.mkdir(exist_ok=True)
    with (out / "console.log").open("w") as log, (out / "telemetry.csv").open("w") as data:
        writer = csv.writer(data)
        writer.writerow(["unix", "t", "rc1", "rc3", "x", "y", "z", "yaw", "tilt_deg",
                         *AXES, *("cmd_" + a for a in AXES)])
        cli = pexpect.spawn(script, encoding="utf-8", codec_errors="replace", timeout=45)
        cli.logfile_read = log
        cli.delaybeforesend = 0.015
        try:
            cli.expect("online system|Mode [A-Z]+|Received [0-9]+ parameters")
            cli.sendline("mode MANUAL")
            cli.sendline("rc 1 1500")
            cli.sendline("rc 3 1500")
            for _ in range(15):
                cli.sendline("arm throttle")
                if cli.expect([r"\bARMED\b", pexpect.TIMEOUT], timeout=3) == 0:
                    break
            else:
                raise RuntimeError("SITL не подтвердил ARM. См. run/console.log")
            node.get_logger().info("MAVProxy → MANUAL, ARMED. Запускаю траекторию ROS 2.")
            node.wait_ready()
            node.move(cli, writer)
            cli.sendline("disarm")
            cli.expect("DISARMED", timeout=10)
        finally:
            if cli.isalive():
                cli.sendline("rc 3 1500")
                cli.sendline("rc 1 1500")
                cli.sendline("disarm")
                cli.sendcontrol("c")
                cli.expect([pexpect.EOF, pexpect.TIMEOUT], timeout=4)
                cli.close(force=True)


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
