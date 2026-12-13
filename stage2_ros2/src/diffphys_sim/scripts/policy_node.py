#!/usr/bin/env python3
"""Streamed delayed adapter: D(t), goal-p(t), odom(t+dt) -> command(t+2dt)."""
import collections
import csv
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import AccelStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from diffphys_sim.policy_core import Policy, quaternion_matrix


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def odom_values(msg):
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
    R = quaternion_matrix([q.x, q.y, q.z, q.w])
    return np.array([p.x, p.y, p.z], dtype=np.float32), R, R @ np.array([v.x, v.y, v.z], dtype=np.float32)


class PolicyNode(Node):
    def __init__(self):
        super().__init__('policy')
        for k, v in [('checkpoint', ''), ('speed', 2.0), ('margin', 0.2),
                     ('goal', [4.0, 0.0, 1.4]), ('start_time', 2.0),
                     ('run_dir', '/tmp/diffphys'), ('agent_id', 'uav_0')]:
            self.declare_parameter(k, v)
        get = lambda k: self.get_parameter(k).value
        self.goal = np.array(get('goal'), dtype=np.float32)
        self.start = get('start_time')
        self.policy = Policy(get('checkpoint'), get('speed'), get('margin'))
        self.dt, self.tolerance = 1.0 / 15.0, 0.02
        self.odoms = collections.deque(maxlen=240)
        self.images = collections.deque(maxlen=30)
        self.last_image = -1.0
        self.last_clock = -1.0
        self.failed = False
        self.cmd = self.create_publisher(AccelStamped, 'command', 20)
        self.fault = self.create_publisher(String, 'policy_fault', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 100)
        self.create_subscription(Image, 'depth/image', self.on_image, qos_profile_sensor_data)
        self.create_timer(0.02, self.watchdog)
        path = Path(get('run_dir')); path.mkdir(parents=True, exist_ok=True)
        self.log_file = open(path / (get('agent_id') + '_policy.csv'), 'w', newline='')
        self.log = csv.writer(self.log_file)
        self.log.writerow(['depth_t','pose_t','state_t','publish_sim_t','due_t','ax','ay','az'])
        self.get_logger().info('Strict checkpoint load PASSED; CPU; streamed-delayed adapter')

    def fail(self, reason):
        if not self.failed:
            self.failed = True
            self.get_logger().error(reason)
        msg = String(); msg.data = reason; self.fault.publish(msg)

    def on_odom(self, msg):
        self.odoms.append((seconds(msg.header.stamp), msg))
        self.process()

    def on_image(self, msg):
        t = seconds(msg.header.stamp)
        if t < self.start or self.failed:
            return
        if t <= self.last_image:
            self.fail('duplicate_or_out_of_order_depth'); return
        if self.last_image >= self.start and t - self.last_image > 0.15:
            self.fail('depth_gap'); return
        self.last_image = t
        self.images.append((t, msg))
        self.process()

    def process(self):
        if self.failed or not self.odoms:
            return
        while self.images:
            t, image = self.images[0]
            wanted = t + self.dt
            if self.odoms[-1][0] < wanted:
                return
            self.images.popleft()  # each image updates GRU exactly once
            pose_t, pose = min(self.odoms, key=lambda entry: abs(entry[0] - t))
            state_t, state = min(self.odoms, key=lambda entry: abs(entry[0] - wanted))
            now = self.get_clock().now().nanoseconds * 1e-9
            due = t + 2 * self.dt
            if abs(pose_t-t) > self.tolerance or abs(state_t-wanted) > self.tolerance:
                self.fail('state_alignment'); return
            if now > due - 0.005:
                self.fail('inference_deadline_before_compute'); return
            try:
                if image.encoding != '32FC1' or image.width != 64 or image.height != 48:
                    raise ValueError('Depth must be 32FC1 64x48')
                dtype = np.dtype('>f4' if image.is_bigendian else '<f4')
                depth = np.ndarray((image.height, image.width), dtype=dtype,
                                   buffer=bytes(image.data), strides=(image.step, 4)).astype(np.float32)
                pos_at_image, _, _ = odom_values(pose)
                _, R, world_v = odom_values(state)
                acceleration, _ = self.policy.step(depth, R, world_v, self.goal-pos_at_image)
            except Exception as exc:
                self.fail(str(exc)); return
            now = self.get_clock().now().nanoseconds * 1e-9
            if now > due:
                self.fail('inference_deadline_after_compute'); return
            command = AccelStamped()
            ns = round(due * 1e9)
            command.header.stamp.sec, command.header.stamp.nanosec = divmod(ns, 10**9)
            command.header.frame_id = 'world'
            command.accel.linear.x, command.accel.linear.y, command.accel.linear.z = map(float, acceleration)
            self.cmd.publish(command)
            self.log.writerow([t,pose_t,state_t,now,due,*map(float,acceleration)])
            self.log_file.flush()

    def watchdog(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now + 1e-6 < self.last_clock:
            self.policy.reset(); self.odoms.clear(); self.images.clear()
            self.fail('clock_reset_requires_new_launch')
        self.last_clock = now
        if now > self.start + 0.4 and now - self.last_image > 0.2:
            self.fail('missing_depth')


def main():
    rclpy.init()
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_file.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
