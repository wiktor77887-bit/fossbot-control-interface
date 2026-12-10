import time
from collections import deque

import matplotlib.pyplot as plt
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Dashboard(Node):

    def __init__(self):
        super().__init__('dashboard')
        self.history = self.declare_parameter('history', 20.0).value
        self.plot_speed_limit = self.declare_parameter('plot_speed_limit', 0.25).value
        self.plot_min_range = self.declare_parameter('plot_min_range', 1.0).value
        self.start = time.monotonic()
        self.times = deque()
        self.speeds = deque()
        self.xs = []
        self.ys = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        t = time.monotonic() - self.start
        self.times.append(t)
        self.speeds.append(msg.twist.twist.linear.x)
        while t - self.times[0] > self.history:
            self.times.popleft()
            self.speeds.popleft()
        self.xs.append(msg.pose.pose.position.x)
        self.ys.append(msg.pose.pose.position.y)


def main(args=None):
    rclpy.init(args=args)
    node = Dashboard()

    plt.ion()
    fig, (ax_v, ax_xy) = plt.subplots(1, 2, figsize=(11, 4))
    line_v, = ax_v.plot([], [])
    ax_v.set_title('Linear velocity (/odom)')
    ax_v.set_xlabel('time [s]')
    ax_v.set_ylabel('v [m/s]')
    ax_v.grid(True)
    ax_v.set_ylim(-node.plot_speed_limit, node.plot_speed_limit)
    line_xy, = ax_xy.plot([], [])
    robot_dot, = ax_xy.plot([], [], 'o', color='red', markersize=8, label='robot')
    start_dot, = ax_xy.plot([], [], 'o', color='green', markersize=6, label='start')
    ax_xy.legend(loc='upper right')
    ax_xy.set_title('Trajectory (/odom)')
    ax_xy.set_xlabel('x [m]')
    ax_xy.set_ylabel('y [m]')
    ax_xy.set_aspect('equal', adjustable='box')
    ax_xy.grid(True)

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            end = time.monotonic() + 0.1
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)
            line_v.set_data(list(node.times), list(node.speeds))
            line_xy.set_data(node.xs, node.ys)
            if node.xs:
                robot_dot.set_data([node.xs[-1]], [node.ys[-1]])
                start_dot.set_data([node.xs[0]], [node.ys[0]])
            if node.times:
                now = node.times[-1]
                ax_v.set_xlim(max(0.0, now - node.history), max(now, node.history))
                cx = (min(node.xs) + max(node.xs)) / 2
                cy = (min(node.ys) + max(node.ys)) / 2
                span = max(max(node.xs) - min(node.xs),
                            max(node.ys) - min(node.ys))
                half = max(span / 2 + 0.2, node.plot_min_range / 2)
                ax_xy.set_xlim(cx - half, cy + half)
                ax_xy.set_ylim(cy - half, cy + half)
            fig.canvas.draw_idle()
            fig.canvas.flush_events()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
