import csv
import math
import os
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def get_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class OdomLoggerNode(Node):
    def __init__(self):
        super().__init__('odom_logger_node')
        self.declare_parameter('output_csv', 'experimento_odometria.csv')

        sim_time_enabled = bool(self.get_parameter('use_sim_time').value)
        filename = self.get_parameter('output_csv').get_parameter_value().string_value

        full_path = os.path.abspath(os.path.expanduser(filename))
        parent_dir = os.path.dirname(full_path)
        if parent_dir:
            os.makedirs(parent_dir, exist_ok=True)

        self.csv_file = open(full_path, mode='w', newline='', buffering=1)
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'stamp_s', 'sim_time_s',
            'x_odom', 'y_odom', 'theta_odom',
            'x_gt', 'y_gt', 'theta_gt',
            'erro_pos_m', 'erro_theta_rad'
        ])

        self.latest_gt = None
        self.create_subscription(Odometry, '/ground_truth', self.gt_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.get_logger().info(
            f'Gravando dados em: {full_path} (use_sim_time={sim_time_enabled})'
        )

    def gt_callback(self, msg: Odometry):
        self.latest_gt = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            get_yaw(msg.pose.pose.orientation)
        )

    def odom_callback(self, msg: Odometry):
        if self.latest_gt is None:
            return

        t_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_ns = self.get_clock().now().nanoseconds
        t_sim = now_ns * 1e-9 if now_ns >= 0 else 0.0

        xo = msg.pose.pose.position.x
        yo = msg.pose.pose.position.y
        to = get_yaw(msg.pose.pose.orientation)

        xg, yg, tg = self.latest_gt

        err_pos = math.hypot(xo - xg, yo - yg)
        err_theta = abs(normalize_angle(to - tg))

        self.writer.writerow([
            f'{t_stamp:.4f}', f'{t_sim:.4f}',
            f'{xo:.5f}', f'{yo:.5f}', f'{to:.5f}',
            f'{xg:.5f}', f'{yg:.5f}', f'{tg:.5f}',
            f'{err_pos:.5f}', f'{err_theta:.5f}'
        ])

    def destroy_node(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OdomLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
