import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range, PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, TransformStamped
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener


class SonarProcessorNode(Node):
    def __init__(self):
        super().__init__('sonar_processor_node')

        sim_time_enabled = bool(self.get_parameter('use_sim_time').value)
        self.get_logger().info(f'sonar_processor_node iniciado com use_sim_time={sim_time_enabled}')

        # Configuração explícita dos 2 sonares (frontal e traseiro)
        self.sonar_specs = {
            'frontal': {
                'topic': '/sonar/frontal',
                'frame_id': 'sonar_front_link',
                'xyz': [0.2167, -0.0890, 0.0750],
                'rpy': [0.0, 0.0, 0.0],
            },
            'traseiro': {
                'topic': '/sonar/traseiro',
                'frame_id': 'sonar_rear_link',
                'xyz': [0.0037, -0.0890, 0.0730],
                'rpy': [0.0, 0.0, math.pi],
            },
        }

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_sonar_tfs()

        self.latest_ranges = {}
        for name, spec in self.sonar_specs.items():
            self.create_subscription(
                Range,
                spec['topic'],
                lambda msg, n=name: self._range_callback(n, msg),
                10,
            )

        self.pc_robot_pub = self.create_publisher(PointCloud2, '/sonar/points_robot', 10)
        self.pc_map_pub = self.create_publisher(PointCloud2, '/sonar/map_points', 10)
        self.cones_pub = self.create_publisher(MarkerArray, '/sonar/cones', 10)

        self.map_points = []
        self.timer = self.create_timer(0.05, self._process_timer)

    def _safe_now_msg(self):
        now = self.get_clock().now()
        # Se use_sim_time=True e /clock ainda não publicou, evita stamp negativo/inválido
        if now.nanoseconds < 0:
            return rclpy.time.Time(seconds=0, nanoseconds=0).to_msg()
        return now.to_msg()

    def publish_static_sonar_tfs(self):
        transforms = []
        now_msg = self._safe_now_msg()
        for _, spec in self.sonar_specs.items():
            t = TransformStamped()
            t.header.stamp = now_msg
            t.header.frame_id = 'base_link'
            t.child_frame_id = spec['frame_id']
            t.transform.translation.x = float(spec['xyz'][0])
            t.transform.translation.y = float(spec['xyz'][1])
            t.transform.translation.z = float(spec['xyz'][2])
            qx, qy, qz, qw = self._rpy_to_quat(*spec['rpy'])
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            transforms.append(t)
        self.static_broadcaster.sendTransform(transforms)

    @staticmethod
    def _rpy_to_quat(roll, pitch, yaw):
        cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        return qx, qy, qz, qw

    def _range_callback(self, name: str, msg: Range):
        self.latest_ranges[name] = msg

    def _process_timer(self):
        now_msg = self._safe_now_msg()
        marker_array = MarkerArray()
        robot_pts = []

        for idx, (name, spec) in enumerate(self.sonar_specs.items()):
            msg = self.latest_ranges.get(name)
            if msg is None:
                continue

            sensor_frame = spec['frame_id']
            if msg.header.frame_id and msg.header.frame_id != sensor_frame:
                self.get_logger().debug(
                    f"[{name}] msg.header.frame_id='{msg.header.frame_id}' difere de '{sensor_frame}'; usando '{sensor_frame}'."
                )

            r = float(msg.range)
            valid = math.isfinite(r) and (msg.min_range <= r <= msg.max_range)

            cone = Marker()
            cone.header.frame_id = sensor_frame
            cone.header.stamp = now_msg
            cone.ns = 'sonar_cones'
            cone.id = idx
            cone.type = Marker.LINE_LIST
            cone.action = Marker.ADD
            cone.scale.x = 0.005
            cone.color.r = 0.0 if valid else 0.7
            cone.color.g = 0.8 if valid else 0.2
            cone.color.b = 1.0 if valid else 0.2
            cone.color.a = 0.7

            dist_vis = r if valid else min(msg.max_range, 1.0)
            half_angle = float(msg.field_of_view) * 0.5
            for sign in (-1.0, 1.0):
                ang = sign * half_angle
                cone.points.append(self._pt(0.0, 0.0, 0.0))
                cone.points.append(self._pt(dist_vis * math.cos(ang), dist_vis * math.sin(ang), 0.0))
            marker_array.markers.append(cone)

            if valid:
                p_sensor = np.array([r, 0.0, 0.0, 1.0], dtype=float)
                try:
                    tf_base_sensor = self.tf_buffer.lookup_transform(
                        'base_link',
                        sensor_frame,
                        rclpy.time.Time(),
                    )
                    p_base = self._apply_tf(tf_base_sensor, p_sensor)
                    robot_pts.append(p_base[:3])

                    tf_odom_sensor = self.tf_buffer.lookup_transform(
                        'odom',
                        sensor_frame,
                        rclpy.time.Time(),
                    )
                    p_odom = self._apply_tf(tf_odom_sensor, p_sensor)
                    self.map_points.append(p_odom[:3])
                except Exception as exc:
                    self.get_logger().warn(
                        f"[{name}] Falha no lookup_transform para '{sensor_frame}': {exc}",
                        throttle_duration_sec=2.0,
                    )

        self.cones_pub.publish(marker_array)

        if robot_pts:
            self.pc_robot_pub.publish(
                self._make_pc2('base_link', np.asarray(robot_pts, dtype=np.float32), now_msg)
            )
        if self.map_points:
            self.pc_map_pub.publish(
                self._make_pc2('odom', np.asarray(self.map_points, dtype=np.float32), now_msg)
            )

    @staticmethod
    def _pt(x, y, z):
        return Point(x=float(x), y=float(y), z=float(z))

    @staticmethod
    def _apply_tf(tf_msg, p_homog):
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
            [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
        ], dtype=float)
        trans = np.array([t.x, t.y, t.z], dtype=float)
        out = np.ones(4, dtype=float)
        out[:3] = rot @ p_homog[:3] + trans
        return out

    @staticmethod
    def _make_pc2(frame_id: str, pts: np.ndarray, stamp_msg) -> PointCloud2:
        msg = PointCloud2()
        msg.header.stamp = stamp_msg
        msg.header.frame_id = frame_id
        msg.height = 1
        msg.width = int(pts.shape[0])
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = pts.tobytes()
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = SonarProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
