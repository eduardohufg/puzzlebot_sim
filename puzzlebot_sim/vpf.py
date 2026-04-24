import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class VPFController(Node):
    def __init__(self):
        super().__init__('vpf_controller')

        self.declare_parameter('k_att',        0.5)
        self.declare_parameter('k_rep',        0.4)
        self.declare_parameter('d_influence',  1.2)
        self.declare_parameter('d_stop',       0.25)
        self.declare_parameter('v_max',        0.3)
        self.declare_parameter('omega_max',    1.2)
        self.declare_parameter('k_ang',        1.5)
        self.declare_parameter('dt',           0.1)
        self.declare_parameter('warmup_msgs',  15)

        self.k_att       = self.get_parameter('k_att').value
        self.k_rep       = self.get_parameter('k_rep').value
        self.d_influence = self.get_parameter('d_influence').value
        self.d_stop      = self.get_parameter('d_stop').value
        self.v_max       = self.get_parameter('v_max').value
        self.omega_max   = self.get_parameter('omega_max').value
        self.k_ang       = self.get_parameter('k_ang').value
        dt               = self.get_parameter('dt').value
        self.warmup_msgs = self.get_parameter('warmup_msgs').value

        self.pose      = {'robot1': None, 'robot2': None, 'robot3': None}
        self.msg_count = {'robot1': 0,    'robot2': 0,    'robot3': 0}

        self.create_subscription(Odometry, '/robot1/odom',
                                 lambda msg: self._odom_cb(msg, 'robot1'), 10)
        self.create_subscription(Odometry, '/robot2/odom',
                                 lambda msg: self._odom_cb(msg, 'robot2'), 10)
        self.create_subscription(Odometry, '/robot3/odom',
                                 lambda msg: self._odom_cb(msg, 'robot3'), 10)

        self.cmd_pub = self.create_publisher(Twist, '/robot1/cmd_vel', 10)

        self.create_timer(dt, self.control_loop)
        self.get_logger().info('VPFController iniciado — esperando odometría...')

    def _odom_cb(self, msg: Odometry, name: str):
        p = msg.pose.pose
        self.pose[name] = (
            p.position.x,
            p.position.y,
            yaw_from_quaternion(p.orientation),
        )
        self.msg_count[name] += 1

    def _ready(self) -> bool:
        return all(self.msg_count[r] >= self.warmup_msgs
                   for r in ('robot1', 'robot2', 'robot3'))

    def control_loop(self):
        if not self._ready():
            return

        p1 = self.pose['robot1']
        p2 = self.pose['robot2']
        p3 = self.pose['robot3']

        if p1 is None or p2 is None or p3 is None:
            return

        x1, y1, theta1 = p1
        x2, y2, _      = p2
        x3, y3, _      = p3

        # ── Distancia al objetivo ─────────────────────────────────────
        dx_goal = x3 - x1
        dy_goal = y3 - y1
        d_goal  = math.hypot(dx_goal, dy_goal)

        if d_goal < self.d_stop:
            self._publish_stop()
            self.get_logger().info(
                f'Objetivo alcanzado — d={d_goal:.3f}m',
                throttle_duration_sec=3.0,
            )
            return

        # ── Fuerza atractiva (proporcional a distancia) ───────────────
        fx_att = self.k_att * dx_goal
        fy_att = self.k_att * dy_goal

        # ── Fuerza repulsiva desde robot2 ─────────────────────────────
        dx_obs = x1 - x2
        dy_obs = y1 - y2
        d_obs  = math.hypot(dx_obs, dy_obs)

        fx_rep = 0.0
        fy_rep = 0.0
        blend  = 0.0

        if d_obs < self.d_influence and d_obs > 1e-6:
            mag    = self.k_rep * (1.0 / d_obs - 1.0 / self.d_influence) / (d_obs ** 2)
            fx_rep = mag * (dx_obs / d_obs)
            fy_rep = mag * (dy_obs / d_obs)

        # ── Dirección de navegación ───────────────────────────────────
        angle_to_goal = math.atan2(dy_goal, dx_goal)

        if d_obs >= self.d_influence:
            # Sin obstáculo cerca: ir directo al objetivo
            angle_desired = angle_to_goal
        else:
            # Mezcla suave entre dirección al goal y dirección VPF total
            blend    = (self.d_influence - d_obs) / self.d_influence
            fx_tot   = fx_att + fx_rep
            fy_tot   = fy_att + fy_rep
            angle_vpf = math.atan2(fy_tot, fx_tot)
            da = math.atan2(
                math.sin(angle_vpf - angle_to_goal),
                math.cos(angle_vpf - angle_to_goal),
            )
            angle_desired = angle_to_goal + blend * da

        # ── Unicycle ──────────────────────────────────────────────────
        angle_error = math.atan2(
            math.sin(angle_desired - theta1),
            math.cos(angle_desired - theta1),
        )

        # Velocidad lineal: proporcional a distancia, frenada si hay error angular
        v     = min(self.v_max, self.k_att * d_goal) * max(0.0, math.cos(angle_error))
        omega = max(-self.omega_max, min(self.omega_max, self.k_ang * angle_error))

        self._publish_cmd(v, omega)

        self.get_logger().info(
            f'd_goal={d_goal:.2f}m  d_obs={d_obs:.2f}m  '
            f'blend={blend:.2f}  v={v:.2f}  w={omega:.2f}',
            throttle_duration_sec=0.5,
        )

    def _publish_cmd(self, v: float, omega: float):
        msg = Twist()
        msg.linear.x  = float(v)
        msg.angular.z = float(omega)
        self.cmd_pub.publish(msg)

    def _publish_stop(self):
        self._publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = VPFController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()