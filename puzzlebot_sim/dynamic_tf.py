import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
import tf_transformations
import math


class DifferentialJointStatePublisher(Node):
    def __init__(self):
        super().__init__('differential_joint_state_publisher')

        # ── Parámetros ───────────────────────────────────────────────────
        self.declare_parameter('wheel_radius',     0.05)
        self.declare_parameter('wheel_separation', 0.18)
        self.declare_parameter('circle_radius',    1.0)
        self.declare_parameter('period',           15.0)

        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.R = self.get_parameter('circle_radius').value
        self.T = self.get_parameter('period').value

        # ── Velocidades ──────────────────────────────────────────────────
        self.v     = 2 * math.pi * self.R / self.T
        self.omega = self.v / self.R
        self.phi_r = (self.v + self.omega * self.L / 2) / self.r
        self.phi_l = (self.v - self.omega * self.L / 2) / self.r

        self.get_logger().info(
            f'φ_r={self.phi_r:.3f} rad/s  φ_l={self.phi_l:.3f} rad/s'
        )

        # ── Estado ───────────────────────────────────────────────────────
        self.x       = self.R
        self.y       = 0.0
        self.theta   = math.pi / 2
        self.angle_r = 0.0
        self.angle_l = 0.0

        # ── Publishers ───────────────────────────────────────────────────
        # robot_state_publisher escucha /joint_states y publica los TFs de ruedas
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Solo necesitamos el TF del cuerpo: map → base_footprint
        self.tf_broadcaster = TransformBroadcaster(self)

        self.dt     = 0.05
        self.t_prev = self.get_clock().now()
        self.create_timer(self.dt, self.timer_cb)

    def timer_cb(self):
        now = self.get_clock().now()
        dt  = (now - self.t_prev).nanoseconds / 1e9
        self.t_prev = now

        # ── Cinemática diferencial ───────────────────────────────────────
        v_r = self.phi_r * self.r
        v_l = self.phi_l * self.r

        v     = (v_r + v_l) / 2.0
        omega = (v_r - v_l) / self.L

        self.x     += v * math.cos(self.theta) * dt
        self.y     += v * math.sin(self.theta) * dt
        self.theta += omega * dt
        self.theta  = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.angle_r += self.phi_r * dt
        self.angle_l += self.phi_l * dt

        stamp = now.to_msg()

        # ── TF: map → base_footprint (posición del robot) ────────────────
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = stamp
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id  = 'base_footprint'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, self.theta)
        tf_msg.transform.rotation.x = q[0]
        tf_msg.transform.rotation.y = q[1]
        tf_msg.transform.rotation.z = q[2]
        tf_msg.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(tf_msg)

        # ── JointState: rotación de cada rueda ───────────────────────────
        # robot_state_publisher toma estos valores y publica los TFs
        # base_footprint → wheel_r_joint y base_footprint → wheel_l_joint
        js = JointState()
        js.header.stamp = stamp
        js.name         = ['wheel_r_joint', 'wheel_l_joint']  # nombres exactos del URDF
        js.position     = [self.angle_r,     self.angle_l]    # radianes acumulados
        js.velocity     = [self.phi_r,        self.phi_l]     # rad/s
        js.effort       = [0.0,               0.0]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = DifferentialJointStatePublisher()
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