import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped, Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import tf_transformations
import math


class DifferentialDriveNode(Node):
    def __init__(self):
        super().__init__('diff_drive_node')

        self.declare_parameter('wheel_radius',     0.05)
        self.declare_parameter('wheel_separation', 0.18)
        self.declare_parameter('robot_name',       'robot1')
        self.declare_parameter('init_x',           0.0)
        self.declare_parameter('init_y',           0.0)
        self.declare_parameter('init_yaw',         0.0)

        self.r          = self.get_parameter('wheel_radius').value
        self.L          = self.get_parameter('wheel_separation').value
        self.robot_name = self.get_parameter('robot_name').value
        self.x          = self.get_parameter('init_x').value
        self.y          = self.get_parameter('init_y').value
        self.theta      = self.get_parameter('init_yaw').value

        self.get_logger().info(
            f'diff_drive_node iniciado — robot: {self.robot_name} '
            f'en ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)'
        )

        self.odom_frame = f'{self.robot_name}/odom'
        self.base_frame = f'{self.robot_name}/base_footprint'

        self.angle_r = 0.0
        self.angle_l = 0.0
        self.v       = 0.0
        self.omega   = 0.0

        self.odom_pub       = self.create_publisher(Odometry,   'odom',         10)
        self.joint_pub      = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)

        self.t_prev = self.get_clock().now()
        self.create_timer(0.05, self.timer_cb)

    def cmd_vel_cb(self, msg: Twist):
        self.v     = msg.linear.x
        self.omega = msg.angular.z

    def timer_cb(self):
        now = self.get_clock().now()
        dt  = (now - self.t_prev).nanoseconds / 1e9
        self.t_prev = now

        # Integración odométrica
        self.x     += self.v * math.cos(self.theta) * dt
        self.y     += self.v * math.sin(self.theta) * dt
        self.theta += self.omega * dt
        self.theta  = math.atan2(math.sin(self.theta), math.cos(self.theta))

        phi_r = (self.v + self.omega * self.L / 2.0) / self.r
        phi_l = (self.v - self.omega * self.L / 2.0) / self.r
        self.angle_r += phi_r * dt
        self.angle_l += phi_l * dt

        stamp = now.to_msg()
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, self.theta)

        # TF odom -> base_footprint
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id  = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = q[0]
        tf_msg.transform.rotation.y = q[1]
        tf_msg.transform.rotation.z = q[2]
        tf_msg.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(tf_msg)

        # Odometría
        odom = Odometry()
        odom.header.stamp       = stamp
        odom.header.frame_id    = self.odom_frame
        odom.child_frame_id     = self.base_frame
        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.position.z    = 0.0
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x  = self.v
        odom.twist.twist.angular.z = self.omega
        odom.pose.covariance[0]   = 0.01
        odom.pose.covariance[7]   = 0.01
        odom.pose.covariance[35]  = 0.01
        odom.twist.covariance[0]  = 0.001
        odom.twist.covariance[35] = 0.001
        self.odom_pub.publish(odom)

        # JointState
        js = JointState()
        js.header.stamp = stamp
        js.name     = ['wheel_r_joint', 'wheel_l_joint']
        js.position = [self.angle_r, self.angle_l]
        js.velocity = [phi_r, phi_l]
        js.effort   = [0.0, 0.0]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = DifferentialDriveNode()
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