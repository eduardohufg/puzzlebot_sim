import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf_transformations
import math
from tf2_ros import StaticTransformBroadcaster

class StaticTFPublisher(Node):

    def __init__(self):
        super().__init__('static_tf_publisher')
        self.get_logger().info('Static TF Publisher node has been started.')

        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id = 'base_footprint'
        tf_msg.transform.translation.x = 1.0
        tf_msg.transform.translation.y = 1.0
        q = tf_transformations.quaternion_from_euler(0, 0, math.pi/2) # Rotación de 90 grados alrededor del eje Z
        tf_msg.transform.rotation.x = q[0]
        tf_msg.transform.rotation.y = q[1]
        tf_msg.transform.rotation.z = q[2]
        tf_msg.transform.rotation.w = q[3]

        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.tf_broadcaster.sendTransform(tf_msg)

        

def main(args=None):
    rclpy.init(args=args)
    node = StaticTFPublisher()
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