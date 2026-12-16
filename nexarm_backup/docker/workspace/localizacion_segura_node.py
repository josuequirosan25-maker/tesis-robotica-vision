import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class LocalizacionSeguraNode(Node):
    def __init__(self):
        super().__init__("localizacion_segura_node")
        self.declare_parameter("modo", "frontal")
        self.declare_parameter("cam_x", 0.70)
        self.declare_parameter("cam_y", 0.00)
        self.declare_parameter("cam_z", 0.06)

        modo = str(self.get_parameter("modo").value)
        tx = float(self.get_parameter("cam_x").value)
        ty = float(self.get_parameter("cam_y").value)
        tz = float(self.get_parameter("cam_z").value)
        self.t = np.array([tx, ty, tz])

        if modo == "frontal":
            self.R = np.array([[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
            quat = (-0.5, -0.5, 0.5, 0.5)
        else:
            self.R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
            quat = (0.7071068, -0.7071068, 0.0, 0.0)
        self.tf_pub = StaticTransformBroadcaster(self)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "base_link"
        tf_msg.child_frame_id = "camera_color_optical_frame"
        tf_msg.transform.translation.x, tf_msg.transform.translation.y, tf_msg.transform.translation.z = tx, ty, tz
        tf_msg.transform.rotation.x, tf_msg.transform.rotation.y, tf_msg.transform.rotation.z, tf_msg.transform.rotation.w = quat
        self.tf_pub.sendTransform(tf_msg)

        self.sub = self.create_subscription(PointStamped, "/station/target_3d", self.target_cb, 10)
        self.pub_safe = self.create_publisher(PointStamped, "/station/target_base", 10)
        self.get_logger().info(f"TF2 [{modo}] activo | cam=({tx:.2f}, {ty:.2f}, {tz:.2f}) m")

    def target_cb(self, msg):
        p_base = self.R @ np.array([msg.point.x, msg.point.y, msg.point.z]) + self.t
        r_xy = math.hypot(p_base[0], p_base[1])
        if not (0.10 <= r_xy <= 0.48 and -0.02 <= p_base[2] <= 0.45):
            self.get_logger().warn(f"Fuera de zona (RF-04): XYZ_base=[{p_base[0]:.3f}, {p_base[1]:.3f}, {p_base[2]:.3f}]")
            return
        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "base_link"
        out.point.x, out.point.y, out.point.z = map(float, p_base)
        self.pub_safe.publish(out)
        self.get_logger().info(f"Objetivo válido base_link: XYZ=[{p_base[0]:.3f}, {p_base[1]:.3f}, {p_base[2]:.3f}] m")

def main():
    rclpy.init()
    node = LocalizacionSeguraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == "__main__":
    main()
