import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class GripperCamNode(Node):
    def __init__(self):
        super().__init__("gripper_cam_node")
        self.declare_parameter("device", "/dev/video2")
        dev = str(self.get_parameter("device").value)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, "/gripper_camera/image_raw", qos_profile_sensor_data)
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 15)
        if not self.cap.isOpened():
            self.get_logger().error(f"No se pudo abrir {dev}")
            return
        self.timer = self.create_timer(1.0 / 15.0, self.timer_cb)
        self.get_logger().info(f"Cámara del efector activa en {dev} -> /gripper_camera/image_raw")

    def timer_cb(self):
        ok, frame = self.cap.read()
        if ok:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_link"
            self.pub.publish(msg)

def main():
    rclpy.init()
    node = GripperCamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(node, "cap"):
            node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
