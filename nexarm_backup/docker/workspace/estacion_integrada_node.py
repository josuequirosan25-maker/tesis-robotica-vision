from collections import Counter, deque
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import PointStamped
from ros_robot_controller_msgs.msg import ArmFullState
from ultralytics import YOLO

IGNORE_CLS = {0, 56, 57, 59, 60, 62, 63, 66, 72}

class EstacionIntegradaNode(Node):
    def __init__(self):
        super().__init__("estacion_integrada_node")
        self.bridge = CvBridge()
        self.model = YOLO("/workspace/yolov8n.pt")
        self.intrinsics = None
        self.depth_img = None
        self.frame_count = 0
        self.label_hist = deque(maxlen=5)
        self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/camera/color/image_raw", self.rgb_cb, qos_profile_sensor_data)
        self.create_subscription(ArmFullState, "/ros_robot_controller/arm/full_state", self.state_cb, 10)
        self.pub_target_3d = self.create_publisher(PointStamped, "/station/target_3d", 10)
        self.pub_target_cls = self.create_publisher(String, "/station/target_class", 10)
        self.pub_joints = self.create_publisher(JointState, "/nexarm/joint_states", 10)
        self.get_logger().info("Nodo híbrido activo: D415 + YOLOv8n + Segmentación HSV.")

    def info_cb(self, msg):
        if self.intrinsics is None:
            self.intrinsics = {"fx": msg.k[0], "fy": msg.k[4], "cx": msg.k[2], "cy": msg.k[5]}
            self.get_logger().info("[OK] CameraInfo D415 recibido.")

    def depth_cb(self, msg):
        first = self.depth_img is None
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
        if first:
            self.get_logger().info("[OK] Aligned Depth D415 recibido.")

    def state_cb(self, msg):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "gripper"]
        js.position = [math.radians(float(a)) for a in msg.joint_angles[:6]]
        self.pub_joints.publish(js)

    def detect_hsv_fallback(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 95, 60), (179, 255, 255))
        mask[:, :65] = 0
        mask[:, 600:] = 0
        mask[:35, :] = 0
        mask[445:, :] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_cnts = [c for c in cnts if 800 <= cv2.contourArea(c) <= 60000]
        if not valid_cnts:
            return None
        c = max(valid_cnts, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(c)
        roi_h = hsv[y:y+h, x:x+w][:, :, 0]
        h_med = float(np.median(roi_h))
        color = "rojo" if (h_med < 12 or h_med > 165) else ("amarillo" if h_med < 35 else ("verde" if h_med < 85 else "azul"))
        return (x, y, x + w, y + h, color, 0.90)

    def rgb_cb(self, msg):
        self.frame_count += 1
        if self.frame_count % 5 != 0 or self.intrinsics is None or self.depth_img is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        res = self.model(bgr, conf=0.45, verbose=False)[0]
        objs = [b for b in res.boxes if int(b.cls[0]) not in IGNORE_CLS]
        if objs:
            x1, y1, x2, y2 = map(int, objs[0].xyxy[0].tolist())
            label = self.model.names[int(objs[0].cls[0])]
            conf = float(objs[0].conf[0])
        else:
            fb = self.detect_hsv_fallback(bgr)
            if fb is None:
                return
            x1, y1, x2, y2, label, conf = fb
        u, v = (x1 + x2) // 2, (y1 + y2) // 2
        bw, bh = max(4, int((x2 - x1) * 0.2)), max(4, int((y2 - y1) * 0.2))
        patch = self.depth_img[max(0, v - bh):min(480, v + bh + 1), max(0, u - bw):min(640, u + bw + 1)]
        valid = patch[(patch >= 180) & (patch <= 1200)]
        if valid.size == 0:
            self.get_logger().warn(f"Detectado {label} ({conf:.2f}) en ({u},{v}), pero depth=0.")
            return
        z_m = float(np.percentile(valid, 25)) / 1000.0
        pt = PointStamped()
        pt.header = msg.header
        pt.point.x = (u - self.intrinsics["cx"]) * z_m / self.intrinsics["fx"]
        pt.point.y = (v - self.intrinsics["cy"]) * z_m / self.intrinsics["fy"]
        pt.point.z = z_m
        self.pub_target_3d.publish(pt)
        self.label_hist.append(label)
        stable_label = Counter(self.label_hist).most_common(1)[0][0]
        self.pub_target_cls.publish(String(data=stable_label))
        self.get_logger().info(f"D415 -> {label} ({conf:.2f}) cam_XYZ=[{pt.point.x:.3f}, {pt.point.y:.3f}, {pt.point.z:.3f}] m")

def main():
    rclpy.init()
    node = EstacionIntegradaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
