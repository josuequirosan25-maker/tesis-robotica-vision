import math
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from ros_robot_controller_msgs.msg import ArmCoords
from ros_robot_controller_msgs.srv import GetArmIK


class ArmControlNode(Node):
    def __init__(self):
        super().__init__("arm_control_node")
        self.declare_parameter("execute_motion", False)
        self.declare_parameter("pick_and_place", False)
        self.declare_parameter("claw_open_deg", 0.0)
        self.declare_parameter("claw_close_deg", 55.0)
        self.declare_parameter("z_offset_mm", 70.0)
        self.declare_parameter("grasp_z_mm", 25.0)
        self.declare_parameter("offset_x_mm", 0.0)
        self.declare_parameter("offset_y_mm", 0.0)
        self.declare_parameter("offset_z_mm", 0.0)
        self.declare_parameter("pitch_deg", -60.0)
        self.declare_parameter("cooldown_sec", 6.0)

        self.busy = False
        self.last_cmd_time = 0.0
        self.last_target = None
        self.latest_label = "objeto"

        self.ik_client = self.create_client(GetArmIK, "/ros_robot_controller/arm/get_ik")
        self.pub_coords = self.create_publisher(ArmCoords, "/ros_robot_controller/arm/set_coords", 10)
        self.create_subscription(String, "/station/target_class", self.cls_cb, 10)
        self.create_subscription(PointStamped, "/station/target_base", self.target_cb, 10)
        self.get_logger().info("ArmControlNode listo con offsets de calibración y grasp_z_mm.")

    def cls_cb(self, msg):
        self.latest_label = msg.data

    def send_pose(self, x, y, z, pitch, claw, time_ms):
        cmd = ArmCoords()
        cmd.x = float(x)
        cmd.y = float(y)
        cmd.z = float(z)
        cmd.pitch = float(pitch)
        cmd.roll = 0.0
        cmd.claw = float(claw)
        cmd.time_ms = int(time_ms)
        self.pub_coords.publish(cmd)

    def target_cb(self, msg):
        cooldown = float(self.get_parameter("cooldown_sec").value)
        if self.busy or (time.monotonic() - self.last_cmd_time) < cooldown:
            return
        if not self.ik_client.service_is_ready():
            return

        ox = float(self.get_parameter("offset_x_mm").value)
        oy = float(self.get_parameter("offset_y_mm").value)
        oz = float(self.get_parameter("offset_z_mm").value)

        x_mm = msg.point.x * 1000.0 + ox
        y_mm = msg.point.y * 1000.0 + oy
        z_obj_mm = max(10.0, msg.point.z * 1000.0 + oz)
        z_pre_mm = max(75.0, z_obj_mm + float(self.get_parameter("z_offset_mm").value))
        pitch = float(self.get_parameter("pitch_deg").value)

        if not (110.0 <= math.hypot(x_mm, y_mm) <= 450.0):
            return
        if self.last_target is not None and math.dist((x_mm, y_mm, z_pre_mm), self.last_target) < 15.0:
            return

        req = GetArmIK.Request()
        req.x = float(x_mm)
        req.y = float(y_mm)
        req.z = float(z_pre_mm)
        req.pitch = pitch
        req.roll = 0.0
        req.claw = float(self.get_parameter("claw_open_deg").value)

        self.busy = True
        future = self.ik_client.call_async(req)
        future.add_done_callback(
            lambda f: self.ik_done_cb(f, x_mm, y_mm, z_obj_mm, z_pre_mm, pitch, self.latest_label)
        )

    def ik_done_cb(self, future, x_mm, y_mm, z_obj_mm, z_pre_mm, pitch, label):
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().warn(f"Error consultando get_ik: {exc}")
            self.busy = False
            return

        servos = list(res.servos)
        if not res.success or len(servos) < 5 or not all(400 <= s <= 3700 for s in servos):
            self.get_logger().warn(f"IK rechazada para ({x_mm:.1f}, {y_mm:.1f}, {z_pre_mm:.1f}) mm -> servos={servos}")
            self.busy = False
            return

        if not bool(self.get_parameter("execute_motion").value):
            self.last_cmd_time = time.monotonic()
            self.get_logger().info(f"[DRY-RUN IK OK] ({label}) X={x_mm:.1f}, Y={y_mm:.1f}, Z={z_pre_mm:.1f} mm")
            self.busy = False
            return

        threading.Thread(
            target=self.execute_sequence,
            args=(x_mm, y_mm, z_obj_mm, z_pre_mm, pitch, label),
            daemon=True,
        ).start()

    def execute_sequence(self, x_mm, y_mm, z_obj_mm, z_pre_mm, pitch, label):
        try:
            c_open = float(self.get_parameter("claw_open_deg").value)
            c_close = float(self.get_parameter("claw_close_deg").value)
            z_grasp = float(self.get_parameter("grasp_z_mm").value)

            self.get_logger().info(f"[1/5 PRE-AGARRE] ({label}) -> ({x_mm:.1f}, {y_mm:.1f}, {z_pre_mm:.1f}) mm")
            self.send_pose(x_mm, y_mm, z_pre_mm, pitch, c_open, 1800)
            time.sleep(2.1)

            if bool(self.get_parameter("pick_and_place").value):
                bin_y = 190.0 if label in ("rojo", "amarillo") else -190.0
                self.get_logger().info(f"[2/5 DESCENSO] Z={z_grasp:.1f} mm")
                self.send_pose(x_mm, y_mm, z_grasp, pitch, c_open, 1500)
                time.sleep(1.8)

                self.get_logger().info(f"[3/5 AGARRE] claw={c_close:.1f}°")
                self.send_pose(x_mm, y_mm, z_grasp, pitch, c_close, 900)
                time.sleep(1.2)

                self.get_logger().info(f"[4/5 TRASLADO A DEPÓSITO] Y={bin_y:.1f} mm")
                self.send_pose(x_mm, y_mm, 180.0, pitch, c_close, 1200)
                time.sleep(1.4)
                self.send_pose(220.0, bin_y, 140.0, pitch, c_close, 1800)
                time.sleep(2.0)

                self.get_logger().info("[5/5 LIBERACIÓN Y REPOSO]")
                self.send_pose(220.0, bin_y, 140.0, pitch, c_open, 900)
                time.sleep(1.1)
                self.send_pose(150.0, 0.0, 220.0, -35.0, c_open, 1600)
                time.sleep(1.8)
                self.last_target = None
            else:
                self.last_target = (x_mm, y_mm, z_pre_mm)
            self.last_cmd_time = time.monotonic()
        finally:
            self.busy = False


def main():
    rclpy.init()
    node = ArmControlNode()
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
