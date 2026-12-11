#!/usr/bin/env python3
"""ROS2 node utama: pose + kamera -> mission -> controller -> /cmd_vel."""
import math
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

import config as C
import cv2
import vision
from perception import Perception
from mission import Mission


# Semua file hasil (foto, gambar diagnosa, log) disimpan di sini.
# 'output' = folder di dalam folder tempat program dijalankan. Boleh diganti path penuh, mis. '~/hasil_asv'.
OUTPUT_DIR = os.path.abspath(os.path.expanduser('output'))


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class ASVMission(Node):
    def __init__(self):
        super().__init__("asv_mission")
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        os.chdir(OUTPUT_DIR)          # harus SEBELUM Mission(): nav_log.txt & misi_log.txt ikut pindah
        self.get_logger().info(f"Semua file hasil disimpan di: {OUTPUT_DIR}")
        self.bridge = CvBridge()
        self.perception = Perception()
        self.mission = Mission(self.perception)
        self.pose = (C.START_POSE[0], C.START_POSE[1], C.START_POSE[2])
        self.image = None

        self.pub = self.create_publisher(Twist, C.TOPIC_CMD_VEL, 1)
        self.create_subscription(Image, C.TOPIC_CAMERA, self.on_image, 1)
        self._setup_pose_subscriber()
        info_topic = C.TOPIC_CAMERA.rsplit('/', 1)[0] + '/camera_info'
        self.create_subscription(CameraInfo, info_topic, self.on_info, 1)
        self.frames = 0

        self.timer = self.create_timer(1.0 / 30.0, self.tick)
        self.get_logger().info("ASV mission node siap.")

    def _setup_pose_subscriber(self):
        self.create_subscription(Odometry, C.TOPIC_POSE, self.on_pose_odom, 10)
        self.get_logger().info(f"Pose: Odometry @ {C.TOPIC_POSE}")

    def on_pose_odom(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        ox, oy = p.x, p.y
        oyaw = quat_to_yaw(o.x, o.y, o.z, o.w)

        sx, sy, syaw = C.START_POSE
        cs, sn = math.cos(syaw), math.sin(syaw)

        wx = sx + cs * ox - sn * oy
        wy = sy + sn * ox + cs * oy
        wyaw = (syaw + oyaw + math.pi) % (2.0 * math.pi) - math.pi

        self.pose = (wx, wy, wyaw)

    def on_info(self, msg):
        """Pakai intrinsik kamera asli bila topiknya ada."""
        if msg.k[0] > 0:
            C.CAMERA_FX, C.CAMERA_CX = float(msg.k[0]), float(msg.k[2])
            C.CAMERA_FY, C.CAMERA_CY = float(msg.k[4]), float(msg.k[5])
            C.CAMERA_WIDTH, C.CAMERA_HEIGHT = int(msg.width), int(msg.height)
            C.CAMERA_TILT_DEG = math.degrees(math.atan((C.CAMERA_CY - C.HORIZON_ROW) / C.CAMERA_FY))

    def on_image(self, msg):
        try:
            self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"camera: {e}")

    def _stop(self):
        self.pub.publish(Twist())

    # ---------- main loop ----------
    def tick(self):
        if self.image is None:
            self.get_logger().info("menunggu kamera...")
            return

        det = vision.detect(self.image)
        self.perception.update(det, self.pose)

        target, action = self.mission.update(self.pose)

        self.get_logger().info(
            f"pose=({self.pose[0]:.2f},{self.pose[1]:.2f},{self.pose[2]:.2f}) "
            f"state={self.mission.state:15s} action={action:12s} "
            f"target={target if not isinstance(target, float) else round(target,2)} "
            f"gates={self.mission.gates_passed}/{C.NUM_GATES}"
        )

        if action == 'done':
            self._stop(); rclpy.shutdown(); return

        if action in ('photo_blue', 'photo_green'):
            self._stop()
            name = 'foto_biru.png' if action == 'photo_blue' else 'foto_hijau.png'
            cv2.imwrite(name, self.image)
            self.get_logger().info(f"FOTO {action} disimpan: {name}")
            return

        if action == 'cmd':       # perintah langsung (v, w) dari gate_nav / cube_mission
            tw = Twist()
            tw.linear.x, tw.angular.z = float(target[0]), float(target[1])
            self.pub.publish(tw)


def main():
    rclpy.init()
    node = ASVMission()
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