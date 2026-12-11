#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import tf2_ros
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Path
import math
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V

class GroundTruthTF(Node):
    def __init__(self):
        super().__init__('ground_truth_tf')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.path_pub = self.create_publisher(Path, '/ground_truth_path', 10)
        
        self.gz_node = GzNode()
        self.gz_node.subscribe(Pose_V, "/world/field/pose/info", self.gz_callback)
        
        self.latest_pose = None
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'
        
        self.create_timer(0.05, self.publish_tf)

    def gz_callback(self, msg):
        for p in msg.pose:
            if p.name == "uas_ros": 
                q = p.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.latest_pose = (p.position.x, p.position.y, yaw)

    def publish_tf(self):
        if self.latest_pose is None:
            return
        x, y, yaw = self.latest_pose
        now = self.get_clock().now().to_msg()
        
        # 1. Publish TF (Posisi Robot)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(t)
        
        # 2. Publish Path (Jejak Lintasan)
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = now
        pose_stamped.header.frame_id = 'map'
        pose_stamped.pose.position.x = x
        pose_stamped.pose.position.y = y
        pose_stamped.pose.orientation = t.transform.rotation
        
        self.path_msg.header.stamp = now
        self.path_msg.poses.append(pose_stamped)
        
        # Batasi panjang jejak agar tidak memberatkan memori (misal 2000 titik terakhir)
        if len(self.path_msg.poses) > 2000:
            self.path_msg.poses.pop(0)
            
        self.path_pub.publish(self.path_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthTF()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()