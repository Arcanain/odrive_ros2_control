#!/usr/bin/env python3
"""cmd_vel で ODrive を駆動し、ホイールオドメトリと軌跡を配信する。

このノード固有の点:
    * odom/TF のフレームが map 基準（map->odom と map->base_link を両方出す）
    * /odom_path に走行軌跡を配信する
    * 車体寸法が他ノードと異なる（tread 0.425 / 径 0.2）

USB 断線からの復帰、ウォッチドッグ、デッドマン、twist 生成は
odrive_node_base.OdriveNodeBase が担当する。
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, PoseStamped
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path

import tf_transformations
import tf2_ros
from builtin_interfaces.msg import Time

import collections
import sys
import time
import odrive
from odrive.enums import *
import fibre.libfibre
import math

from python_programs.odrive_node_base import OdriveNodeBase, run_odrive_node

class OdriveMotorControl(OdriveNodeBase, Node):
    def __init__(self):
        super().__init__('odrive_twist_driver')

        # setup parameter
        self.tire_tread         = 0.425                                        #[m] distance between wheel centres
        self.target_linear_vel  = 0.0                                          #[m/s]
        self.target_angular_vel = 0.0                                          #[rad/s]
        self.tire_diameter      = 0.2                                          #[m]
        self.right_wheel_radius = self.tire_diameter                           #[m]
        self.left_wheel_radius  = self.tire_diameter                           #[m]
        self.encoder_cpr        = 90.0                                         #[count]
        self.tire_circumference = math.pi * self.tire_diameter                 #[m]
        self.m_t_to_value       = 1.0 / (self.tire_circumference)              #[turns/s]
        self.m_s_to_value       = self.encoder_cpr / (self.tire_circumference) #[count/s]
        self.vel_l = 0.0     #[count/s]
        self.vel_r = 0.0     #[count/s]
        self.new_pos_l = 0.0 #[count]
        self.new_pos_r = 0.0 #[count]
        self.old_pos_l = 0.0 #[count]
        self.old_pos_r = 0.0 #[count]

        # store current location to be updated.
        self.x = 0.0     #[m]
        self.y = 0.0     #[m]
        self.theta = 0.0 #[rad]


        # 走行軌跡（RViz 表示専用。購読しているノードは存在しない）。
        # 毎 tick 追加してリスト全体を 20Hz で再配信すると executor が飽和し、
        # tick ジッタ経由でウォッチドッグを誤トリップさせる。
        # 実測: 無対策だと 7 分で 1 メッセージ 0.43MB / 5.08MB/s / CPU 98%、
        #       /odom が 20Hz -> 13.4Hz まで低下した。
        # 対策: 距離ベースで間引き、長さに上限を設け、配信は 2Hz に落とす。
        self.path_point_spacing = 0.05          #[m] この距離動くまで点を追加しない
        self.poses_list = collections.deque(maxlen=1000)   # 最大 50 m 相当の軌跡
        self._last_path_pose = None
        self._path_pub_tick = 0

        # setup message
        # https://qiita.com/honeytrap15/items/550c757f2964b575883c
        #self.odom_frame = rospy.get_param('~odom_frame', "odom")
        #self.base_frame = rospy.get_param('~base_frame', "base_link")

        self.odom_frame = "map"
        self.base_frame = "base_link"

        self.odom_msg = Odometry()
        self.odom_msg.header.frame_id = self.odom_frame
        self.odom_msg.child_frame_id  = self.base_frame
        self.odom_msg.pose.pose.position.x = 0.0
        self.odom_msg.pose.pose.position.y = 0.0
        self.odom_msg.pose.pose.position.z = 0.0    # always on the ground, we hope
        self.odom_msg.pose.pose.orientation.x = 0.0 # always vertical
        self.odom_msg.pose.pose.orientation.y = 0.0 # always vertical
        self.odom_msg.pose.pose.orientation.z = 0.0
        self.odom_msg.pose.pose.orientation.w = 1.0
        self.odom_msg.twist.twist.linear.x = 0.0
        self.odom_msg.twist.twist.linear.y = 0.0  # no sideways
        self.odom_msg.twist.twist.linear.z = 0.0  # or upwards... only forward
        self.odom_msg.twist.twist.angular.x = 0.0 # or roll
        self.odom_msg.twist.twist.angular.y = 0.0 # or pitch... only yaw
        self.odom_msg.twist.twist.angular.z = 0.0

        # setup transform
        self.map_broadcaster  = tf2_ros.TransformBroadcaster(self)
        self.odom_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.map_to_odom_msg = TransformStamped()
        self.map_to_odom_msg.header.frame_id = "map"
        self.map_to_odom_msg.child_frame_id  = "odom"
        self.map_to_odom_msg.transform.translation.x = 0.0
        self.map_to_odom_msg.transform.translation.y = 0.0
        self.map_to_odom_msg.transform.translation.z = 0.0
        self.map_to_odom_msg.transform.rotation.x = 0.0
        self.map_to_odom_msg.transform.rotation.y = 0.0
        self.map_to_odom_msg.transform.rotation.z = 0.0
        self.map_to_odom_msg.transform.rotation.w = 1.0

        self.odom_to_baselink_msg = TransformStamped()
        self.odom_to_baselink_msg.header.frame_id = "map"
        self.odom_to_baselink_msg.child_frame_id  = "base_link"
        self.odom_to_baselink_msg.transform.translation.x = 0.0
        self.odom_to_baselink_msg.transform.translation.y = 0.0
        self.odom_to_baselink_msg.transform.translation.z = 0.0
        self.odom_to_baselink_msg.transform.rotation.x = 0.0
        self.odom_to_baselink_msg.transform.rotation.y = 0.0
        self.odom_to_baselink_msg.transform.rotation.z = 0.0
        self.odom_to_baselink_msg.transform.rotation.w = 1.0

        # publish odom
        self.odom_publisher = self.create_publisher(Odometry, "odom", 100)

        # publish odom_path (2Hz, RViz 表示専用なので QoS 深さは 1 で十分)
        self.odom_path_publisher = self.create_publisher(Path, "odom_path", 1)
        self.path = Path()                      # 毎 tick 作り直さない
        self.path.header.frame_id = "map"

        # subscriber cmd_vel
        #self.create_subscription(Twist, 'cmd_vel', self.callback_vel, 50)
        self.create_subscription(Twist, 'cmd_vel_joystick', self.callback_vel, 10)

        #---------------------------------------------
        # Connect to Odrive (non-blocking; the worker thread arms it)
        self.init_odrive_link(timer_period=0.05)

        # タイマーは最後に作る。publisher と TF broadcaster が揃う前に
        # 最初の tick が走らないようにするため。
        self.timer = self.create_timer(0.05, self.update)

    def callback_vel(self, msg):
        #self.get_logger().info('Callback received a velocity message.')
        #self.get_logger().info('I heard: "%s"' % msg.linear.x)
        self.target_linear_vel = msg.linear.x
        self.target_angular_vel = msg.angular.z
        self.note_cmd_vel()             # デッドマン用のタイムスタンプ更新

    def update(self):
        current_time = self.get_clock().now().to_msg()
        # USB I/O はここだけ。切断中は None が返る。
        pos_sample = self.odrive_tick()
        self.calcodom(current_time, pos_sample)

    def calcodom(self, current_time, pos_sample):
        # https://docs.odriverobotics.com/v/latest/commands.html
        # USB I/O は一切行わない。pos_sample が None なら切断中なので姿勢を凍結し、
        # 速度ゼロで配信だけ継続する（TF ツリーを切らさないため）。
        ######################
        # Calcurate Position #
        ######################
        if pos_sample is not None:
            # convert [turn] into [count]
            self.new_pos_r = self.encoder_cpr * pos_sample[0] #[count]
            self.new_pos_l = self.encoder_cpr * pos_sample[1] #[count]

            delta_pos_r = self.new_pos_r - self.old_pos_r #[count]
            delta_pos_l = self.new_pos_l - self.old_pos_l #[count]

            self.old_pos_r = self.new_pos_r #[count]
            self.old_pos_l = self.new_pos_l #[count]

            # Check for overflow. Assume we can't move more than half a circumference in a single timestep.
            half_cpr = self.encoder_cpr / 2.0
            if delta_pos_r >  half_cpr:
                delta_pos_r = delta_pos_r - self.encoder_cpr
            elif delta_pos_r < -half_cpr:
                delta_pos_r = delta_pos_r + self.encoder_cpr
            if delta_pos_l >  half_cpr:
                delta_pos_l = delta_pos_l - self.encoder_cpr
            elif delta_pos_l < -half_cpr:
                delta_pos_l = delta_pos_l + self.encoder_cpr

            # convert [turns] into [m]
            delta_pos_r_m = delta_pos_r / self.m_s_to_value
            delta_pos_l_m = delta_pos_l / self.m_s_to_value * (-1)

            # Distance travelled
            d = (delta_pos_r_m + delta_pos_l_m) / 2.0  # delta_ps
            th = (delta_pos_r_m - delta_pos_l_m) / self.tire_tread # works for small angles

            xd = math.cos(th)*d
            yd = -math.sin(th)*d

            # Pose: updated from previous pose + position delta
            self.x += math.cos(self.theta)*xd - math.sin(self.theta)*yd
            self.y += math.sin(self.theta)*xd + math.cos(self.theta)*yd
            self.theta = (self.theta + th) % (2*math.pi)

            # Twist/velocity: 位置差分の移動平均から求める（_windowed_velocity）
            self.push_velocity_sample(d, th)
            v, w = self._windowed_velocity()
        else:
            # 切断中: 姿勢は凍結、速度はゼロ。poses_list にも append しない。
            self.reset_velocity_window()
            v = 0.0
            w = 0.0

        ####################
        # Publish Odometry #
        ####################
        self.odom_msg.header.stamp = current_time
        self.odom_msg.pose.pose.position.x = self.x
        self.odom_msg.pose.pose.position.y = self.y
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, self.theta)
        self.odom_msg.pose.pose.orientation.z = q[2] # math.sin(self.theta)/2
        self.odom_msg.pose.pose.orientation.w = q[3] # math.cos(self.theta)/2
        self.odom_msg.twist.twist.linear.x  = v
        self.odom_msg.twist.twist.angular.z = w
        self.odom_publisher.publish(self.odom_msg)

        ######################################
        # transform odom_frame to base_frame #
        ######################################

        # Read message content and assign it to
        # corresponding tf variables
        self.map_to_odom_msg.header.stamp = current_time

        # Turtle only exists in 2D, thus we get x and y translation
        # coordinates from the message and set the z coordinate to 0
        self.map_to_odom_msg.transform.translation.x = 0.0
        self.map_to_odom_msg.transform.translation.y = 0.0
        self.map_to_odom_msg.transform.translation.z = 0.0

        # For the same reason, turtle can only rotate around one axis
        # and this why we set rotation in x and y to 0 and obtain
        # rotation in z axis from the message
        odom_quat = tf_transformations.quaternion_from_euler(0.0, 0.0, 0.0)
        self.map_to_odom_msg.transform.rotation.x = odom_quat[0]
        self.map_to_odom_msg.transform.rotation.y = odom_quat[1]
        self.map_to_odom_msg.transform.rotation.z = odom_quat[2]
        self.map_to_odom_msg.transform.rotation.w = odom_quat[3]

        self.map_broadcaster.sendTransform(self.map_to_odom_msg)


        # stamp を入れないと tf2 側では常に time 0 の transform になり、
        # 「切断中も TF を出し続ける」という目的が成立しない。
        self.odom_to_baselink_msg.header.stamp = current_time
        self.odom_to_baselink_msg.transform.translation.x = self.x
        self.odom_to_baselink_msg.transform.translation.y = self.y
        self.odom_to_baselink_msg.transform.rotation.z = q[2]
        self.odom_to_baselink_msg.transform.rotation.w = q[3]
        self.odom_broadcaster.sendTransform(self.odom_to_baselink_msg)

        #########################
        # Publish Odometry Path #
        #########################
        # 切断中は姿勢が凍結しているので append しない。接続中も、
        # path_point_spacing 以上動いたときだけ点を足す（停車中に毎 tick
        # 同じ点が積み上がるのを防ぐ）。
        if pos_sample is not None:
            if (self._last_path_pose is None
                    or math.hypot(self.x - self._last_path_pose[0],
                                  self.y - self._last_path_pose[1])
                    >= self.path_point_spacing):
                self._last_path_pose = (self.x, self.y)

                temp_pose = PoseStamped()
                temp_pose.header.stamp = current_time
                temp_pose.header.frame_id = "map"
                temp_pose.pose.position.x = self.x
                temp_pose.pose.position.y = self.y
                temp_pose.pose.orientation.z = q[2]
                temp_pose.pose.orientation.w = q[3]

                self.poses_list.append(temp_pose)   # deque(maxlen) が古い点を捨てる

        # 20Hz ではなく 2Hz で配信する。RViz の軌跡表示に 20Hz は不要で、
        # 全点のシリアライズが executor を食い潰す方が害が大きい。
        self._path_pub_tick = (self._path_pub_tick + 1) % 10
        if self._path_pub_tick == 0:
            self.path.header.stamp = current_time
            self.path.poses = list(self.poses_list)
            self.odom_path_publisher.publish(self.path)

    def fini(self):
        self.fini_odrive()

def main(args=None):
    run_odrive_node(OdriveMotorControl, args)

if __name__ == '__main__':
    main()
