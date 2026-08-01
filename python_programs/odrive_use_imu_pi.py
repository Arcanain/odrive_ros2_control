#!/usr/bin/env python3
"""cmd_vel で ODrive を駆動し、ヨーを IMU から取ったオドメトリを配信する。

このノード固有の点:
    * 進行方向はホイールエンコーダ、ヨーは /imu/data_raw から取る
      （車輪のスリップで方位がずれるのを避けるため）
    * IMU を 1 度も受信していないうちは何も配信しない（姿勢が定義できない）
    * TF は broadcast しない（出す版は odrive_use_imu_tf.py）
    * 初期ヨーを pi だけオフセットする（機体を逆向きに設置する構成）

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

import sys
import time
import odrive
from odrive.enums import *
import fibre.libfibre
import math
from sensor_msgs.msg import Imu

from python_programs.odrive_node_base import OdriveNodeBase, run_odrive_node

class OdriveMotorControl(OdriveNodeBase, Node):
    def __init__(self):
        super().__init__('odrive_use_imu_pi')

        # setup parameter
        self.tire_tread         = 0.42                                         #[m] distance between wheel centres
        self.target_linear_vel  = 0.0                                          #[m/s]
        self.target_angular_vel = 0.0                                          #[rad/s]
        self.tire_diameter      = 0.215                                        #[m]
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

        self.imu_yaw = 0.0
        self.pre_imu_yaw = 0.0
        self.diff_imu_yaw = 0.0
        self.init_imu_yaw = 0.0
        self.imu_flag = False

        # store current location to be updated.
        self.x = 0.0     #[m]
        self.y = 0.0     #[m]
        self.theta = 0.0 #[rad]
        #self.theta = 0.0 #[rad]

        self.init_yaw = math.pi


        # setup message
        # https://qiita.com/honeytrap15/items/550c757f2964b575883c
        #self.odom_frame = rospy.get_param('~odom_frame', "odom")
        #self.base_frame = rospy.get_param('~base_frame', "base_link")
        self.odom_frame = "odom"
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

        # subscriber cmd_vel
        self.create_subscription(Twist, 'cmd_vel', self.callback_vel, 10)
        self.create_subscription(
            Imu,  # メッセージタイプ
            '/imu/data_raw',  # トピック名
            self.imu_callback,  # コールバック関数
            10  # QoS設定
        )
        #self.create_subscription(Twist, 'cmd_vel_joystick', self.callback_vel, 10)

        # publish odom
        self.odom_publisher = self.create_publisher(Odometry, "odrive_odom", 10)

        # TF Broadcaster for odom -> base_link
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        #---------------------------------------------
        # Connect to Odrive (non-blocking; the worker thread arms it)
        self.init_odrive_link(timer_period=0.05)

        # タイマーは最後に作る。publisher と TF broadcaster が揃う前に
        # 最初の tick が走らないようにするため。
        self.timer = self.create_timer(0.05, self.update)

    def callback_vel(self, msg):
        #self.get_logger().info('Callback received a velocity message.')
        #self.get_logger().info('I heard: "%s"' % msg.linear.x)
        self.target_linear_vel = msg.linear.x #前輪駆動の場合はマイナス
        self.target_angular_vel = msg.angular.z
        self.note_cmd_vel()             # デッドマン用のタイムスタンプ更新

    def on_odrive_rebaseline(self):
        """ODrive を再 arm したときのフック（ワーカースレッドから呼ばれる）。

        ヨーの基準も一緒に取り直す。さもないと切断していた間の回転が
        再接続直後の 1 tick に th としてまとめて乗り、その 1 発で姿勢が飛ぶ。
        """
        self.pre_imu_yaw = self.imu_yaw

    def update(self):
        current_time = self.get_clock().now().to_msg()
        # USB I/O はここだけ。切断中は None が返る。
        pos_sample = self.odrive_tick()
        self.calcodom(current_time, pos_sample)

    def calcodom(self, current_time, pos_sample):
        # IMU を 1 度も受信していないうちはヨーが定義できないので何も出さない
        # （このノードの設計。ODrive の接続状態とは無関係）。
        if not self.imu_flag:
            return

        # https://docs.odriverobotics.com/v/latest/commands.html
        # USB I/O は一切行わない。pos_sample が None なら切断中なので
        # 走行距離を積まず、速度ゼロで配信だけ継続する。
        ######################
        # Calcurate Position #
        ######################
        odrive_yaw = self.imu_yaw

        # ヨー角の差分を計算。imu_yaw は % (2*pi) で折り返すので、素の引き算だと
        # 折り返しの瞬間に ±2pi の段差が出る。atan2 で (-pi, pi] に正規化する。
        raw_diff = odrive_yaw - self.pre_imu_yaw
        self.diff_imu_yaw = math.atan2(math.sin(raw_diff), math.cos(raw_diff))
        self.pre_imu_yaw = odrive_yaw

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
            # 回転はホイール差分ではなく IMU から取る（このノードの主眼）
            th = self.diff_imu_yaw

            xd = math.cos(th)*d
            yd = -math.sin(th)*d

            # Pose: updated from previous pose + position delta
            self.x += math.cos(self.theta)*xd - math.sin(self.theta)*yd
            self.y += math.sin(self.theta)*xd + math.cos(self.theta)*yd
            self.theta = odrive_yaw

            # Twist/velocity: 位置差分の移動平均から求める（_windowed_velocity）。
            # encoder.vel_estimate は Hall + cpr=90 では暴れるので使わない。
            self.push_velocity_sample(d, th)
            v, w = self._windowed_velocity()
        else:
            # 切断中: 走行距離が分からないので x/y は凍結する。
            # ヨーは IMU が生きているので追従させる（USB とは独立の
            # センサなので、凍結させると TF が実姿勢からずれていく）。
            self.theta = odrive_yaw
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

        ####################
        # Broadcast TF odom -> base_link
        ####################
        # このノードでは無効。出す版は odrive_use_imu_tf.py。
        '''
        t = TransformStamped()
        t.header.stamp = current_time
        t.header.frame_id = self.odom_frame  # "odom"に設定
        t.child_frame_id = self.base_frame   # "base_link"に設定

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        # Broadcast the transform
        self.tf_broadcaster.sendTransform(t)
        '''

    def imu_callback(self, msg):
        # クオータニオンを抽出
        orientation = msg.orientation
        quaternion = [
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        ]

        # RPY（ロール、ピッチ、ヨー）を計算
        roll, pitch, yaw = tf_transformations.euler_from_quaternion(quaternion)

        self.imu_yaw = yaw  % (2*math.pi)

        # 初回のみ初期化
        if not self.imu_flag:
            self.init_imu_yaw = self.imu_yaw
            self.pre_imu_yaw = self.imu_yaw
        self.imu_yaw = self.imu_yaw - self.init_imu_yaw + self.init_yaw

        # 初回は pre_imu_yaw もオフセット後の値に揃える。揃えないと
        # 1 発目の差分が init_imu_yaw ぶんの偽の回転になる。
        if not self.imu_flag:
            self.pre_imu_yaw = self.imu_yaw

        self.imu_flag = True

        # デバッグ用にログを出力。IMU のレート（100Hz 前後）でそのまま出すと
        # /rosout が溢れて executor を食うので絞る。
        self.get_logger().info(
            'IMU Yaw: %.3f, Yaw Diff: %.4f' % (self.imu_yaw, self.diff_imu_yaw),
            throttle_duration_sec=5.0)

    def fini(self):
        self.fini_odrive()

def main(args=None):
    run_odrive_node(OdriveMotorControl, args)

if __name__ == '__main__':
    main()
