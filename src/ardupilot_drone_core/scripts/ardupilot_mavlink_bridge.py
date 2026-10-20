#!/usr/bin/env python3
"""
ArduPilot MAVLink / SITL / Pixhawk 雙向通訊橋接節點 (ardupilot_mavlink_bridge)

功能說明：
1. 支援直接連接外部 ArduPilot SITL (預設 udp:127.0.0.1:14550) 或實體 Pixhawk 飛控板 (/dev/ttyACM0)。
2. 座標系自動轉換：將 ROS 2 標準 ENU (東-北-天) 座標與 ArduPilot 標準 NED (北-東-地) 座標雙向無縫轉換。
3. 接收上層 `/teleop_cmd` 與 `/cmd_attitude` 指令，自動映射為標準 MAVLink 協定：
   - GUIDED 模式切換 (SET_MODE)
   - 自動解鎖與起飛 (MAV_CMD_COMPONENT_ARM_DISARM / MAV_CMD_NAV_TAKEOFF)
   - 速度與位置導航 (SET_POSITION_TARGET_LOCAL_NED)
   - 姿態與推力控制 (SET_ATTITUDE_TARGET)
   - 一鍵返航模式 (RTL - Return-To-Launch)
4. 接收 ArduPilot EKF3 狀態估測 (LOCAL_POSITION_NED + ATTITUDE)，發布為 ROS 2 `/odom`。
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

try:
    from pymavlink import mavutil
    HAS_PYMAVLINK = True
except ImportError:
    HAS_PYMAVLINK = False


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    """將歐拉角 (Roll, Pitch, Yaw) 轉為四元數 (w, x, y, z)"""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return w, x, y, z


class ArduPilotMavlinkBridge(Node):
    def __init__(self):
        super().__init__('ardupilot_mavlink_bridge')

        self.declare_parameter('fcu_url', 'udp:127.0.0.1:14550')
        self.declare_parameter('takeoff_altitude', 2.0)
        self.declare_parameter('auto_arm_and_takeoff', False)

        self.fcu_url = self.get_parameter('fcu_url').value
        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_takeoff').value)

        # ROS 2 訂閱與發布
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)
        self.att_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.attitude_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/ardupilot/sitl_odom', 10)

        self.mav_conn = None
        self.connected = False
        self.is_armed = False

        # EKF3 狀態緩存 (ENU)
        self.enu_x = 0.0
        self.enu_y = 0.0
        self.enu_z = 0.0
        self.enu_vx = 0.0
        self.enu_vy = 0.0
        self.enu_vz = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.roll_rate = 0.0
        self.pitch_rate = 0.0
        self.yaw_rate = 0.0

        if not HAS_PYMAVLINK:
            self.get_logger().warn(
                "⚠️ 尚未安裝 pymavlink (執行 `apt install python3-pymavlink`)，MAVLink 外部橋接處於待命模式。"
            )
            return

        self.connect_mavlink()
        self.timer = self.create_timer(0.02, self.poll_mavlink_telemetry)  # 50Hz

    def connect_mavlink(self):
        try:
            self.get_logger().info(f"🔗 正在連接外部 ArduPilot SITL / Pixhawk ({self.fcu_url})...")
            self.mav_conn = mavutil.mavlink_connection(self.fcu_url, autoreconnect=True)
            self.get_logger().info("⏳ 等待 ArduPilot MAVLink Heartbeat 中 (非阻塞模式)...")
        except Exception as e:
            self.get_logger().error(f"MAVLink 連線初始化失敗: {e}")

    def set_arducopter_mode(self, mode_name: str):
        """切換 ArduCopter 飛行模式 (如 GUIDED, RTL, LAND, LOITER)"""
        if not self.connected or self.mav_conn is None:
            return
        mode_mapping = self.mav_conn.mode_mapping()
        if mode_mapping and mode_name in mode_mapping:
            mode_id = mode_mapping[mode_name]
            self.mav_conn.mav.set_mode_send(
                self.mav_conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )
            self.get_logger().info(f"✈️ 已發送 ArduPilot 模式切換指令: {mode_name}")

    def arm_and_takeoff(self, altitude: float):
        """發送 GUIDED 模式解鎖與自動起飛指令"""
        if not self.connected or self.mav_conn is None:
            return
        self.set_arducopter_mode('GUIDED')
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
        time.sleep(0.2)
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, altitude
        )
        self.is_armed = True
        self.get_logger().info(f"🚀 已發送 ArduPilot GUIDED 解鎖與起飛至 {altitude:.1f}m 指令！")

    def teleop_callback(self, msg: Twist):
        """將鍵盤遙控或高層速度指令轉為 MAVLink SET_POSITION_TARGET_LOCAL_NED"""
        if not self.connected or self.mav_conn is None:
            return

        # 檢查一鍵返航 (RTH -> ArduPilot 原生 RTL 模式)
        if msg.angular.y > 1.5:
            self.set_arducopter_mode('RTL')
            return

        # ENU 機體速度轉 NED 機體速度 (Forward, Right, Down)
        vx_forward = float(msg.linear.x)
        vy_right = float(-msg.linear.y)
        vz_down = 0.0
        yaw_rate_ned = float(-msg.angular.z)

        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        )

        self.mav_conn.mav.set_position_target_local_ned_send(
            0,
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            type_mask,
            0.0, 0.0, 0.0,
            vx_forward, vy_right, vz_down,
            0.0, 0.0, 0.0,
            0.0, yaw_rate_ned
        )

    def attitude_callback(self, msg: Twist):
        """將 `/cmd_attitude` 轉為 MAVLink SET_ATTITUDE_TARGET 封包"""
        if not self.connected or self.mav_conn is None:
            return

        # ENU -> NED 姿態轉換
        roll_ned = float(msg.angular.x)
        pitch_ned = float(-msg.angular.y)
        yaw_rate_ned = float(-msg.angular.z)
        # 歸一化油門 [0.0 ~ 1.0] (以 6.86N 對應 0.5 懸停油門)
        thrust_norm = max(0.0, min(1.0, float(msg.linear.z) / (6.86 * 2.0)))

        w, x, y, z = euler_to_quaternion(roll_ned, pitch_ned, 0.0)
        self.mav_conn.mav.set_attitude_target_send(
            0,
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            0b00000011,  # Ignore body roll/pitch rates, use attitude quaternion + yaw rate + thrust
            [w, x, y, z],
            0.0, 0.0, yaw_rate_ned,
            thrust_norm
        )

    def poll_mavlink_telemetry(self):
        """非阻塞輪詢 MAVLink 封包並轉換為 ROS 2 ENU Odometry"""
        if self.mav_conn is None:
            return

        while True:
            msg = self.mav_conn.recv_match(blocking=False)
            if msg is None:
                break

            mtype = msg.get_type()
            if mtype == 'HEARTBEAT' and not self.connected:
                self.connected = True
                self.get_logger().info(
                    f"✅ 已成功連線至 ArduPilot (System ID: {self.mav_conn.target_system})！"
                )
                if self.auto_arm:
                    self.arm_and_takeoff(self.takeoff_alt)

            elif mtype == 'LOCAL_POSITION_NED':
                # NED (x=North, y=East, z=Down) -> ENU (x=East, y=North, z=Up)
                self.enu_x = float(msg.y)
                self.enu_y = float(msg.x)
                self.enu_z = float(-msg.z)
                self.enu_vx = float(msg.vy)
                self.enu_vy = float(msg.vx)
                self.enu_vz = float(-msg.vz)

            elif mtype == 'ATTITUDE':
                self.roll = float(msg.roll)
                self.pitch = float(-msg.pitch)
                self.yaw = float(-msg.yaw + math.pi * 0.5)
                self.roll_rate = float(msg.rollspeed)
                self.pitch_rate = float(-msg.pitchspeed)
                self.yaw_rate = float(-msg.yawspeed)
                self.publish_odom()

    def publish_odom(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.enu_x
        odom.pose.pose.position.y = self.enu_y
        odom.pose.pose.position.z = self.enu_z

        w, x, y, z = euler_to_quaternion(self.roll, self.pitch, self.yaw)
        odom.pose.pose.orientation.w = w
        odom.pose.pose.orientation.x = x
        odom.pose.pose.orientation.y = y
        odom.pose.pose.orientation.z = z

        odom.twist.twist.linear.x = self.enu_vx
        odom.twist.twist.linear.y = self.enu_vy
        odom.twist.twist.linear.z = self.enu_vz
        odom.twist.twist.angular.x = self.roll_rate
        odom.twist.twist.angular.y = self.pitch_rate
        odom.twist.twist.angular.z = self.yaw_rate

        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = ArduPilotMavlinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
