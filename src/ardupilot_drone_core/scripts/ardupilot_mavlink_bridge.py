#!/usr/bin/env python3
"""
ArduPilot MAVLink / SITL / 翔大 H7V1 實體飛控板雙向通訊橋接節點 (ardupilot_mavlink_bridge)

功能說明：
1. 支援連接實體 翔大 H7V1 (預設 /dev/ttyACM0:921600 或 /dev/ttyUSB0) 或 SITL 模擬 (udp:127.0.0.1:14550)。
2. 主動請求高頻資料串流 (Stream Rate: 姿態 50Hz, 位置 50Hz, 電量與狀態 10Hz)。
3. 座標系自動轉換：將 ROS 2 標準 ENU (東-北-天) 座標與 ArduPilot 標準 NED (北-東-地) 座標雙向無縫轉換。
4. 接收上層 `/teleop_cmd`、`/cmd_attitude`、`/ardupilot/cmd_mode`、`/ardupilot/cmd_arm` 指令，映射為標準 MAVLink 協定：
   - GUIDED / LOITER / RTL / STABILIZE 模式切換 (SET_MODE)
   - 自動解鎖與起飛 (MAV_CMD_COMPONENT_ARM_DISARM / MAV_CMD_NAV_TAKEOFF)
   - 速度與位置導航 (SET_POSITION_TARGET_LOCAL_NED)
   - 姿態與推力控制 (SET_ATTITUDE_TARGET)
   - 一鍵返航模式 (RTL - Return-To-Launch)
5. 接收 ArduPilot EKF3 狀態估測，發布為 ROS 2 標準話題：
   - `/odom` (50Hz nav_msgs/Odometry)
   - `/battery_state` (sensor_msgs/BatteryState)
   - `/flight_mode` (std_msgs/String)
   - `/ardupilot/status` (std_msgs/String)
6. 內建連線心跳看門狗 (Watchdog) 與斷線保護。
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, Bool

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
    z = cr * cp * sy - sr * cp * cy
    return w, x, y, z


class ArduPilotMavlinkBridge(Node):
    def __init__(self):
        super().__init__('ardupilot_mavlink_bridge')

        # 宣告連線與導航參數
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('fcu_url', '')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('takeoff_altitude', 2.0)
        self.declare_parameter('auto_arm_and_takeoff', False)
        self.declare_parameter('stream_rate_attitude', 50)
        self.declare_parameter('stream_rate_position', 50)
        self.declare_parameter('stream_rate_extra', 10)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        fcu_url_param = self.get_parameter('fcu_url').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_takeoff').value)
        self.rate_att = int(self.get_parameter('stream_rate_attitude').value)
        self.rate_pos = int(self.get_parameter('stream_rate_position').value)
        self.rate_ext = int(self.get_parameter('stream_rate_extra').value)

        # 自動決定連線 URL
        if fcu_url_param and len(fcu_url_param.strip()) > 0:
            self.fcu_url = fcu_url_param.strip()
        else:
            # 若為實體串口，組裝成串口路徑與鮑率
            self.fcu_url = f"{self.port}:{self.baud}"

        # ROS 2 發布者
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.sitl_odom_pub = self.create_publisher(Odometry, '/ardupilot/sitl_odom', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.mode_pub = self.create_publisher(String, '/flight_mode', 10)
        self.status_pub = self.create_publisher(String, '/ardupilot/status', 10)

        # ROS 2 訂閱者
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)
        self.att_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.attitude_callback, 10)
        self.mode_sub = self.create_subscription(
            String, '/ardupilot/cmd_mode', self.mode_cmd_callback, 10)
        self.arm_sub = self.create_subscription(
            Bool, '/ardupilot/cmd_arm', self.arm_cmd_callback, 10)

        # 狀態內部變數
        self.mav_conn = None
        self.connected = False
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.last_heartbeat_time = 0.0

        # EKF3 狀態緩存 (ENU 座標系)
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
            self.get_logger().error(
                "❌ 系統尚未安裝 pymavlink！請執行 `pip install pymavlink` 或 `apt install python3-pymavlink`。"
            )
            return

        # 啟動 MAVLink 連線
        self.connect_mavlink()

        # 50Hz (20ms) 輪詢接收 MAVLink 封包
        self.timer = self.create_timer(0.02, self.poll_mavlink_telemetry)

        # 1Hz (1s) 連線狀態看門狗定時器
        self.watchdog_timer = self.create_timer(1.0, self.connection_watchdog)

    def connect_mavlink(self):
        """建立 MAVLink 連線 (支援實體串口 /dev/ttyACM0 與 UDP 連線)"""
        try:
            self.get_logger().info(f"🔗 正在連接 翔大 H7V1 / ArduPilot 飛控 ({self.fcu_url})...")
            self.mav_conn = mavutil.mavlink_connection(self.fcu_url, baud=self.baud, autoreconnect=True)
            self.get_logger().info("⏳ 等待 ArduPilot MAVLink Heartbeat 心跳包中...")
        except Exception as e:
            self.get_logger().error(f"❌ MAVLink 連線初始化失敗: {e}")

    def request_message_streams(self):
        """向 H7V1 請求定頻資料串流 (Stream Rates)，確保上位機即時取得姿態與狀態"""
        if self.mav_conn is None:
            return

        try:
            target_sys = self.mav_conn.target_system
            target_comp = self.mav_conn.target_component

            # 姿態與角速度 (ATTITUDE / EXTRA1)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
                self.rate_att, 1
            )
            # 位置與速度 (LOCAL_POSITION_NED / POSITION)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                self.rate_pos, 1
            )
            # 系統狀態與電量 (SYS_STATUS / EXTENDED_STATUS)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
                self.rate_ext, 1
            )
            # 原始感測器資料 (RAW_SENSORS)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                self.rate_ext, 1
            )
            self.get_logger().info(
                f"📡 已發送資料串流請求: 姿態={self.rate_att}Hz, 位置={self.rate_pos}Hz, 電量狀態={self.rate_ext}Hz"
            )
        except Exception as e:
            self.get_logger().warn(f"⚠️ 請求 MAVLink 資料串流時發生異常: {e}")

    def connection_watchdog(self):
        """監控心跳逾時與連線健康度"""
        if not self.connected:
            return

        time_since_heartbeat = time.time() - self.last_heartbeat_time
        if time_since_heartbeat > 3.0:
            self.get_logger().warn(
                f"⚠️ 與飛控板失去心跳連線 (逾時 {time_since_heartbeat:.1f} 秒)！"
            )
            self.connected = False
            status_msg = String()
            status_msg.data = "DISCONNECTED"
            self.status_pub.publish(status_msg)

    def set_arducopter_mode(self, mode_name: str):
        """切換 ArduCopter 飛行模式 (如 GUIDED, RTL, LAND, LOITER, STABILIZE)"""
        if not self.connected or self.mav_conn is None:
            self.get_logger().warn(f"⚠️ 尚未連線，無法切換模式至 {mode_name}")
            return

        mode_name_upper = mode_name.upper().strip()
        mode_mapping = self.mav_conn.mode_mapping()
        if mode_mapping and mode_name_upper in mode_mapping:
            mode_id = mode_mapping[mode_name_upper]
            self.mav_conn.mav.set_mode_send(
                self.mav_conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )
            self.get_logger().info(f"✈️ 已發送模式切換指令: {mode_name_upper} (ID: {mode_id})")
        else:
            self.get_logger().error(f"❌ 不支援的飛行模式名稱: {mode_name}")

    def mode_cmd_callback(self, msg: String):
        """訂閱 ROS 2 話題 `/ardupilot/cmd_mode` 切換模式"""
        self.set_arducopter_mode(msg.data)

    def arm_cmd_callback(self, msg: Bool):
        """訂閱 ROS 2 話題 `/ardupilot/cmd_arm` 解鎖或上鎖"""
        if not self.connected or self.mav_conn is None:
            return

        arm_val = 1 if msg.data else 0
        action_str = "解鎖 (ARM)" if msg.data else "上鎖 (DISARM)"
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, arm_val, 21196 if not msg.data else 0, 0, 0, 0, 0, 0
        )
        self.get_logger().info(f"⚡ 已發送馬達 {action_str} 指令！")

    def arm_and_takeoff(self, altitude: float):
        """發送 GUIDED 模式解鎖與自動起飛指令"""
        if not self.connected or self.mav_conn is None:
            return

        self.set_arducopter_mode('GUIDED')
        time.sleep(0.1)
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
        time.sleep(0.3)
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, altitude
        )
        self.is_armed = True
        self.get_logger().info(f"🚀 已發送 GUIDED 解鎖與起飛至 {altitude:.1f}m 指令！")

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
            0b00000011,  # Ignore roll/pitch angular rates, use quaternion + yaw_rate + thrust
            [w, x, y, z],
            0.0, 0.0, yaw_rate_ned,
            thrust_norm
        )

    def poll_mavlink_telemetry(self):
        """非阻塞輪詢 MAVLink 封包並轉換發布至 ROS 2 話題"""
        if self.mav_conn is None:
            return

        while True:
            msg = self.mav_conn.recv_match(blocking=False)
            if msg is None:
                break

            mtype = msg.get_type()
            now_sec = time.time()

            if mtype == 'HEARTBEAT':
                self.last_heartbeat_time = now_sec
                was_connected = self.connected
                self.connected = True

                # 解析安全解鎖狀態
                self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

                # 解析當前飛行模式名稱
                mode_mapping = self.mav_conn.mode_mapping()
                if mode_mapping:
                    inv_map = {v: k for k, v in mode_mapping.items()}
                    new_mode = inv_map.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
                else:
                    new_mode = f"MODE_{msg.custom_mode}"

                if new_mode != self.current_mode:
                    self.current_mode = new_mode
                    self.get_logger().info(f"✈️ 飛控模式變更為: {self.current_mode}")

                # 發布模式與狀態話題
                mode_msg = String()
                mode_msg.data = self.current_mode
                self.mode_pub.publish(mode_msg)

                status_msg = String()
                status_msg.data = f"CONNECTED|MODE:{self.current_mode}|ARMED:{self.is_armed}"
                self.status_pub.publish(status_msg)

                # 首次連線成功時觸發設定
                if not was_connected:
                    self.get_logger().info(
                        f"✅ 已成功連線至 翔大 H7V1 / ArduPilot！(System ID: {self.mav_conn.target_system})"
                    )
                    self.request_message_streams()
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

            elif mtype == 'SYS_STATUS':
                # 電壓 (mV -> V), 電流 (cA -> A), 剩餘百分比
                bat = BatteryState()
                bat.header.stamp = self.get_clock().now().to_msg()
                bat.voltage = float(msg.voltage_battery) / 1000.0 if msg.voltage_battery != -1 else 0.0
                bat.current = float(msg.current_battery) / 100.0 if msg.current_battery != -1 else 0.0
                bat.percentage = float(msg.battery_remaining) / 100.0 if msg.battery_remaining != -1 else 1.0
                bat.present = True
                self.battery_pub.publish(bat)

    def publish_odom(self):
        """將融合後的狀態以 ROS 2 ENU 格式發布"""
        odom = Odometry()
        now = self.get_clock().now().to_msg()
        odom.header.stamp = now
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
        self.sitl_odom_pub.publish(odom)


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
