#!/usr/bin/env python3
"""
ArduPilot MAVLink / SITL / ArkLab HJ743 (STM32H743) & 翔大 H7V1 實體飛控板雙向通訊橋接節點 (ardupilot_mavlink_bridge)

功能說明：
1. 支援連接實體 ArkLab HJ743 / 翔大 H7V1 (預設 /dev/ttyACM0:921600 或 /dev/ttyTHS1) 或 SITL 模擬 (udp:127.0.0.1:14550)。
2. 主動請求高頻資料串流 (Stream Rate: 姿態 50Hz, 位置 50Hz, 電量與狀態 10Hz)。
3. 座標系自動轉換：將 ROS 2 標準 ENU (東-北-天) 座標與 ArduPilot 標準 NED (北-東-地) 座標雙向無縫轉換。
4. 支援雙軌控制指令接收：
   - `/cmd_vel` (World ENU 3D 速度導航) -> `SET_POSITION_TARGET_LOCAL_NED` (MAV_FRAME_LOCAL_NED)
   - `/teleop_cmd` (Body 機體速度與模式控制) -> `SET_POSITION_TARGET_LOCAL_NED` (MAV_FRAME_BODY_OFFSET_NED)
   - `/cmd_attitude` (姿態與牛頓推力控制) -> `SET_ATTITUDE_TARGET` (內建動態懸停油門標定與電池壓降補償)
   - `/ardupilot/cmd_mode`、`/ardupilot/cmd_arm` -> GUIDED / LOITER / RTL / LAND 模式切換與安全解鎖
5. 接收 ArduPilot EKF3 狀態估測，發布為 ROS 2 標準話題：
   - `/odom` (50Hz nav_msgs/Odometry)
   - `/battery_state` (sensor_msgs/BatteryState)
   - `/flight_mode` (std_msgs/String)
   - `/ardupilot/armed_state` (std_msgs/Bool)
   - `/ardupilot/status` (std_msgs/String)
6. 內建連線心跳看門狗 (Watchdog) 與斷線保護。
"""

import math
import os
import time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float64, String, Bool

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
        # 控制通道仲裁模式：'velocity' (預設，使用 /cmd_vel GUIDED 速度閉環)、'attitude' (使用 /cmd_attitude 姿態油門)、'auto'
        self.declare_parameter('control_mode', 'velocity')

        # 動態推力標定與電池電壓補償參數 (消除硬編碼 13.72N 風險)
        self.declare_parameter('hover_thrust_n', 6.86)
        self.declare_parameter('hover_thrust_ratio', 0.45)
        self.declare_parameter('max_total_thrust_n', 16.0)
        self.declare_parameter('battery_comp_enabled', True)
        self.declare_parameter('nominal_voltage', 16.0)
        self.declare_parameter('battery_warn_voltage', 14.2)
        self.declare_parameter('battery_crit_voltage', 13.6)
        self.declare_parameter('auto_rtl_on_critical_battery', True)

        self.port = str(self.get_parameter('port').value).strip()
        self.baud = int(self.get_parameter('baud').value)
        fcu_url_param = str(self.get_parameter('fcu_url').value).strip()
        self.odom_topic = self.get_parameter('odom_topic').value
        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_takeoff').value)
        self.rate_att = int(self.get_parameter('stream_rate_attitude').value)
        self.rate_pos = int(self.get_parameter('stream_rate_position').value)
        self.rate_ext = int(self.get_parameter('stream_rate_extra').value)
        self.control_mode = str(self.get_parameter('control_mode').value).strip().lower()

        self.hover_thrust_n = float(self.get_parameter('hover_thrust_n').value)
        self.hover_thrust_ratio = float(self.get_parameter('hover_thrust_ratio').value)
        self.max_total_thrust_n = float(self.get_parameter('max_total_thrust_n').value)
        self.battery_comp_enabled = bool(self.get_parameter('battery_comp_enabled').value)
        self.nominal_voltage = float(self.get_parameter('nominal_voltage').value)
        self.battery_warn_voltage = float(self.get_parameter('battery_warn_voltage').value)
        self.battery_crit_voltage = float(self.get_parameter('battery_crit_voltage').value)
        self.auto_rtl_on_crit = bool(self.get_parameter('auto_rtl_on_critical_battery').value)

        # 解析實體串口與網路連線 URI (注意：pymavlink 對實體串口必須傳入純裝置路徑如 /dev/ttyACM0 與 baud，不可加 :921600 否則會被誤判為 UDP host:port)
        self.device_or_url, self.baud, self.is_serial, self.fcu_url = self._resolve_endpoint(
            self.port, self.baud, fcu_url_param
        )

        self.add_on_set_parameters_callback(self._on_parameter_change)

        # ROS 2 發布者
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.sitl_odom_pub = self.create_publisher(Odometry, '/ardupilot/sitl_odom', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.mode_pub = self.create_publisher(String, '/flight_mode', 10)
        self.armed_pub = self.create_publisher(Bool, '/ardupilot/armed_state', 10)
        self.spool_pub = self.create_publisher(String, '/ardupilot/spool_state', 10)
        self.ekf_pub = self.create_publisher(Bool, '/ardupilot/ekf_healthy', 10)
        self.status_pub = self.create_publisher(String, '/ardupilot/status', 10)

        # ROS 2 訂閱者
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.att_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.attitude_callback, 10)
        self.mode_sub = self.create_subscription(
            String, '/ardupilot/cmd_mode', self.mode_cmd_callback, 10)
        self.arm_sub = self.create_subscription(
            Bool, '/ardupilot/cmd_arm', self.arm_cmd_callback, 10)
        self.hover_learn_sub = self.create_subscription(
            Float64, '/ardupilot/learned_hover_thrust', self.learned_hover_callback, 10)

        # 狀態內部變數
        self.mav_conn = None
        self.connected = False
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.last_heartbeat_time = 0.0
        self.last_cmd_vel_time = 0.0
        self.battery_voltage = 0.0
        self.battery_alert_state = "OK"
        self.ekf_flags = 0
        self.ekf_healthy = True
        self.gps_fix_type = 0
        self.gps_satellites = 0
        self._waiting_serial_logged = False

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

    @staticmethod
    def _resolve_endpoint(port: str, baud: int, fcu_url_param: str):
        """
        解析連線目標，區分實體串口 (/dev/tty* 或 COM*) 與網路位址 (udp:/tcp:)，
        避免 pymavlink 將 `/dev/ttyACM0:921600` 誤判為網路 `host:port` 拋出 DNS 錯誤。
        """
        target = fcu_url_param if fcu_url_param else port
        is_serial = target.startswith('/') or target.upper().startswith('COM')
        if is_serial:
            if ':' in target:
                dev_part, baud_part = target.rsplit(':', 1)
                if baud_part.isdigit():
                    baud = int(baud_part)
                target = dev_part
            return target, baud, True, f"{target}:{baud}"
        return target, baud, False, target

    @staticmethod
    def evaluate_ekf_health(flags: int) -> bool:
        """
        評估 ArduPilot EKF_STATUS_REPORT 旗標健康度：
        bit 0 (1): EKF_ATTITUDE
        bit 1 (2): EKF_VELOCITY_HORIZ
        bit 2 (4): EKF_VELOCITY_VERT
        bit 3 (8): EKF_POS_HORIZ_REL
        bit 4 (16): EKF_POS_HORIZ_ABS
        bit 5 (32): EKF_POS_VERT_ABS
        bit 7 (128): EKF_CONST_POS_MODE (若為 1 代表無有效水平速度/位置估測)
        bit 10 (1024): EKF_UNINITIALIZED (若為 1 代表 EKF 尚未完成初始化)
        """
        attitude_ok = bool(flags & 0x01)
        vert_ok = bool(flags & 0x20) or bool(flags & 0x04)
        const_pos_mode = bool(flags & 0x80)
        uninitialized = bool(flags & 0x400)
        return attitude_ok and vert_ok and (not const_pos_mode) and (not uninitialized)

    def evaluate_battery_alert(self, voltage: float) -> str:
        """評估電池電壓兩階段安全警報：OK / LOW_WARN / CRITICAL_RTL"""
        if voltage <= 5.0:
            return "NO_BAT"
        if voltage <= self.battery_crit_voltage:
            return "CRITICAL_RTL"
        if voltage <= self.battery_warn_voltage:
            return "LOW_WARN"
        return "OK"

    def learned_hover_callback(self, msg: Float64):
        """同步線上學習之懸停推力基準值 (N)"""
        val = float(msg.data)
        if math.isfinite(val) and 4.0 <= val <= 12.0:
            self.hover_thrust_n = val

    def _on_parameter_change(self, params):
        for param in params:
            if param.name == 'control_mode':
                self.control_mode = str(param.value).strip().lower()
            elif param.name == 'hover_thrust_n':
                self.hover_thrust_n = float(param.value)
            elif param.name == 'hover_thrust_ratio':
                self.hover_thrust_ratio = float(param.value)
            elif param.name == 'max_total_thrust_n':
                self.max_total_thrust_n = float(param.value)
            elif param.name == 'battery_comp_enabled':
                self.battery_comp_enabled = bool(param.value)
            elif param.name == 'nominal_voltage':
                self.nominal_voltage = float(param.value)
            elif param.name == 'battery_warn_voltage':
                self.battery_warn_voltage = float(param.value)
            elif param.name == 'battery_crit_voltage':
                self.battery_crit_voltage = float(param.value)
            elif param.name == 'auto_rtl_on_critical_battery':
                self.auto_rtl_on_crit = bool(param.value)
        return SetParametersResult(successful=True, reason="MAVLink bridge parameters updated")

    def connect_mavlink(self):
        """建立 MAVLink 連線 (支援實體串口 /dev/ttyACM0 熱插拔待命與 UDP/TCP 連線)"""
        if self.is_serial and not os.path.exists(self.device_or_url):
            if not self._waiting_serial_logged:
                self.get_logger().info(
                    f"⏳ 實體串口 {self.device_or_url} (@ {self.baud} bps) 尚未插入，處於離線熱插拔監聽模式..."
                )
                self._waiting_serial_logged = True
            self.mav_conn = None
            return

        try:
            self._waiting_serial_logged = False
            self.get_logger().info(
                f"🔗 正在連接 ArkLab HJ743 / ArduPilot 飛控 ({self.fcu_url} | 模式: {self.control_mode})..."
            )
            self.mav_conn = mavutil.mavlink_connection(self.device_or_url, baud=self.baud, autoreconnect=True)
            self.get_logger().info("⏳ 等待 ArduPilot MAVLink Heartbeat 心跳包中...")
        except Exception as e:
            self.mav_conn = None
            self.get_logger().error(f"❌ MAVLink 連線初始化失敗: {e}")

    def request_message_streams(self):
        """向 HJ743 請求定頻資料串流 (Stream Rates)，確保上位機即時取得姿態與狀態"""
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
            # 原始感測器資料與 EKF 狀態 (RAW_SENSORS / EXTRA3)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                self.rate_ext, 1
            )
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA3,
                self.rate_ext, 1
            )
            self.get_logger().info(
                f"📡 已發送資料串流請求: 姿態={self.rate_att}Hz, 位置={self.rate_pos}Hz, 電量/EKF={self.rate_ext}Hz"
            )
        except Exception as e:
            self.get_logger().warn(f"⚠️ 請求 MAVLink 資料串流時發生異常: {e}")

    def connection_watchdog(self):
        """監控心跳逾時、連線健康度與實體串口熱插拔自動重連"""
        if self.mav_conn is None:
            self.connect_mavlink()
            return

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

    def compute_normalized_thrust(self, thrust_newtons: float) -> float:
        """
        將期望總推力 (Newtons) 轉為歸一化油門 [0.0 ~ 1.0]：
        1. 分段線性錨定：將 hover_thrust_n (預設 6.86N) 精準映射至 hover_thrust_ratio (預設 0.45)。
        2. 電池壓降動態補償：當電池電壓隨飛行時間下降時，自動微調油門補償推力衰減。
        """
        f_des = max(0.0, float(thrust_newtons))
        if f_des <= 0.01:
            return 0.0

        f_hover = max(0.5, self.hover_thrust_n)
        u_hover = max(0.15, min(0.80, self.hover_thrust_ratio))
        f_max = max(f_hover + 1.0, self.max_total_thrust_n)

        if f_des <= f_hover:
            u_norm = u_hover * (f_des / f_hover)
        else:
            u_norm = u_hover + (1.0 - u_hover) * ((f_des - f_hover) / (f_max - f_hover))

        # 電池壓降補償 (Battery Voltage Droop Compensation)
        if self.battery_comp_enabled and 9.0 <= self.battery_voltage <= 26.0 and self.nominal_voltage > 9.0:
            v_comp = max(0.85, min(1.25, self.nominal_voltage / self.battery_voltage))
            u_norm *= v_comp

        return max(0.0, min(1.0, u_norm))

    def cmd_vel_callback(self, msg: Twist):
        """
        將上層發布之世界座標系速度 `/cmd_vel` (World ENU: vx=East, vy=North, vz=Up)
        轉為 MAVLink `SET_POSITION_TARGET_LOCAL_NED` (Local NED: vn=North, ve=East, vd=Down)
        供 ArkLab HJ743 內部 400Hz EKF3 與高度/速度控制器直接閉環追蹤。
        """
        self.last_cmd_vel_time = time.monotonic()
        if self.control_mode == 'attitude':
            return
        if not self.connected or self.mav_conn is None:
            return

        vn_north = float(msg.linear.y)
        ve_east = float(msg.linear.x)
        vd_down = float(-msg.linear.z)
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
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0.0, 0.0, 0.0,
            vn_north, ve_east, vd_down,
            0.0, 0.0, 0.0,
            0.0, yaw_rate_ned
        )

    def teleop_callback(self, msg: Twist):
        """將鍵盤遙控或高層機體速度指令轉為 MAVLink SET_POSITION_TARGET_LOCAL_NED"""
        if not self.connected or self.mav_conn is None:
            return

        # 檢查一鍵返航 (RTH -> ArduPilot 原生 RTL 模式) 或降落 (LAND)
        if msg.angular.y > 1.5:
            self.set_arducopter_mode('RTL')
            return
        elif msg.angular.y < -1.5:
            self.set_arducopter_mode('LAND')
            return

        # 若上層 mission_planner 正在以 50Hz 發送世界系 /cmd_vel，避免重複發送衝突的機體系速度封包
        if (time.monotonic() - self.last_cmd_vel_time) < 0.5:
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
        """
        將 `/cmd_attitude` 轉為 MAVLink SET_ATTITUDE_TARGET 封包。
        僅當 control_mode == 'attitude' (或 'auto' 且無 /cmd_vel 訊號) 時發送，
        避免與 GUIDED 速度模式封包 (`SET_POSITION_TARGET_LOCAL_NED`) 產生 50Hz 子模式互搶。
        """
        if self.control_mode == 'velocity':
            return
        if self.control_mode == 'auto' and (time.monotonic() - self.last_cmd_vel_time) < 0.5:
            return
        if not self.connected or self.mav_conn is None:
            return

        # ENU -> NED 姿態轉換
        roll_ned = float(msg.angular.x)
        pitch_ned = float(-msg.angular.y)
        yaw_rate_ned = float(-msg.angular.z)

        # 透過動態懸停推力標定與壓降補償計算歸一化油門 [0.0 ~ 1.0]
        thrust_norm = self.compute_normalized_thrust(float(msg.linear.z))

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

                # 發布模式、解鎖、Spool 狀態與綜合健康度話題
                mode_msg = String()
                mode_msg.data = self.current_mode
                self.mode_pub.publish(mode_msg)

                armed_msg = Bool()
                armed_msg.data = self.is_armed
                self.armed_pub.publish(armed_msg)

                spool_msg = String()
                if not self.is_armed:
                    spool_msg.data = "SHUT_DOWN"
                elif self.enu_z > 0.20:
                    spool_msg.data = "THROTTLE_UNLIMITED"
                else:
                    spool_msg.data = "SPIN_WHEN_ARMED"
                self.spool_pub.publish(spool_msg)

                ekf_msg = Bool()
                ekf_msg.data = self.ekf_healthy
                self.ekf_pub.publish(ekf_msg)

                status_msg = String()
                status_msg.data = (
                    f"CONNECTED|MODE:{self.current_mode}|ARMED:{self.is_armed}"
                    f"|EKF_OK:{self.ekf_healthy}|GPS_FIX:{self.gps_fix_type}"
                    f"|SATS:{self.gps_satellites}|BAT:{self.battery_alert_state}"
                )
                self.status_pub.publish(status_msg)

                # 首次連線成功時觸發設定
                if not was_connected:
                    self.get_logger().info(
                        f"✅ 已成功連線至 ArkLab HJ743 / ArduPilot！(System ID: {self.mav_conn.target_system})"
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

            elif mtype == 'EKF_STATUS_REPORT':
                self.ekf_flags = int(msg.flags)
                self.ekf_healthy = self.evaluate_ekf_health(self.ekf_flags)
                ekf_msg = Bool()
                ekf_msg.data = self.ekf_healthy
                self.ekf_pub.publish(ekf_msg)

            elif mtype == 'GPS_RAW_INT':
                self.gps_fix_type = int(msg.fix_type)
                self.gps_satellites = int(msg.satellites_visible)

            elif mtype == 'SYS_STATUS':
                # 電壓 (mV -> V), 電流 (cA -> A), 剩餘百分比
                bat = BatteryState()
                bat.header.stamp = self.get_clock().now().to_msg()
                bat.voltage = float(msg.voltage_battery) / 1000.0 if msg.voltage_battery != -1 else 0.0
                bat.current = float(msg.current_battery) / 100.0 if msg.current_battery != -1 else 0.0
                bat.percentage = float(msg.battery_remaining) / 100.0 if msg.battery_remaining != -1 else 1.0
                bat.present = True
                self.battery_voltage = bat.voltage
                prev_alert = self.battery_alert_state
                self.battery_alert_state = self.evaluate_battery_alert(self.battery_voltage)
                if self.battery_alert_state != prev_alert and self.battery_alert_state in ("LOW_WARN", "CRITICAL_RTL"):
                    self.get_logger().warn(
                        f"🔋 [Battery Failsafe] 電壓狀態警報: {self.battery_alert_state} ({self.battery_voltage:.2f}V)"
                    )
                    if (
                        self.battery_alert_state == "CRITICAL_RTL"
                        and self.auto_rtl_on_crit
                        and self.is_armed
                        and self.current_mode != "RTL"
                    ):
                        self.set_arducopter_mode('RTL')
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

