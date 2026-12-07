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
import socket
import subprocess
import time

os.environ.setdefault('MAVLINK20', '1')
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, Vector3Stamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, NavSatFix
from std_msgs.msg import Float64, String, Bool, Float64MultiArray, Int32MultiArray
from tf2_msgs.msg import TFMessage

try:
    from pymavlink import mavutil
    HAS_PYMAVLINK = True
except ImportError:
    HAS_PYMAVLINK = False


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    """將歐拉角 (Roll, Pitch, Yaw) 轉為單位四元數 (w, x, y, z) [ZYX Intrinsic]"""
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


def quaternion_to_euler(w: float, x: float, y: float, z: float):
    """將四元數 (w, x, y, z) 轉為歐拉角 (roll, pitch, yaw) [rad]"""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi * 0.5, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class ArduPilotMavlinkBridge(Node):
    def __init__(self, **kwargs):
        super().__init__('ardupilot_mavlink_bridge', **kwargs)

        # 宣告連線與導航參數
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('fcu_url', '')
        self.declare_parameter('board_name', '翔大 H7V1 (SDMODELH7V1)')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('vision_odom_topic', '/vision_odom')
        self.declare_parameter('enable_vision_odom', True)
        self.declare_parameter('takeoff_altitude', 2.0)
        self.declare_parameter('auto_arm_and_takeoff', False)
        self.declare_parameter('stream_rate_attitude', 50)
        self.declare_parameter('stream_rate_position', 50)
        self.declare_parameter('stream_rate_extra', 10)
        self.declare_parameter('stream_rate_raw_sensors', 50)
        self.declare_parameter('stream_rate_rc_channels', 20)
        self.declare_parameter('enable_gcs_forward', True)
        self.declare_parameter('gcs_url', '127.0.0.1:14550')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('imu_raw_topic', '/imu/data_raw')
        # 控制通道仲裁模式：'velocity' (預設)、'attitude'、'rc_override' (虛擬 RC 遙控)、'auto'
        self.declare_parameter('control_mode', 'velocity')
        self.declare_parameter('ekf_require_horiz', False)
        self.declare_parameter('enable_rc_override', False)
        self.declare_parameter('enable_sim_gps', False)
        self.declare_parameter('enable_sim_rangefinder', False)

        # 動態推力標定與電池電壓補償參數 (支援 SDMODELH7V1 2S~8S LiPo 動態電芯配置)
        self.declare_parameter('hover_thrust_n', 6.86)
        self.declare_parameter('hover_thrust_ratio', 0.45)
        self.declare_parameter('max_total_thrust_n', 16.0)
        self.declare_parameter('battery_comp_enabled', True)
        self.declare_parameter('battery_cells', 4)
        self.declare_parameter('nominal_voltage', 16.0)
        self.declare_parameter('battery_warn_voltage', 14.2)
        self.declare_parameter('battery_crit_voltage', 13.6)
        self.declare_parameter('auto_rtl_on_critical_battery', True)

        self.port = str(self.get_parameter('port').value).strip()
        self.baud = int(self.get_parameter('baud').value)
        fcu_url_param = str(self.get_parameter('fcu_url').value).strip()
        self.board_name = str(self.get_parameter('board_name').value).strip()
        self.odom_topic = self.get_parameter('odom_topic').value
        self.vision_odom_topic = str(self.get_parameter('vision_odom_topic').value).strip()
        self.enable_vision_odom = bool(self.get_parameter('enable_vision_odom').value)
        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_takeoff').value)
        self.rate_att = int(self.get_parameter('stream_rate_attitude').value)
        self.rate_pos = int(self.get_parameter('stream_rate_position').value)
        self.rate_ext = int(self.get_parameter('stream_rate_extra').value)
        self.rate_raw = int(self.get_parameter('stream_rate_raw_sensors').value)
        self.rate_rc = int(self.get_parameter('stream_rate_rc_channels').value)
        self.enable_gcs_forward = bool(self.get_parameter('enable_gcs_forward').value)
        self.gcs_url = str(self.get_parameter('gcs_url').value).strip()
        self.imu_topic = str(self.get_parameter('imu_topic').value).strip()
        self.imu_raw_topic = str(self.get_parameter('imu_raw_topic').value).strip()
        self.control_mode = str(self.get_parameter('control_mode').value).strip().lower()
        self.ekf_require_horiz = bool(self.get_parameter('ekf_require_horiz').value)
        self.enable_rc_override = bool(self.get_parameter('enable_rc_override').value)
        self.enable_sim_gps = bool(self.get_parameter('enable_sim_gps').value)
        self.enable_sim_rangefinder = bool(self.get_parameter('enable_sim_rangefinder').value)

        self.hover_thrust_n = float(self.get_parameter('hover_thrust_n').value)
        self.hover_thrust_ratio = float(self.get_parameter('hover_thrust_ratio').value)
        self.max_total_thrust_n = float(self.get_parameter('max_total_thrust_n').value)
        self.battery_comp_enabled = bool(self.get_parameter('battery_comp_enabled').value)
        self.battery_cells = int(self.get_parameter('battery_cells').value)
        self.nominal_voltage = float(self.get_parameter('nominal_voltage').value)
        self.battery_warn_voltage = float(self.get_parameter('battery_warn_voltage').value)
        self.battery_crit_voltage = float(self.get_parameter('battery_crit_voltage').value)
        self.auto_rtl_on_crit = bool(self.get_parameter('auto_rtl_on_critical_battery').value)

        # 若使用者指定了非預設電芯數 (如由 3S/4S 預設切換至 2S~8S) 且電壓閾值仍為 4S 或 3S 預設值，自動按電芯數比例縮放
        if 2 <= self.battery_cells <= 8:
            is_default_4s = (
                abs(self.nominal_voltage - 16.0) < 1e-3
                and abs(self.battery_warn_voltage - 14.3) < 0.15
                and abs(self.battery_crit_voltage - 13.6) < 1e-3
            )
            is_default_3s = (
                abs(self.nominal_voltage - 12.0) < 1e-3
                and abs(self.battery_warn_voltage - 10.65) < 0.15
                and abs(self.battery_crit_voltage - 10.2) < 1e-3
            )
            if (self.battery_cells != 4 and is_default_4s) or (self.battery_cells != 3 and is_default_3s):
                self.configure_battery_cells(self.battery_cells)

        # 解析實體串口與網路連線 URI (注意：pymavlink 對實體串口必須傳入純裝置路徑如 /dev/ttyACM0 與 baud，不可加 :921600 否則會被誤判為 UDP host:port)
        self.device_or_url, self.baud, self.is_serial, self.fcu_url = self._resolve_endpoint(
            self.port, self.baud, fcu_url_param
        )

        self.add_on_set_parameters_callback(self._on_parameter_change)

        # ROS 2 發布者
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.sitl_odom_pub = self.create_publisher(Odometry, '/ardupilot/sitl_odom', 10)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 10)
        self.imu_raw_pub = self.create_publisher(Imu, self.imu_raw_topic, 10)
        self.attitude_pub = self.create_publisher(Vector3Stamped, '/ardupilot/attitude', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/ardupilot/pose', 10)
        self.motor_pub = self.create_publisher(Float64MultiArray, '/ardupilot/motor_outputs', 10)
        self.esc_pub = self.create_publisher(Float64MultiArray, '/ardupilot/esc_telemetry', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.mode_pub = self.create_publisher(String, '/flight_mode', 10)
        self.armed_pub = self.create_publisher(Bool, '/ardupilot/armed_state', 10)
        self.spool_pub = self.create_publisher(String, '/ardupilot/spool_state', 10)
        self.ekf_pub = self.create_publisher(Bool, '/ardupilot/ekf_healthy', 10)
        self.status_pub = self.create_publisher(String, '/ardupilot/status', 10)
        self.rangefinder_pub = self.create_publisher(Float64, '/ardupilot/rangefinder', 10)
        self.optflow_pub = self.create_publisher(Twist, '/ardupilot/optical_flow', 10)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)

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
        self.vision_odom_sub = self.create_subscription(
            Odometry, self.vision_odom_topic, self.vision_odom_callback, 10)
        self.rc_override_sub = self.create_subscription(
            Int32MultiArray, '/ardupilot/rc_override', self.rc_override_callback, 10)
        self.sim_gps_sub = self.create_subscription(
            NavSatFix, '/sim_sensor/gps_fix', self.sim_gps_callback, 10)
        self.sim_rng_sub = self.create_subscription(
            Float64, '/sim_sensor/rangefinder', self.sim_rangefinder_callback, 10)
        self.twin_odom_sub = self.create_subscription(
            Odometry, '/ardupilot/twin_odom', self._twin_odom_callback, 10)

        # 狀態內部變數 (ekf_healthy 初始預設為 False，待收到 EKF_STATUS_REPORT 確認收斂後轉為 True)
        self.mav_conn = None
        self.connected = False
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.last_heartbeat_time = 0.0
        self.last_cmd_vel_time = 0.0
        self.battery_voltage = 0.0
        self.battery_alert_state = "OK"
        self.ekf_flags = 0
        self._last_logged_ekf_flags = None
        self.ekf_healthy = False
        self.ekf_nav_ready = False
        self.gps_fix_type = 0
        self.gps_satellites = 0
        self.rangefinder_dist_m = 0.0
        self._waiting_serial_logged = False
        self._last_local_pos_time = 0.0
        self._last_twin_odom_mono = 0.0
        self._sim_gps_seq = 0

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

        # IMU 狀態緩存 (FLU 機體系: 前-左-上)
        self.imu_ax = 0.0
        self.imu_ay = 0.0
        self.imu_az = 9.80665
        self.imu_gx = 0.0
        self.imu_gy = 0.0
        self.imu_gz = 0.0
        self.motor_pwms = [1000.0, 1000.0, 1000.0, 1000.0]
        self.esc_rpms = [0.0, 0.0, 0.0, 0.0]

        # 地面站 (GCS) UDP 雙向透傳 Socket
        self.gcs_sock = None
        self.gcs_addr = None
        if self.enable_gcs_forward:
            self._init_gcs_socket()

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
    def clamp_rc_channels(channels):
        """
        將最多 8 通道的 RC PWM 值夾限於 ArduPilot 安全範圍：
        - 0 或 65535 保持原值（代表釋放/忽略該通道）
        - 其餘數值夾限於 [800, 2200] µs，未提供之尾端通道補 0
        """
        out = []
        for raw in list(channels)[:8]:
            val = int(round(raw))
            if val in (0, 65535):
                out.append(val)
            else:
                out.append(max(800, min(2200, val)))
        while len(out) < 8:
            out.append(0)
        return out

    @staticmethod
    def teleop_to_rc_channels(vx_fwd: float, vy_left: float, vz_up: float = 0.0, yaw_rate_ccw: float = 0.0):
        """將 ROS 2 Body-FLU `/teleop_cmd` 速度映射為 ArduPilot RC_CHANNELS_OVERRIDE [Ch1..Ch8]"""
        roll_norm = max(-1.0, min(1.0, float(-vy_left) / 1.2))
        pitch_norm = max(-1.0, min(1.0, float(-vx_fwd) / 1.2))
        thr_norm = max(-1.0, min(1.0, float(vz_up)))
        yaw_norm = max(-1.0, min(1.0, float(-yaw_rate_ccw)))

        ch1_roll = 1500 + int(round(roll_norm * 300.0))
        ch2_pitch = 1500 + int(round(pitch_norm * 300.0))
        ch3_thr = 1500 + int(round(thr_norm * 350.0))
        ch4_yaw = 1500 + int(round(yaw_norm * 300.0))
        return ArduPilotMavlinkBridge.clamp_rc_channels([ch1_roll, ch2_pitch, ch3_thr, ch4_yaw])

    @staticmethod
    def describe_ekf_flags(flags: int) -> str:
        """將 EKF_STATUS_REPORT 位元遮罩轉為可讀診斷字串"""
        labels = [
            (0x01, 'ATT'),
            (0x02, 'H_VEL'),
            (0x04, 'V_VEL'),
            (0x08, 'H_POS_REL'),
            (0x10, 'H_POS_ABS'),
            (0x20, 'V_POS_ABS'),
            (0x80, 'CONST_POS'),
            (0x400, 'UNINIT'),
        ]
        active = [name for bit, name in labels if flags & bit]
        return '|'.join(active) if active else 'NONE'

    @staticmethod
    def evaluate_ekf_health(flags: int, require_horiz: bool = False) -> bool:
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
        當 require_horiz=True (例如 GUIDED / LOITER / RTL 水平速度/位置閉環模式) 時，
        額外要求水平速度 (0x02) 與水平相對/絕對位置 (0x08 或 0x10) 有效。
        """
        attitude_ok = bool(flags & 0x01)
        vert_ok = bool(flags & 0x20) or bool(flags & 0x04)
        horiz_ok = bool(flags & 0x02) and (bool(flags & 0x08) or bool(flags & 0x10))
        const_pos_mode = bool(flags & 0x80)
        uninitialized = bool(flags & 0x400)
        base_ok = attitude_ok and vert_ok and (not const_pos_mode) and (not uninitialized)
        return (base_ok and horiz_ok) if require_horiz else base_ok

    @staticmethod
    def parse_sys_status_battery(voltage_mv: int, current_ca: int, remaining_pct: int):
        """
        安全解析 MAVLink SYS_STATUS 電量欄位：
        - voltage_battery 為 uint16 (mV)，ArduPilot 未偵測或無效時回傳 65535 (UINT16_MAX) 或 0
        - current_battery 為 int16 (10mA = cA)，未配備電流計時回傳 -1
        - battery_remaining 為 int8 (%)，未估測時回傳 -1
        """
        v_raw = int(voltage_mv)
        c_raw = int(current_ca)
        r_raw = int(remaining_pct)

        voltage = (float(v_raw) / 1000.0) if (0 < v_raw < 65535) else 0.0
        present = voltage > 5.0
        current = (float(c_raw) / 100.0) if (present and c_raw >= 0) else 0.0
        percentage = (float(r_raw) / 100.0) if (present and 0 <= r_raw <= 100) else 1.0
        return voltage, current, percentage, present

    @staticmethod
    def enu_pose_to_ned(x_enu: float, y_enu: float, z_enu: float, roll_enu: float, pitch_enu: float, yaw_enu: float):
        """將 ROS 2 ENU 位姿 (x_east, y_north, z_up, roll, pitch, yaw) 轉為 ArduPilot NED 位姿"""
        x_north = float(y_enu)
        y_east = float(x_enu)
        z_down = float(-z_enu)
        roll_ned = float(roll_enu)
        pitch_ned = float(-pitch_enu)
        yaw_ned = math.atan2(math.sin(-yaw_enu + math.pi * 0.5), math.cos(-yaw_enu + math.pi * 0.5))
        return x_north, y_east, z_down, roll_ned, pitch_ned, yaw_ned

    @staticmethod
    def enu_velocity_to_body_flu(vx_enu: float, vy_enu: float, vz_enu: float, yaw_enu: float):
        """
        將世界座標系速度 (World ENU: vx_east, vy_north, vz_up)
        經由 R_z(-ψ) 旋轉轉換為機體座標系速度 (Body FLU / child_frame_id='base_link')，
        確保符合 ROS REP 103 nav_msgs/Odometry 規範並避免上層 mission_planner 二次旋轉。
        """
        cos_y = math.cos(yaw_enu)
        sin_y = math.sin(yaw_enu)
        vx_body = float(vx_enu) * cos_y + float(vy_enu) * sin_y
        vy_body = -float(vx_enu) * sin_y + float(vy_enu) * cos_y
        vz_body = float(vz_enu)
        return vx_body, vy_body, vz_body

    def configure_battery_cells(self, cells: int):
        """依據 LiPo 電芯串數 (2S~8S) 自動計算標稱電壓、低電壓警告與嚴重低電壓返航門檻"""
        c = max(2, min(8, int(cells)))
        self.battery_cells = c
        self.nominal_voltage = round(c * 4.0, 2)
        self.battery_warn_voltage = round(c * 3.55, 2)
        self.battery_crit_voltage = round(c * 3.40, 2)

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
        """同步線上學習之懸停推力基準值 (N)，動態依據 max_total_thrust_n 調整夾限以支援實機大載重"""
        val = float(msg.data)
        max_allowed = max(12.0, 0.85 * self.max_total_thrust_n)
        if math.isfinite(val) and 1.5 <= val <= max_allowed:
            self.hover_thrust_n = val

    def _on_parameter_change(self, params):
        for param in params:
            if param.name == 'control_mode':
                self.control_mode = str(param.value).strip().lower()
            elif param.name == 'board_name':
                self.board_name = str(param.value).strip()
            elif param.name == 'ekf_require_horiz':
                self.ekf_require_horiz = bool(param.value)
            elif param.name == 'enable_vision_odom':
                self.enable_vision_odom = bool(param.value)
            elif param.name == 'enable_rc_override':
                self.enable_rc_override = bool(param.value)
            elif param.name == 'enable_sim_gps':
                self.enable_sim_gps = bool(param.value)
            elif param.name == 'enable_sim_rangefinder':
                self.enable_sim_rangefinder = bool(param.value)
            elif param.name == 'hover_thrust_n':
                self.hover_thrust_n = float(param.value)
            elif param.name == 'hover_thrust_ratio':
                self.hover_thrust_ratio = float(param.value)
            elif param.name == 'max_total_thrust_n':
                self.max_total_thrust_n = float(param.value)
            elif param.name == 'battery_comp_enabled':
                self.battery_comp_enabled = bool(param.value)
            elif param.name == 'battery_cells':
                self.configure_battery_cells(int(param.value))
            elif param.name == 'nominal_voltage':
                self.nominal_voltage = float(param.value)
            elif param.name == 'battery_warn_voltage':
                self.battery_warn_voltage = float(param.value)
            elif param.name == 'battery_crit_voltage':
                self.battery_crit_voltage = float(param.value)
            elif param.name == 'auto_rtl_on_critical_battery':
                self.auto_rtl_on_crit = bool(param.value)
            elif param.name == 'enable_gcs_forward':
                self.enable_gcs_forward = bool(param.value)
                if self.enable_gcs_forward and self.gcs_sock is None:
                    self._init_gcs_socket()
            elif param.name == 'gcs_url':
                self.gcs_url = str(param.value).strip()
                if self.enable_gcs_forward:
                    self._init_gcs_socket()
        return SetParametersResult(successful=True, reason="MAVLink bridge parameters updated")

    def _init_gcs_socket(self):
        """初始化與外部地面站 (Mission Planner / QGroundControl) 通訊之非阻塞 UDP Socket"""
        try:
            if self.gcs_sock is not None:
                try:
                    self.gcs_sock.close()
                except Exception:
                    pass
            parts = self.gcs_url.replace('udpout:', '').replace('udp:', '').split(':')
            host = parts[0] if parts[0] else '127.0.0.1'
            port = int(parts[1]) if len(parts) > 1 else 14550
            self.gcs_addr = (host, port)
            self.wsl_host_ip = None

            # 判斷是否透過 WSL2 PTY 虛擬串口對接 Windows Hub (Windows Hub 已直接負責轉發 UDP 14550，避免重複發送)
            is_wsl_pty = (
                self.is_serial
                and os.path.exists(self.device_or_url)
                and os.path.realpath(self.device_or_url).startswith('/dev/pts/')
            )
            if is_wsl_pty and host in ('127.0.0.1', 'localhost', '0.0.0.0'):
                self.gcs_addr = None
                self.gcs_sock = None
                self.get_logger().info(
                    f"📡 偵測到 WSL2 PTY 橋接模式 ({self.device_or_url})：Windows Mission Planner UDP {port} 已由 Windows Hub 直接轉發，略過重複轉發"
                )
                return

            # 若在 WSL2 環境且 host 為 127.0.0.1/localhost，讀取 Windows 宿主機真實虛擬網關 IP (避免只讀到 10.255.255.254 DNS 代理)
            if (not is_wsl_pty) and host in ('127.0.0.1', 'localhost', '0.0.0.0'):
                try:
                    out = subprocess.check_output(['ip', 'route', 'show', 'default'], text=True, timeout=1.0)
                    for line in out.splitlines():
                        parts = line.split()
                        if 'via' in parts:
                            self.wsl_host_ip = parts[parts.index('via') + 1]
                            break
                except Exception:
                    pass
                if not self.wsl_host_ip and os.path.exists('/etc/resolv.conf'):
                    try:
                        with open('/etc/resolv.conf', 'r') as rf:
                            for line in rf:
                                if line.strip().startswith('nameserver'):
                                    self.wsl_host_ip = line.strip().split()[1]
                                    break
                    except Exception:
                        pass

            self.gcs_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.gcs_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                self.gcs_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            except Exception:
                pass
            # 顯式綁定本地通訊埠以避免 Windows 環境在尚未 sendto 前呼叫 recvfrom 觸發 WinError 10022 (WSAEINVAL)
            try:
                self.gcs_sock.bind(('0.0.0.0', 0))
            except Exception:
                pass
            self.gcs_sock.setblocking(False)
            if is_wsl_pty and host in ('127.0.0.1', 'localhost', '0.0.0.0'):
                extra_hint = " (偵測到 WSL2 PTY 橋接模式，Windows Mission Planner 14550 由 Windows Hub 直接轉發)"
            elif self.wsl_host_ip:
                extra_hint = f" (WSL2 Windows 宿主機 IP: {self.wsl_host_ip})"
            else:
                extra_hint = ""
            self.get_logger().info(f"📡 已啟動地面站 (GCS) UDP 雙向透傳: 轉發至 {host}:{port}{extra_hint}")
        except Exception as e:
            self.get_logger().warn(f"⚠️ 初始化 GCS 轉發 Socket 失敗: {e}")
            self.gcs_sock = None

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
                f"🔗 正在連接 {self.board_name} / ArduPilot 飛控 ({self.fcu_url} | 模式: {self.control_mode})..."
            )
            self.mav_conn = mavutil.mavlink_connection(self.device_or_url, baud=self.baud, autoreconnect=True)
            self.get_logger().info("⏳ 等待 ArduPilot MAVLink Heartbeat 心跳包中...")
        except Exception as e:
            self.mav_conn = None
            self.get_logger().error(f"❌ MAVLink 連線初始化失敗: {e}")

    def request_message_streams(self):
        """向 翔大 H7V1 / ArkLab HJ743 請求定頻資料串流 (Stream Rates)，確保上位機即時取得姿態與狀態"""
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
            # 原始感測器資料與 IMU (RAW_SENSORS / EXTRA3)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                self.rate_raw, 1
            )
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA3,
                self.rate_ext, 1
            )
            # RC 與馬達輸出通道 (SERVO_OUTPUT_RAW)
            self.mav_conn.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
                self.rate_rc, 1
            )
            # 同步發送 MAVLink 2 標準 SET_MESSAGE_INTERVAL 指令以確保現代 ArduPilot 4.4+ 韌體正常回傳
            # interval 單位為微秒 (µs)：50Hz -> 20000µs, 20Hz -> 50000µs
            stream_intervals = [
                (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_RAW_IMU', 28), int(1e6 / max(1, self.rate_raw))),
                (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_ATTITUDE', 30), int(1e6 / max(1, self.rate_att))),
                (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_SERVO_OUTPUT_RAW', 36), int(1e6 / max(1, self.rate_rc))),
                (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_LOCAL_POSITION_NED', 32), int(1e6 / max(1, self.rate_pos))),
                (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_VFR_HUD', 74), int(1e6 / max(1, self.rate_ext))),
            ]
            for msg_id, interval_us in stream_intervals:
                try:
                    self.mav_conn.mav.command_long_send(
                        target_sys, target_comp,
                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                        0, msg_id, interval_us, 0, 0, 0, 0, 0
                    )
                except Exception:
                    pass
            self.get_logger().info(
                f"📡 已發送資料串流請求: 姿態={self.rate_att}Hz, IMU={self.rate_raw}Hz, 馬達={self.rate_rc}Hz, 位置={self.rate_pos}Hz, 電量/EKF={self.rate_ext}Hz"
            )
        except Exception as e:
            self.get_logger().warn(f"⚠️ 請求 MAVLink 資料串流時發生異常: {e}")

    def _handle_disconnect(self, reason: str, reset_serial_conn: bool = False):
        """統一處理飛控斷線、重置 EKF3 健康度旗標並支援實體 USB 串口重連"""
        if self.connected:
            self.get_logger().warn(f"⚠️ {reason}")
        self.connected = False
        self.ekf_healthy = False
        self.ekf_nav_ready = False

        ekf_msg = Bool()
        ekf_msg.data = False
        self.ekf_pub.publish(ekf_msg)

        status_msg = String()
        status_msg.data = "DISCONNECTED"
        self.status_pub.publish(status_msg)

        if reset_serial_conn and self.mav_conn is not None:
            try:
                self.mav_conn.close()
            except Exception:
                pass
            self.mav_conn = None

    def connection_watchdog(self):
        """監控心跳逾時、連線健康度與實體串口熱插拔自動重連"""
        if self.mav_conn is None:
            self.connect_mavlink()
            return

        if self.is_serial and not os.path.exists(self.device_or_url):
            self._handle_disconnect(
                f"實體串口 {self.device_or_url} 已拔除或飛控板重啟中，切換回熱插拔待命模式...",
                reset_serial_conn=True,
            )
            return

        if not self.connected:
            return

        time_since_heartbeat = time.time() - self.last_heartbeat_time
        if time_since_heartbeat > 3.0:
            self._handle_disconnect(
                f"與飛控板失去心跳連線 (逾時 {time_since_heartbeat:.1f} 秒)！",
                reset_serial_conn=self.is_serial,
            )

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

        # 電池壓降補償 (Battery Voltage Droop Compensation: 支援 2S ~ 8S LiPo, 6.0V ~ 35.0V)
        if self.battery_comp_enabled and 6.0 <= self.battery_voltage <= 35.0 and self.nominal_voltage > 6.0:
            v_comp = max(0.85, min(1.25, self.nominal_voltage / self.battery_voltage))
            u_norm *= v_comp

        return max(0.0, min(1.0, u_norm))

    def vision_odom_callback(self, msg: Odometry):
        """
        接收室內無 GPS 外部定位 (`/vision_odom`: VIO / Visual SLAM / Motion Capture / 2D-3D LiDAR SLAM)，
        將 ROS 2 ENU 位姿與速度無縫轉換為 ArduPilot NED 座標系，並透過 MAVLink
        `VISION_POSITION_ESTIMATE` 與 `VISION_SPEED_ESTIMATE` 注入翔大 H7V1 內部 EKF3 (`EK3_SRC1_POSXY=6`)。
        """
        if not self.enable_vision_odom or not self.connected or self.mav_conn is None:
            return

        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        roll_enu, pitch_enu, yaw_enu = quaternion_to_euler(q.w, q.x, q.y, q.z)
        x_north, y_east, z_down, roll_ned, pitch_ned, yaw_ned = self.enu_pose_to_ned(
            pos.x, pos.y, pos.z, roll_enu, pitch_enu, yaw_enu
        )

        usec = int(time.time() * 1e6)
        self.mav_conn.mav.vision_position_estimate_send(
            usec, x_north, y_east, z_down, roll_ned, pitch_ned, yaw_ned
        )

        # 若包含有效線速度則同步發送 VISION_SPEED_ESTIMATE
        vx_in = float(msg.twist.twist.linear.x)
        vy_in = float(msg.twist.twist.linear.y)
        vz_in = float(msg.twist.twist.linear.z)
        child_frame = str(msg.child_frame_id).strip().strip('/')
        if child_frame.endswith(('base_link', 'base_footprint')):
            cos_y = math.cos(yaw_enu)
            sin_y = math.sin(yaw_enu)
            vx_enu = vx_in * cos_y - vy_in * sin_y
            vy_enu = vx_in * sin_y + vy_in * cos_y
        else:
            vx_enu = vx_in
            vy_enu = vy_in
        vn_ned = float(vy_enu)
        ve_ned = float(vx_enu)
        vd_ned = float(-vz_in)
        self.mav_conn.mav.vision_speed_estimate_send(usec, vn_ned, ve_ned, vd_ned)

    def rc_override_callback(self, msg: Int32MultiArray):
        """接收 `/ardupilot/rc_override` [ch1..ch8] 並發送 MAVLink RC_CHANNELS_OVERRIDE (供無遙控器桌測)"""
        if not self.enable_rc_override or not self.connected or self.mav_conn is None:
            return
        ch = self.clamp_rc_channels(msg.data)
        self.mav_conn.mav.rc_channels_override_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            *ch
        )

    def sim_gps_callback(self, msg: NavSatFix):
        """接收 `/sim_sensor/gps_fix` 並透過 MAVLink GPS_INPUT 注入實體 H7V1 EKF3"""
        if not self.enable_sim_gps or not self.connected or self.mav_conn is None:
            return
        lat = float(msg.latitude)
        lon = float(msg.longitude)
        alt = float(msg.altitude)
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            return
        now_us = int(time.time() * 1e6)
        gps_sec = max(0.0, time.time() - 315964800.0)  # Unix epoch (1970-01-01) -> GPS epoch (1980-01-06)
        gps_week = int(gps_sec // 604800.0)
        gps_week_ms = int((gps_sec % 604800.0) * 1000.0)
        self.mav_conn.mav.gps_input_send(
            now_us,
            0,  # gps_id
            0,  # ignore_flags: all 3D fields valid
            gps_week_ms,
            gps_week,
            3,  # fix_type: 3D Fix
            int(round(lat * 1e7)),
            int(round(lon * 1e7)),
            alt,
            0.8,  # hdop
            1.0,  # vdop
            0.0, 0.0, 0.0,  # vn, ve, vd
            0.25,  # speed_accuracy
            0.5,   # horiz_accuracy
            0.8,   # vert_accuracy
            12,    # satellites_visible
        )

    def _twin_odom_callback(self, _msg: Odometry):
        """偵測數位孿生正在發布虛擬升力/平移位姿，避免重複覆寫 /tf (odom -> base_link)"""
        self._last_twin_odom_mono = time.monotonic()

    def sim_rangefinder_callback(self, msg: Float64):
        """接收 `/sim_sensor/rangefinder` (m) 並透過 MAVLink DISTANCE_SENSOR (向下) 注入實體 H7V1"""
        if not self.enable_sim_rangefinder or not self.connected or self.mav_conn is None:
            return
        dist_m = float(msg.data)
        if not math.isfinite(dist_m):
            return
        dist_cm = max(5, min(4000, int(round(dist_m * 100.0))))
        now_ms = int(time.monotonic() * 1000.0) & 0xFFFFFFFF
        self.mav_conn.mav.distance_sensor_send(
            now_ms,
            5,      # min_distance cm
            4000,   # max_distance cm
            dist_cm,
            getattr(mavutil.mavlink, 'MAV_DISTANCE_SENSOR_LASER', 0),
            0,      # id
            getattr(mavutil.mavlink, 'MAV_SENSOR_ROTATION_PITCH_270', 25),
            0,      # covariance
        )

    def cmd_vel_callback(self, msg: Twist):
        """
        將上層發布之世界座標系速度 `/cmd_vel` (World ENU: vx=East, vy=North, vz=Up)
        轉為 MAVLink `SET_POSITION_TARGET_LOCAL_NED` (Local NED: vn=North, ve=East, vd=Down)
        供翔大 H7V1 / ArduPilot 內部 400Hz EKF3 與高度/速度控制器直接閉環追蹤。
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

        # 若設定為虛擬 RC 遙控模式，直接將鍵盤 /teleop_cmd 映射為 RC_CHANNELS_OVERRIDE (適用 STABILIZE / ALT_HOLD)
        if self.control_mode == 'rc_override' and self.enable_rc_override:
            ch = self.teleop_to_rc_channels(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
            self.mav_conn.mav.rc_channels_override_send(
                self.mav_conn.target_system,
                self.mav_conn.target_component,
                *ch
            )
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
        """非阻塞輪詢 MAVLink 封包並轉換發布至 ROS 2 話題，並支援地面站 (GCS) UDP 雙向透傳"""
        if self.mav_conn is None:
            return

        # 1. 轉發來自外部 GCS (Mission Planner / QGroundControl) 的下行指令至飛控
        if self.enable_gcs_forward and self.gcs_sock is not None:
            for _ in range(15):
                try:
                    gcs_data, addr = self.gcs_sock.recvfrom(2048)
                    if gcs_data:
                        self.gcs_addr = addr
                        if hasattr(self.mav_conn, 'write'):
                            self.mav_conn.write(gcs_data)
                except BlockingIOError:
                    break
                except Exception:
                    break

        # 2. 輪詢來自飛控板的上行 MAVLink 封包
        while True:
            try:
                msg = self.mav_conn.recv_match(blocking=False)
            except Exception as e:
                self._handle_disconnect(
                    f"MAVLink 串口讀取異常 ({e})，等待熱插拔重連...",
                    reset_serial_conn=self.is_serial,
                )
                break
            if msg is None:
                break

            # 轉發飛控原始 MAVLink 封包至地面站 GCS
            if self.enable_gcs_forward and self.gcs_sock is not None and self.gcs_addr is not None:
                try:
                    raw_buf = msg.get_msgbuf()
                    if raw_buf:
                        self.gcs_sock.sendto(raw_buf, self.gcs_addr)
                        if self.wsl_host_ip and self.gcs_addr[0] in ('127.0.0.1', 'localhost'):
                            self.gcs_sock.sendto(raw_buf, (self.wsl_host_ip, self.gcs_addr[1]))
                except Exception:
                    pass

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
                    if self.ekf_flags != 0:
                        need_horiz = self.ekf_require_horiz or (
                            self.current_mode in ('GUIDED', 'LOITER', 'RTL', 'POSHOLD', 'AUTO')
                        )
                        self.ekf_healthy = self.evaluate_ekf_health(self.ekf_flags, require_horiz=need_horiz)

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
                    f"|EKF_OK:{self.ekf_healthy}|NAV_OK:{self.ekf_nav_ready}"
                    f"|GPS_FIX:{self.gps_fix_type}|SATS:{self.gps_satellites}|BAT:{self.battery_alert_state}"
                )
                self.status_pub.publish(status_msg)

                # 首次連線成功時觸發設定
                if not was_connected:
                    self.get_logger().info(
                        f"✅ 已成功連線至 {self.board_name} / ArduPilot！(System ID: {self.mav_conn.target_system})"
                    )
                    self.request_message_streams()
                    if self.auto_arm:
                        self.arm_and_takeoff(self.takeoff_alt)

            elif mtype == 'LOCAL_POSITION_NED':
                # NED (x=North, y=East, z=Down) -> ENU (x=East, y=North, z=Up)
                self._last_local_pos_time = now_sec
                self.enu_x = float(msg.y)
                self.enu_y = float(msg.x)
                self.enu_z = float(-msg.z)
                self.enu_vx = float(msg.vy)
                self.enu_vy = float(msg.vx)
                self.enu_vz = float(-msg.vz)

            elif mtype == 'VFR_HUD':
                # 當桌面裸板無 GPS / 無外部視覺定位原點時，ArduPilot 不發送 LOCAL_POSITION_NED，
                # 自動回退使用板載 BMP280 氣壓計 / EKF3 垂直高度 (msg.alt) 與爬升率 (msg.climb)
                if (now_sec - self._last_local_pos_time) > 1.0:
                    self.enu_z = float(msg.alt)
                    self.enu_vz = float(msg.climb)

            elif mtype in ('HIGHRES_IMU', 'RAW_IMU', 'SCALED_IMU', 'SCALED_IMU2'):
                # 解析加速度 (m/s^2) 與角速度 (rad/s) 並轉為 ROS 2 FLU (前-左-上) 機體坐標系
                if mtype == 'HIGHRES_IMU':
                    self.imu_ax = float(msg.xacc)
                    self.imu_ay = float(-msg.yacc)
                    self.imu_az = float(-msg.zacc)
                    self.imu_gx = float(msg.xgyro)
                    self.imu_gy = float(-msg.ygyro)
                    self.imu_gz = float(-msg.zgyro)
                else:
                    scale_acc = 9.80665 * 0.001
                    self.imu_ax = float(msg.xacc) * scale_acc
                    self.imu_ay = -float(msg.yacc) * scale_acc
                    self.imu_az = -float(msg.zacc) * scale_acc
                    self.imu_gx = float(msg.xgyro) * 0.001
                    self.imu_gy = -float(msg.ygyro) * 0.001
                    self.imu_gz = -float(msg.zgyro) * 0.001
                self.publish_imu_raw()

            elif mtype == 'ATTITUDE':
                self.roll = float(msg.roll)
                self.pitch = float(-msg.pitch)
                raw_yaw_enu = -float(msg.yaw) + math.pi * 0.5
                self.yaw = math.atan2(math.sin(raw_yaw_enu), math.cos(raw_yaw_enu))
                self.roll_rate = float(msg.rollspeed)
                self.pitch_rate = float(-msg.pitchspeed)
                self.yaw_rate = float(-msg.yawspeed)
                self.publish_odom()
                self.publish_imu()
                self.publish_attitude()

            elif mtype == 'SERVO_OUTPUT_RAW':
                # 翔大 H7V1 實機 M1~M4 馬達 PWM 輸出微秒值 (1000~2000 µs)
                m1 = float(getattr(msg, 'servo1_raw', 1000))
                m2 = float(getattr(msg, 'servo2_raw', 1000))
                m3 = float(getattr(msg, 'servo3_raw', 1000))
                m4 = float(getattr(msg, 'servo4_raw', 1000))
                self.motor_pwms = [m1, m2, m3, m4]
                motor_msg = Float64MultiArray()
                motor_msg.data = [m1, m2, m3, m4]
                self.motor_pub.publish(motor_msg)

            elif mtype in ('ESC_STATUS', 'ESC_TELEMETRY'):
                rpms = list(getattr(msg, 'rpm', []))
                if rpms:
                    self.esc_rpms = [float(r) for r in rpms[:4]]
                    esc_msg = Float64MultiArray()
                    esc_msg.data = self.esc_rpms
                    self.esc_pub.publish(esc_msg)

            elif mtype == 'EKF_STATUS_REPORT':
                self.ekf_flags = int(msg.flags)
                need_horiz = self.ekf_require_horiz or (
                    self.current_mode in ('GUIDED', 'LOITER', 'RTL', 'POSHOLD', 'AUTO')
                )
                self.ekf_healthy = self.evaluate_ekf_health(self.ekf_flags, require_horiz=need_horiz)
                self.ekf_nav_ready = self.evaluate_ekf_health(self.ekf_flags, require_horiz=True)
                if self.ekf_flags != self._last_logged_ekf_flags:
                    self._last_logged_ekf_flags = self.ekf_flags
                    self.get_logger().info(
                        f"🧭 [EKF3 狀態] flags=0x{self.ekf_flags:04x} ({self.describe_ekf_flags(self.ekf_flags)}) "
                        f"| healthy={self.ekf_healthy} | nav_ready={self.ekf_nav_ready}"
                    )
                ekf_msg = Bool()
                ekf_msg.data = self.ekf_healthy
                self.ekf_pub.publish(ekf_msg)

            elif mtype == 'GPS_RAW_INT':
                self.gps_fix_type = int(msg.fix_type)
                self.gps_satellites = int(msg.satellites_visible)

            elif mtype == 'DISTANCE_SENSOR':
                # 下視雷射/超音波測距儀高度 (cm -> m)
                self.rangefinder_dist_m = float(msg.current_distance) / 100.0
                rf_msg = Float64()
                rf_msg.data = self.rangefinder_dist_m
                self.rangefinder_pub.publish(rf_msg)

            elif mtype == 'OPTICAL_FLOW':
                # 光流感測器速度與品質 (供室內無 GPS 定點懸停診斷)
                flow_msg = Twist()
                flow_msg.linear.x = float(getattr(msg, 'flow_comp_m_x', 0.0))
                flow_msg.linear.y = float(-getattr(msg, 'flow_comp_m_y', 0.0))
                flow_msg.linear.z = float(getattr(msg, 'ground_distance', 0.0))
                flow_msg.angular.z = float(getattr(msg, 'quality', 0))
                self.optflow_pub.publish(flow_msg)

            elif mtype == 'SYS_STATUS':
                # 電壓 (mV -> V), 電流 (cA -> A), 剩餘百分比 (過濾 UINT16_MAX = 65535 無效值)
                bat = BatteryState()
                bat.header.stamp = self.get_clock().now().to_msg()
                bat.voltage, bat.current, bat.percentage, bat.present = self.parse_sys_status_battery(
                    msg.voltage_battery, msg.current_battery, msg.battery_remaining
                )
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
        """
        將融合後的狀態以 ROS 2 REP 103 標準格式發布：
        - pose 位於 header.frame_id = 'odom' (World ENU)
        - twist 位於 child_frame_id = 'base_link' (Body FLU)，透過 R_z(-ψ) 將世界系速度轉回機體系，
          消除上層 mission_planner.py 二次旋轉造成的 90°/180° 航向耦合失穩。
        """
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

        vx_body, vy_body, vz_body = self.enu_velocity_to_body_flu(
            self.enu_vx, self.enu_vy, self.enu_vz, self.yaw
        )
        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.linear.y = vy_body
        odom.twist.twist.linear.z = vz_body
        odom.twist.twist.angular.x = self.roll_rate
        odom.twist.twist.angular.y = self.pitch_rate
        odom.twist.twist.angular.z = self.yaw_rate

        self.odom_pub.publish(odom)
        self.sitl_odom_pub.publish(odom)

        if (time.monotonic() - self._last_twin_odom_mono) > 1.0:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now
            tf_msg.header.frame_id = 'odom'
            tf_msg.child_frame_id = 'base_link'
            tf_msg.transform.translation.x = self.enu_x
            tf_msg.transform.translation.y = self.enu_y
            tf_msg.transform.translation.z = self.enu_z
            tf_msg.transform.rotation.w = w
            tf_msg.transform.rotation.x = x
            tf_msg.transform.rotation.y = y
            tf_msg.transform.rotation.z = z
            self.tf_pub.publish(TFMessage(transforms=[tf_msg]))

    def publish_imu_raw(self):
        """發布翔大 H7V1 未融合之原始加速度與角速度話題 /imu/data_raw (50Hz)"""
        imu_msg = Imu()
        now = self.get_clock().now().to_msg()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = 'base_link'
        imu_msg.linear_acceleration.x = self.imu_ax
        imu_msg.linear_acceleration.y = self.imu_ay
        imu_msg.linear_acceleration.z = self.imu_az
        imu_msg.angular_velocity.x = self.imu_gx
        imu_msg.angular_velocity.y = self.imu_gy
        imu_msg.angular_velocity.z = self.imu_gz
        # 原始 IMU 尚未融合姿態，依據 ROS REP 145 設定 orientation_covariance[0] = -1.0
        imu_msg.orientation_covariance[0] = -1.0
        self.imu_raw_pub.publish(imu_msg)

    def publish_imu(self):
        """發布結合 BMI270 加速度計與 EKF3/ATTITUDE 姿態之標準 IMU 話題 /imu/data (50Hz)"""
        imu_msg = Imu()
        now = self.get_clock().now().to_msg()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = 'base_link'
        w, x, y, z = euler_to_quaternion(self.roll, self.pitch, self.yaw)
        imu_msg.orientation.w = w
        imu_msg.orientation.x = x
        imu_msg.orientation.y = y
        imu_msg.orientation.z = z
        imu_msg.angular_velocity.x = self.roll_rate
        imu_msg.angular_velocity.y = self.pitch_rate
        imu_msg.angular_velocity.z = self.yaw_rate
        imu_msg.linear_acceleration.x = self.imu_ax
        imu_msg.linear_acceleration.y = self.imu_ay
        imu_msg.linear_acceleration.z = self.imu_az
        self.imu_pub.publish(imu_msg)

    def publish_attitude(self):
        """發布姿態角度 /ardupilot/attitude (度) 與位姿 /ardupilot/pose"""
        now = self.get_clock().now().to_msg()
        att_msg = Vector3Stamped()
        att_msg.header.stamp = now
        att_msg.header.frame_id = 'base_link'
        att_msg.vector.x = math.degrees(self.roll)
        att_msg.vector.y = math.degrees(self.pitch)
        att_msg.vector.z = math.degrees(self.yaw)
        self.attitude_pub.publish(att_msg)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now
        pose_msg.header.frame_id = 'odom'
        pose_msg.pose.position.x = self.enu_x
        pose_msg.pose.position.y = self.enu_y
        pose_msg.pose.position.z = self.enu_z
        w, x, y, z = euler_to_quaternion(self.roll, self.pitch, self.yaw)
        pose_msg.pose.orientation.w = w
        pose_msg.pose.orientation.x = x
        pose_msg.pose.orientation.y = y
        pose_msg.pose.orientation.z = z
        self.pose_pub.publish(pose_msg)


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

