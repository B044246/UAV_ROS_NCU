#!/usr/bin/env python3
"""
Gazebo 物理模擬 <-> ArduPilot Mission Planner / QGroundControl MAVLink 2 雙向橋接節點 (sim_mavlink_gcs_bridge)

功能說明：
1. 讓官方 ArduPilot Mission Planner (Windows 地面站軟體) 與 QGroundControl 可透過 UDP 14550
   直接連線至本專案的 Gazebo Harmonic + ROS 2 200Hz 模擬堆疊 (sim.launch.py)。
2. 上行遙測 (ROS 2 -> MAVLink 2 UDP)：
   - `/odom` -> `ATTITUDE`, `LOCAL_POSITION_NED`, `GLOBAL_POSITION_INT`, `GPS_RAW_INT`, `VFR_HUD`, `HOME_POSITION`
   - `/drone/flight_state` & `/ardupilot/armed_state` -> `HEARTBEAT` (標準 ArduCopter 飛行模式映射與解鎖狀態)
   - `/velocity_controller/commands` -> `SERVO_OUTPUT_RAW` (4 軸馬達 PWM 1000~2000 µs)
   - `/drone/nav_metrics` -> `MISSION_CURRENT`
   - `SYS_STATUS`, `BATTERY_STATUS`, `EKF_STATUS_REPORT`, `AUTOPILOT_VERSION`, `PARAM_VALUE`
3. 下行指令 (Mission Planner GCS -> ROS 2)：
   - `SET_MODE` / `MAV_CMD_DO_SET_MODE` -> 切換 `AUTO` (PATROL) / `RTL` (RTH) / `LAND` (LANDING) / `GUIDED` (HOVER)
   - `MAV_CMD_COMPONENT_ARM_DISARM` -> `/ardupilot/cmd_arm`
   - `MAV_CMD_NAV_TAKEOFF` / `MAV_CMD_NAV_RETURN_TO_LAUNCH` / `MAV_CMD_NAV_LAND` / `MAV_CMD_MISSION_START`
   - `SET_POSITION_TARGET_GLOBAL_INT` / `SET_POSITION_TARGET_LOCAL_NED` (Mission Planner 地圖右鍵 "Fly To Here") -> `/drone/goto_pose`
   - `MISSION_COUNT` / `MISSION_ITEM_INT` (Mission Planner PLAN 頁籤 Read/Write WPs) <-> `/drone/patrol_waypoints`
   - `PARAM_REQUEST_LIST` / `PARAM_SET` -> 即時讀寫與同步 `ardupilot_flight_controller` PID / 懸停推力參數
"""

import math
import os
import socket
import struct
import time

os.environ.setdefault('MAVLINK20', '1')

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter as RclParameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray, String

try:
    from pymavlink import mavutil
    HAS_PYMAVLINK = True
except ImportError:
    HAS_PYMAVLINK = False


R_EARTH_M = 6378137.0

COPTER_MODE_STABILIZE = 0
COPTER_MODE_ALT_HOLD = 2
COPTER_MODE_AUTO = 3
COPTER_MODE_GUIDED = 4
COPTER_MODE_LOITER = 5
COPTER_MODE_RTL = 6
COPTER_MODE_LAND = 9
COPTER_MODE_POSHOLD = 16

FSM_TO_COPTER_MODE = {
    'STANDBY': COPTER_MODE_STABILIZE,
    'TAKEOFF': COPTER_MODE_GUIDED,
    'HOVER': COPTER_MODE_GUIDED,
    'MANUAL': COPTER_MODE_GUIDED,
    'PATROL': COPTER_MODE_AUTO,
    'RTH': COPTER_MODE_RTL,
    'LANDING': COPTER_MODE_LAND,
    'EMERGENCY': COPTER_MODE_LAND,
}


class _MavOutBuffer:
    """輕量級 MAVLink 序列化記憶體緩衝區，避免每次送出都配置檔案描述符"""
    def __init__(self):
        self.buf = bytearray()

    def write(self, data: bytes):
        self.buf.extend(data)

    def drain(self) -> bytes:
        out = bytes(self.buf)
        self.buf.clear()
        return out


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_euler_enu(w: float, x: float, y: float, z: float):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi * 0.5, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class SimMavlinkGcsBridge(Node):
    def __init__(self):
        super().__init__('sim_mavlink_gcs_bridge')

        self.declare_parameter('enable_gcs_forward', True)
        self.declare_parameter('gcs_url', '127.0.0.1:14550')
        self.declare_parameter('listen_port', 0)
        self.declare_parameter('sysid', 1)
        self.declare_parameter('compid', 1)
        self.declare_parameter('home_lat', 24.9678)     # 國立中央大學 (NCU) 預設模擬座標
        self.declare_parameter('home_lon', 121.1953)
        self.declare_parameter('home_alt_m', 140.0)
        self.declare_parameter('battery_cells', 3)
        self.declare_parameter('nominal_hover_thrust', 2.16)
        self.declare_parameter('max_motor_thrust', 3.0)

        self.enable_gcs_forward = bool(self.get_parameter('enable_gcs_forward').value)
        self.gcs_url = str(self.get_parameter('gcs_url').value).strip()
        self.listen_port = int(self.get_parameter('listen_port').value)
        self.sysid = int(self.get_parameter('sysid').value)
        self.compid = int(self.get_parameter('compid').value)
        self.home_lat = float(self.get_parameter('home_lat').value)
        self.home_lon = float(self.get_parameter('home_lon').value)
        self.home_alt_m = float(self.get_parameter('home_alt_m').value)
        self.battery_cells = max(2, min(8, int(self.get_parameter('battery_cells').value)))
        self.nominal_hover_thrust = max(0.5, float(self.get_parameter('nominal_hover_thrust').value))
        self.max_motor_thrust = max(0.5, float(self.get_parameter('max_motor_thrust').value))

        # 狀態變數 (World ENU)
        self.boot_time = time.monotonic()
        self.has_odom = False
        self.enu_x = 0.0
        self.enu_y = 0.0
        self.enu_z = 0.0
        self.enu_vx = 0.0
        self.enu_vy = 0.0
        self.enu_vz = 0.0
        self.roll_enu = 0.0
        self.pitch_enu = 0.0
        self.yaw_enu = 0.0
        self.wx_flu = 0.0
        self.wy_flu = 0.0
        self.wz_flu = 0.0

        self.fsm_state = 'STANDBY'
        self.is_armed = True
        self.motor_thrusts = [0.0, 0.0, 0.0, 0.0]
        self.wp_idx = 0
        self.manual_mode_override = None

        # 預設巡航航點 (與 mission_planner.py 一致)
        self.patrol_waypoints_enu = [
            (2.5, 2.5, 2.0),
            (-2.5, 2.5, 2.5),
            (-2.5, -2.5, 2.0),
            (2.5, -2.5, 2.5),
            (0.0, 0.0, 2.0),
        ]
        # Mission Upload 狀態機 (Mission Planner Write WPs)
        self._upload_expected_count = 0
        self._upload_items = {}
        self._upload_target_sys = 255
        self._upload_target_comp = 190

        # 參數表 (對應 180mm 試驗機 + SDMODELH7V1 + ArduCopter 關鍵參數)
        self._params = self._build_default_params()
        self._param_names = list(self._params.keys())
        self._param_stream_idx = None
        self._param_stream_pending_until = None
        self._fc_params_synced = False
        self._fc_get_inflight = False
        self._fc_sync_names = [
            'ATC_ANG_RLL_P', 'ATC_ANG_PIT_P', 'ATC_ANG_YAW_P',
            'ATC_ACCEL_R_MAX', 'ATC_ACCEL_P_MAX', 'ATC_ACCEL_Y_MAX',
            'ATC_RAT_RLL_P', 'ATC_RAT_RLL_I', 'ATC_RAT_RLL_D', 'ATC_RAT_RLL_IMAX', 'ATC_RAT_RLL_FLTD', 'ATC_RAT_RLL_AFF',
            'ATC_RAT_PIT_P', 'ATC_RAT_PIT_I', 'ATC_RAT_PIT_D', 'ATC_RAT_PIT_IMAX', 'ATC_RAT_PIT_FLTD', 'ATC_RAT_PIT_AFF',
            'ATC_RAT_YAW_P', 'ATC_RAT_YAW_I', 'ATC_RAT_YAW_D', 'ATC_RAT_YAW_IMAX', 'ATC_RAT_YAW_FLTE',
            'MOT_THST_HOVER', 'MOT_SPIN_MIN', 'MOT_SPIN_ARM',
        ]

        # ROS 2 訂閱者
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.fsm_sub = self.create_subscription(String, '/drone/flight_state', self.fsm_callback, 10)
        self.armed_sub = self.create_subscription(Bool, '/ardupilot/armed_state', self.armed_callback, 10)
        self.motor_sub = self.create_subscription(
            Float64MultiArray, '/velocity_controller/commands', self.motor_callback, 10
        )
        self.nav_sub = self.create_subscription(
            Float64MultiArray, '/drone/nav_metrics', self.nav_callback, 10
        )

        # ROS 2 發布者 (Mission Planner 下行控制 -> Gazebo 模擬堆疊)
        self.teleop_pub = self.create_publisher(Twist, '/teleop_cmd', 10)
        self.arm_pub = self.create_publisher(Bool, '/ardupilot/cmd_arm', 10)
        self.goto_pub = self.create_publisher(PoseStamped, '/drone/goto_pose', 10)
        self.waypoints_pub = self.create_publisher(Float64MultiArray, '/drone/patrol_waypoints', 10)

        # 動態參數同步客戶端 (讓 Mission Planner 讀寫 PID / 圍欄參數並即時同步 C++ 200Hz 飛控與 MissionPlanner)
        self.fc_param_client = self.create_client(
            SetParameters, '/ardupilot_flight_controller/set_parameters'
        )
        self.fc_get_param_client = self.create_client(
            GetParameters, '/ardupilot_flight_controller/get_parameters'
        )
        self.mission_param_client = self.create_client(
            SetParameters, '/mission_planner/set_parameters'
        )

        # UDP Socket 與 MAVLink 編解碼器
        self.gcs_sock = None
        self.gcs_addr = None
        self.wsl_host_ip = None
        self.learned_gcs_addrs = set()
        self._startup_banner_sent = False

        if not HAS_PYMAVLINK:
            self.get_logger().error(
                '❌ 系統缺少 pymavlink，無法啟動 Gazebo Mission Planner GCS 橋接！請執行 `pip install pymavlink`。'
            )
            return

        self._tx_buf = _MavOutBuffer()
        self.mav = mavutil.mavlink.MAVLink(self._tx_buf, srcSystem=self.sysid, srcComponent=self.compid)
        self.mav.robust_parsing = True
        self._rx_mav = mavutil.mavlink.MAVLink(None)
        self._rx_mav.robust_parsing = True

        if self.enable_gcs_forward:
            self._init_udp_socket()

        # 20Hz 主循環 (50ms): 收包處理 + 高頻遙測推流 + 參數分批下發
        self._tick = 0
        self.timer = self.create_timer(0.05, self.loop_step)

    def _build_default_params(self):
        return {
            'SYSID_THISMAV': float(self.sysid),
            'FRAME_CLASS': 1.0,
            'FRAME_TYPE': 12.0,
            'ATC_ANG_RLL_P': 5.5,
            'ATC_ANG_PIT_P': 5.5,
            'ATC_ANG_YAW_P': 4.5,
            'ATC_ACCEL_R_MAX': 25.0,
            'ATC_ACCEL_P_MAX': 25.0,
            'ATC_ACCEL_Y_MAX': 8.0,
            'ATC_RAT_RLL_P': 0.38,
            'ATC_RAT_RLL_I': 0.12,
            'ATC_RAT_RLL_D': 0.010,
            'ATC_RAT_RLL_IMAX': 0.30,
            'ATC_RAT_RLL_FLTD': 25.0,
            'ATC_RAT_RLL_AFF': 0.005,
            'ATC_RAT_PIT_P': 0.38,
            'ATC_RAT_PIT_I': 0.12,
            'ATC_RAT_PIT_D': 0.010,
            'ATC_RAT_PIT_IMAX': 0.30,
            'ATC_RAT_PIT_FLTD': 25.0,
            'ATC_RAT_PIT_AFF': 0.005,
            'ATC_RAT_YAW_P': 0.55,
            'ATC_RAT_YAW_I': 0.06,
            'ATC_RAT_YAW_D': 0.0,
            'ATC_RAT_YAW_IMAX': 0.20,
            'ATC_RAT_YAW_FLTE': 5.0,
            'MOT_THST_HOVER': float(self.nominal_hover_thrust),
            'MOT_SPIN_MIN': 0.04,
            'MOT_SPIN_ARM': 0.02,
            'MOT_PWM_TYPE': 6.0,
            'SERIAL0_PROTOCOL': 2.0,
            'SERIAL1_PROTOCOL': 2.0,
            'SERIAL1_BAUD': 921.0,
            'BATT_MONITOR': 4.0,
            'BATT_VOLT_PIN': 10.0,
            'BATT_CURR_PIN': 11.0,
            'BATT_VOLT_MULT': 10.1,
            'WPNAV_SPEED': 120.0,
            'RTL_ALT': 200.0,
            'FENCE_ENABLE': 1.0,
            'FENCE_RADIUS': 4.0,
            'FENCE_ALT_MAX': 6.0,
        }

    @staticmethod
    def _detect_wsl_host_ip():
        # 優先讀取 /proc/net/route 預設閘道 (在 WSL2 NAT + dnsTunneling 下仍能準確取得 Windows 宿主機 IP)
        if os.path.exists('/proc/net/route'):
            try:
                with open('/proc/net/route', 'r', encoding='utf-8') as rf:
                    for line in rf.readlines()[1:]:
                        fields = line.strip().split()
                        if len(fields) >= 3 and fields[1] == '00000000':
                            gw_hex = fields[2]
                            if len(gw_hex) == 8:
                                gw_ip = socket.inet_ntoa(struct.pack('<L', int(gw_hex, 16)))
                                if gw_ip and not gw_ip.startswith('127.') and gw_ip != '0.0.0.0':
                                    return gw_ip
            except Exception:
                pass
        if os.path.exists('/etc/resolv.conf'):
            try:
                with open('/etc/resolv.conf', 'r', encoding='utf-8') as rf:
                    for line in rf:
                        if line.strip().startswith('nameserver'):
                            cand = line.strip().split()[1]
                            if cand and not cand.startswith('127.') and cand != '10.255.255.254':
                                return cand
                            break
            except Exception:
                pass
        return None

    def _init_udp_socket(self):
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

            if host in ('127.0.0.1', 'localhost', '0.0.0.0'):
                self.wsl_host_ip = self._detect_wsl_host_ip()

            self.gcs_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.gcs_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                self.gcs_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            except Exception:
                pass
            self.gcs_sock.bind(('0.0.0.0', self.listen_port))
            self.gcs_sock.setblocking(False)
            extra = f' (WSL2 Windows 宿主機 IP: {self.wsl_host_ip})' if self.wsl_host_ip else ''
            self.get_logger().info(
                f'📡 [Gazebo GCS Bridge] 已啟動 Mission Planner MAVLink 2 UDP 橋接 -> {host}:{port}{extra}'
            )
        except Exception as e:
            self.get_logger().warn(f'⚠️ 初始化 Gazebo GCS UDP Socket 失敗: {e}')
            self.gcs_sock = None

    def enu_to_gps(self, x_east: float, y_north: float, z_up: float):
        """ROS 2 World ENU (m) -> WGS84 GPS (deg, deg, m_amsl)"""
        lat = self.home_lat + math.degrees(float(y_north) / R_EARTH_M)
        cos_lat = max(0.1, math.cos(math.radians(self.home_lat)))
        lon = self.home_lon + math.degrees(float(x_east) / (R_EARTH_M * cos_lat))
        alt_amsl = self.home_alt_m + float(z_up)
        return lat, lon, alt_amsl

    def gps_to_enu(self, lat_deg: float, lon_deg: float, alt_rel_m: float):
        """WGS84 GPS (deg, deg, rel_m) -> ROS 2 World ENU (m)"""
        y_north = math.radians(float(lat_deg) - self.home_lat) * R_EARTH_M
        cos_lat = max(0.1, math.cos(math.radians(self.home_lat)))
        x_east = math.radians(float(lon_deg) - self.home_lon) * R_EARTH_M * cos_lat
        z_up = float(alt_rel_m)
        return x_east, y_north, z_up

    def odom_callback(self, msg: Odometry):
        self.has_odom = True
        pos = msg.pose.pose.position
        self.enu_x = float(pos.x)
        self.enu_y = float(pos.y)
        self.enu_z = float(pos.z)

        q = msg.pose.pose.orientation
        self.roll_enu, self.pitch_enu, self.yaw_enu = quaternion_to_euler_enu(q.w, q.x, q.y, q.z)

        # /odom twist 為 base_link FLU 機體速度，透過 R_z(+ψ) 還原為世界 ENU 速度
        vx_b = float(msg.twist.twist.linear.x)
        vy_b = float(msg.twist.twist.linear.y)
        vz_b = float(msg.twist.twist.linear.z)
        cy = math.cos(self.yaw_enu)
        sy = math.sin(self.yaw_enu)
        self.enu_vx = vx_b * cy - vy_b * sy
        self.enu_vy = vx_b * sy + vy_b * cy
        self.enu_vz = vz_b

        ang = msg.twist.twist.angular
        self.wx_flu = float(ang.x)
        self.wy_flu = float(ang.y)
        self.wz_flu = float(ang.z)

    def fsm_callback(self, msg: String):
        new_fsm = str(msg.data).strip().upper()
        if new_fsm != self.fsm_state:
            self.fsm_state = new_fsm
            if new_fsm in ('PATROL', 'RTH', 'LANDING', 'EMERGENCY', 'TAKEOFF'):
                self.manual_mode_override = None

    def armed_callback(self, msg: Bool):
        self.is_armed = bool(msg.data)

    def motor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.motor_thrusts = [float(v) for v in msg.data[:4]]

    def nav_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 1:
            self.wp_idx = int(round(msg.data[0]))

    def _current_copter_mode(self) -> int:
        if self.manual_mode_override is not None and self.fsm_state == 'HOVER':
            return self.manual_mode_override
        return FSM_TO_COPTER_MODE.get(self.fsm_state, COPTER_MODE_GUIDED)

    def _flush_tx(self):
        data = self._tx_buf.drain()
        if not data or self.gcs_sock is None:
            return
        targets = set()
        if self.gcs_addr is not None:
            targets.add(self.gcs_addr)
            if self.wsl_host_ip and self.gcs_addr[0] in ('127.0.0.1', 'localhost'):
                targets.add((self.wsl_host_ip, self.gcs_addr[1]))
        targets.update(self.learned_gcs_addrs)
        for addr in targets:
            try:
                self.gcs_sock.sendto(data, addr)
            except (BlockingIOError, ConnectionRefusedError, OSError):
                pass

    def _send_statustext(self, text: str, severity: int = 6):
        if not HAS_PYMAVLINK:
            return
        raw = text.encode('utf-8', errors='ignore')[:50]
        self.mav.statustext_send(severity, raw)

    def _send_autopilot_version(self):
        caps = (
            mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_COMMAND_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MAVLINK2
        )
        sw_ver = (4 << 24) | (5 << 16) | (7 << 8) | 255  # ArduCopter 4.5.7
        self.mav.autopilot_version_send(
            caps, sw_ver, 0, 0, 0,
            [0] * 8, [0] * 8, [0] * 8,
            0x1209, 0x5740, 0
        )

    def _send_param_index(self, idx: int):
        if 0 <= idx < len(self._param_names):
            name = self._param_names[idx]
            val = float(self._params[name])
            self.mav.param_value_send(
                name.encode('ascii')[:16],
                val,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                len(self._param_names),
                idx,
            )

    def _request_fc_params(self, start_stream_after: bool = False):
        if self.fc_get_param_client.service_is_ready() and not self._fc_get_inflight:
            self._fc_get_inflight = True
            req = GetParameters.Request()
            req.names = list(self._fc_sync_names)
            fut = self.fc_get_param_client.call_async(req)
            fut.add_done_callback(lambda f: self._on_fc_params_fetched(f, start_stream_after))
            if start_stream_after:
                self._param_stream_pending_until = time.monotonic() + 0.25
        elif start_stream_after:
            self._param_stream_idx = 0

    def _on_fc_params_fetched(self, fut, start_stream_after: bool = False):
        self._fc_get_inflight = False
        try:
            res = fut.result()
            if res and len(res.values) == len(self._fc_sync_names):
                for name, pval in zip(self._fc_sync_names, res.values):
                    if pval.type == ParameterType.PARAMETER_DOUBLE:
                        self._params[name] = float(pval.double_value)
                    elif pval.type == ParameterType.PARAMETER_INTEGER:
                        self._params[name] = float(pval.integer_value)
                self._fc_params_synced = True
        except Exception:
            pass
        if start_stream_after and self._param_stream_idx is None:
            self._param_stream_idx = 0
            self._param_stream_pending_until = None

    def _forward_fc_param(self, param_name: str, param_value: float):
        """若為 C++ 飛控或 MissionPlanner 支援之參數，非同步更新對應 ROS 2 節點"""
        fc_supported = set(self._fc_sync_names)
        if param_name in fc_supported and self.fc_param_client.service_is_ready():
            req = SetParameters.Request()
            p = RclParameter()
            p.name = param_name
            p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(param_value))
            req.parameters = [p]
            self.fc_param_client.call_async(req)
            return

        mission_param_map = {
            'FENCE_RADIUS': 'fence_radius',
            'FENCE_ALT_MAX': 'fence_alt_max',
        }
        if param_name in mission_param_map and self.mission_param_client.service_is_ready():
            req = SetParameters.Request()
            p = RclParameter()
            p.name = mission_param_map[param_name]
            p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(param_value))
            req.parameters = [p]
            self.mission_param_client.call_async(req)

    def _apply_copter_mode(self, mode_id: int):
        cmd = Twist()
        if mode_id == COPTER_MODE_RTL:
            self.manual_mode_override = None
            cmd.angular.y = 2.0
            self.teleop_pub.publish(cmd)
            self._send_statustext('Mode -> RTL (Return To Home)')
        elif mode_id == COPTER_MODE_LAND:
            self.manual_mode_override = None
            cmd.angular.y = -2.0
            self.teleop_pub.publish(cmd)
            self._send_statustext('Mode -> LAND (Vertical Landing)')
        elif mode_id == COPTER_MODE_AUTO:
            self.manual_mode_override = None
            cmd.angular.y = 1.0
            self.teleop_pub.publish(cmd)
            self._send_statustext('Mode -> AUTO (L1 Waypoint Patrol)')
        elif mode_id in (COPTER_MODE_GUIDED, COPTER_MODE_LOITER, COPTER_MODE_POSHOLD, COPTER_MODE_ALT_HOLD, COPTER_MODE_STABILIZE):
            self.manual_mode_override = mode_id
            cmd.angular.y = 0.0
            self.teleop_pub.publish(cmd)
            mode_name = mavutil.mode_mapping_acm.get(mode_id, f'MODE_{mode_id}')
            self._send_statustext(f'Mode -> {mode_name}')
        else:
            return False
        return True

    def _publish_goto_enu(self, x_enu: float, y_enu: float, z_enu: float):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = float(x_enu)
        pose.pose.position.y = float(y_enu)
        pose.pose.position.z = float(z_enu)
        pose.pose.orientation.w = 1.0
        self.goto_pub.publish(pose)

    def _get_mission_items_count(self) -> int:
        # seq 0 為 Home，seq 1..N 為 patrol_waypoints_enu
        return 1 + len(self.patrol_waypoints_enu)

    def _send_mission_item(self, seq: int, target_sys: int, target_comp: int, use_int: bool = True):
        total = self._get_mission_items_count()
        if seq < 0 or seq >= total:
            self.mav.mission_ack_send(
                target_sys, target_comp, mavutil.mavlink.MAV_MISSION_INVALID_SEQUENCE, 0
            )
            return
        if seq == 0:
            lat, lon, alt_amsl = self.enu_to_gps(0.0, 0.0, 0.0)
            alt_val = float(alt_amsl)
            frame = mavutil.mavlink.MAV_FRAME_GLOBAL
        else:
            wx, wy, wz = self.patrol_waypoints_enu[seq - 1]
            lat, lon, _ = self.enu_to_gps(wx, wy, wz)
            alt_val = float(wz)
            frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
        if use_int:
            self.mav.mission_item_int_send(
                target_sys, target_comp, seq,
                frame,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                1 if seq == 0 else 0,
                1,
                0.0, 0.0, 0.0, 0.0,
                int(round(lat * 1e7)),
                int(round(lon * 1e7)),
                alt_val,
                0,
            )
        else:
            self.mav.mission_item_send(
                target_sys, target_comp, seq,
                frame,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                1 if seq == 0 else 0,
                1,
                0.0, 0.0, 0.0, 0.0,
                float(lat),
                float(lon),
                alt_val,
                0,
            )

    def handle_incoming_mavlink(self, msg):
        mtype = msg.get_type()
        if mtype == 'BAD_DATA':
            return

        src_sys = getattr(msg, 'get_srcSystem', lambda: 255)()
        src_comp = getattr(msg, 'get_srcComponent', lambda: 190)()

        if mtype == 'SET_MODE':
            ok = self._apply_copter_mode(int(msg.custom_mode))
            self.mav.command_ack_send(
                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                mavutil.mavlink.MAV_RESULT_ACCEPTED if ok else mavutil.mavlink.MAV_RESULT_UNSUPPORTED,
            )

        elif mtype == 'COMMAND_LONG':
            cmd_id = int(msg.command)
            result = mavutil.mavlink.MAV_RESULT_ACCEPTED

            if cmd_id == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                self._send_autopilot_version()
            elif cmd_id == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                req_msg_id = int(round(msg.param1))
                if req_msg_id == mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                    self._send_autopilot_version()
                elif req_msg_id == mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION:
                    self._send_home_position()
            elif cmd_id == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                if not self._apply_copter_mode(int(round(msg.param2))):
                    result = mavutil.mavlink.MAV_RESULT_UNSUPPORTED
            elif cmd_id == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                arm = bool(round(msg.param1) == 1)
                arm_msg = Bool()
                arm_msg.data = arm
                self.arm_pub.publish(arm_msg)
                self._send_statustext('Armed via GCS' if arm else 'Disarmed via GCS', severity=4)
            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                max_alt = max(1.0, float(self._params.get('FENCE_ALT_MAX', 6.0)) - 0.1)
                alt = max(0.5, min(max_alt, float(msg.param7) if msg.param7 > 0.1 else 2.0))
                arm_msg = Bool()
                arm_msg.data = True
                self.arm_pub.publish(arm_msg)
                self.manual_mode_override = COPTER_MODE_GUIDED
                self._publish_goto_enu(self.enu_x, self.enu_y, alt)
                self._send_statustext(f'Takeoff target set to {alt:.1f}m')
            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                self._apply_copter_mode(COPTER_MODE_RTL)
            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_LAND:
                self._apply_copter_mode(COPTER_MODE_LAND)
            elif cmd_id == mavutil.mavlink.MAV_CMD_MISSION_START:
                self._apply_copter_mode(COPTER_MODE_AUTO)
            elif cmd_id == mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
                result = mavutil.mavlink.MAV_RESULT_ACCEPTED
            elif cmd_id == getattr(mavutil.mavlink, 'MAV_CMD_GET_HOME_POSITION', 410):
                self._send_home_position()

            self.mav.command_ack_send(cmd_id, result)

        elif mtype == 'COMMAND_INT':
            cmd_id = int(msg.command)
            if cmd_id == getattr(mavutil.mavlink, 'MAV_CMD_DO_REPOSITION', 192):
                frame = int(getattr(msg, 'frame', mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT))
                raw_z = float(msg.z)
                if frame in (mavutil.mavlink.MAV_FRAME_GLOBAL, getattr(mavutil.mavlink, 'MAV_FRAME_GLOBAL_INT', 5)):
                    alt = raw_z - self.home_alt_m
                else:
                    alt = raw_z
                alt = alt if alt > 0.2 else max(1.0, self.enu_z)
                if int(msg.x) == 0 and int(msg.y) == 0:
                    gx, gy, gz = self.enu_x, self.enu_y, alt
                else:
                    gx, gy, gz = self.gps_to_enu(float(msg.x) * 1e-7, float(msg.y) * 1e-7, alt)
                self.manual_mode_override = COPTER_MODE_GUIDED
                self._publish_goto_enu(gx, gy, gz)
                self._send_statustext(f'Guided Goto ENU=({gx:.1f}, {gy:.1f}, {gz:.1f})')
            self.mav.command_ack_send(cmd_id, mavutil.mavlink.MAV_RESULT_ACCEPTED)

        elif mtype == 'SET_POSITION_TARGET_GLOBAL_INT':
            mask = int(getattr(msg, 'type_mask', 0))
            frame = int(getattr(msg, 'coordinate_frame', mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT))
            pos_xy_ignored = ((mask & 0x03) == 0x03) or (int(msg.lat_int) == 0 and int(msg.lon_int) == 0)
            pos_z_ignored = bool(mask & 0x04)

            if pos_z_ignored:
                alt = max(1.0, self.enu_z)
            else:
                raw_alt = float(msg.alt)
                if frame in (mavutil.mavlink.MAV_FRAME_GLOBAL, getattr(mavutil.mavlink, 'MAV_FRAME_GLOBAL_INT', 5)):
                    raw_alt -= self.home_alt_m
                alt = raw_alt if raw_alt > 0.2 else max(1.0, self.enu_z)

            if pos_xy_ignored:
                gx, gy, gz = self.enu_x, self.enu_y, alt
            else:
                gx, gy, gz = self.gps_to_enu(float(msg.lat_int) * 1e-7, float(msg.lon_int) * 1e-7, alt)

            if not pos_xy_ignored or not pos_z_ignored:
                self.manual_mode_override = COPTER_MODE_GUIDED
                self._publish_goto_enu(gx, gy, gz)
                self._send_statustext(f'Guided Fly-To ENU=({gx:.1f}, {gy:.1f}, {gz:.1f})')

        elif mtype == 'SET_POSITION_TARGET_LOCAL_NED':
            mask = int(getattr(msg, 'type_mask', 0))
            frame = int(getattr(msg, 'coordinate_frame', mavutil.mavlink.MAV_FRAME_LOCAL_NED))
            pos_ignored = (mask & 0x07) == 0x07
            vel_ignored = (mask & 0x38) == 0x38
            if pos_ignored and not vel_ignored:
                # 速度控制封包 (透過 /teleop_cmd 機體速度向量驅動 MANUAL)
                vx_n = 0.0 if (mask & 0x08) else float(msg.vx)
                vy_e = 0.0 if (mask & 0x10) else float(msg.vy)
                if frame in (
                    getattr(mavutil.mavlink, 'MAV_FRAME_BODY_NED', 8),
                    getattr(mavutil.mavlink, 'MAV_FRAME_BODY_OFFSET_NED', 9),
                ):
                    vx_b, vy_b = vx_n, -vy_e
                else:
                    # NED (North, East) -> ENU (East, North) -> Body FLU via R_z(-yaw_enu)
                    vx_enu, vy_enu = vy_e, vx_n
                    cy, sy = math.cos(self.yaw_enu), math.sin(self.yaw_enu)
                    vx_b = vx_enu * cy + vy_enu * sy
                    vy_b = -vx_enu * sy + vy_enu * cy
                cmd = Twist()
                cmd.linear.x = float(vx_b)
                cmd.linear.y = float(vy_b)
                cmd.angular.y = 0.0
                self.teleop_pub.publish(cmd)
            elif not pos_ignored:
                # Local NED -> ENU: x_enu = y_east, y_enu = x_north, z_enu = -z_down
                if frame == getattr(mavutil.mavlink, 'MAV_FRAME_LOCAL_OFFSET_NED', 7):
                    gx = self.enu_x + (0.0 if (mask & 0x02) else float(msg.y))
                    gy = self.enu_y + (0.0 if (mask & 0x01) else float(msg.x))
                    gz = self.enu_z + (0.0 if (mask & 0x04) else float(-msg.z))
                else:
                    gx = self.enu_x if (mask & 0x02) else float(msg.y)
                    gy = self.enu_y if (mask & 0x01) else float(msg.x)
                    gz = max(1.0, self.enu_z) if (mask & 0x04 or msg.z >= -0.1) else float(-msg.z)
                self._publish_goto_enu(gx, gy, gz)

        elif mtype == 'PARAM_REQUEST_LIST':
            self._request_fc_params(start_stream_after=True)

        elif mtype == 'PARAM_REQUEST_READ':
            p_idx = int(msg.param_index)
            if p_idx >= 0:
                self._send_param_index(p_idx)
            else:
                raw_id = msg.param_id
                if isinstance(raw_id, bytes):
                    pname = raw_id.split(b'\x00', 1)[0].decode('ascii', errors='ignore')
                else:
                    pname = str(raw_id).rstrip('\x00')
                if pname in self._params:
                    self._send_param_index(self._param_names.index(pname))

        elif mtype == 'PARAM_SET':
            raw_id = msg.param_id
            if isinstance(raw_id, bytes):
                pname = raw_id.split(b'\x00', 1)[0].decode('ascii', errors='ignore')
            else:
                pname = str(raw_id).rstrip('\x00')
            if pname in self._params:
                pval = float(msg.param_value)
                if math.isfinite(pval):
                    self._params[pname] = pval
                    self._send_param_index(self._param_names.index(pname))
                    self._forward_fc_param(pname, pval)
                    self._send_statustext(f'Param {pname}={pval:.4g}')

        elif mtype == 'MISSION_REQUEST_LIST':
            mtype_req = int(getattr(msg, 'mission_type', 0))
            cnt = self._get_mission_items_count() if mtype_req == 0 else 0
            self.mav.mission_count_send(src_sys, src_comp, cnt, mtype_req)

        elif mtype in ('MISSION_REQUEST', 'MISSION_REQUEST_INT'):
            mtype_req = int(getattr(msg, 'mission_type', 0))
            if mtype_req != 0:
                self.mav.mission_ack_send(src_sys, src_comp, mavutil.mavlink.MAV_MISSION_UNSUPPORTED, mtype_req)
                return
            self._send_mission_item(int(msg.seq), src_sys, src_comp, use_int=(mtype == 'MISSION_REQUEST_INT'))

        elif mtype == 'MISSION_CLEAR_ALL':
            mtype_req = int(getattr(msg, 'mission_type', 0))
            if mtype_req == 0:
                self.patrol_waypoints_enu = [(0.0, 0.0, 2.0)]
                wp_msg = Float64MultiArray()
                wp_msg.data = [0.0, 0.0, 2.0]
                self.waypoints_pub.publish(wp_msg)
            self.mav.mission_ack_send(src_sys, src_comp, mavutil.mavlink.MAV_MISSION_ACCEPTED, mtype_req)

        elif mtype == 'MISSION_COUNT':
            mtype_req = int(getattr(msg, 'mission_type', 0))
            cnt = int(msg.count)
            if mtype_req != 0:
                ack_res = (
                    mavutil.mavlink.MAV_MISSION_ACCEPTED
                    if cnt <= 0
                    else mavutil.mavlink.MAV_MISSION_UNSUPPORTED
                )
                self.mav.mission_ack_send(src_sys, src_comp, ack_res, mtype_req)
                return
            self._upload_target_sys = src_sys
            self._upload_target_comp = src_comp
            self._upload_items = {}
            if cnt <= 0:
                self._upload_expected_count = 0
                self.mav.mission_ack_send(src_sys, src_comp, mavutil.mavlink.MAV_MISSION_ACCEPTED, 0)
            else:
                self._upload_expected_count = cnt
                self.mav.mission_request_int_send(src_sys, src_comp, 0, 0)

        elif mtype in ('MISSION_ITEM_INT', 'MISSION_ITEM'):
            if mtype == 'MISSION_ITEM_INT':
                lat = float(msg.x) * 1e-7
                lon = float(msg.y) * 1e-7
            else:
                lat = float(msg.x)
                lon = float(msg.y)
            frame_i = int(getattr(msg, 'frame', mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT))
            alt = float(msg.z)
            if frame_i in (mavutil.mavlink.MAV_FRAME_GLOBAL, getattr(mavutil.mavlink, 'MAV_FRAME_GLOBAL_INT', 5)):
                alt -= self.home_alt_m

            # ArduPilot Mission Planner "Fly To Here" (setGuidedModeWP) 會送出 current=2 的單點導引封包
            if int(getattr(msg, 'current', 0)) == 2:
                alt = alt if alt > 0.2 else max(1.0, self.enu_z)
                if abs(lat) < 1e-5 and abs(lon) < 1e-5:
                    gx, gy, gz = self.enu_x, self.enu_y, alt
                else:
                    gx, gy, gz = self.gps_to_enu(lat, lon, alt)
                self.manual_mode_override = COPTER_MODE_GUIDED
                self._publish_goto_enu(gx, gy, gz)
                self.mav.mission_ack_send(src_sys, src_comp, mavutil.mavlink.MAV_MISSION_ACCEPTED, 0)
                self._send_statustext(f'Guided Fly-To ENU=({gx:.1f}, {gy:.1f}, {gz:.1f})')
                return

            mtype_req = int(getattr(msg, 'mission_type', 0))
            if mtype_req != 0:
                self.mav.mission_ack_send(src_sys, src_comp, mavutil.mavlink.MAV_MISSION_UNSUPPORTED, mtype_req)
                return

            if self._upload_expected_count <= 0:
                return
            seq = int(msg.seq)
            if seq < 0 or seq >= self._upload_expected_count:
                return
            self._upload_items[seq] = (int(msg.command), lat, lon, alt)

            missing = [i for i in range(self._upload_expected_count) if i not in self._upload_items]
            if missing:
                self.mav.mission_request_int_send(
                    self._upload_target_sys, self._upload_target_comp, missing[0], 0
                )
            else:
                # 完成航點接收 -> 轉換並更新 mission_planner 巡航航點 (跳過 seq=0 Home 與無效 (0,0) 座標)
                new_wps = []
                has_rtl = False
                for i in range(1, self._upload_expected_count):
                    cmd_i, lat_i, lon_i, alt_i = self._upload_items[i]
                    if cmd_i == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                        has_rtl = True
                    elif cmd_i in (
                        mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                        mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME,
                        mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
                    ):
                        if abs(lat_i) < 1e-5 and abs(lon_i) < 1e-5:
                            continue
                        wx, wy, wz = self.gps_to_enu(lat_i, lon_i, max(0.5, alt_i))
                        new_wps.append((wx, wy, wz))
                if has_rtl and new_wps:
                    new_wps.append((0.0, 0.0, new_wps[-1][2]))
                if new_wps:
                    self.patrol_waypoints_enu = new_wps
                    wp_msg = Float64MultiArray()
                    flat = []
                    for wx, wy, wz in new_wps:
                        flat.extend([float(wx), float(wy), float(wz)])
                    wp_msg.data = flat
                    self.waypoints_pub.publish(wp_msg)
                    self._send_statustext(f'Uploaded {len(new_wps)} waypoints to Gazebo Planner')
                self._upload_expected_count = 0
                self.mav.mission_ack_send(
                    self._upload_target_sys,
                    self._upload_target_comp,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    0,
                )

    def _send_home_position(self):
        lat_i = int(round(self.home_lat * 1e7))
        lon_i = int(round(self.home_lon * 1e7))
        alt_mm = int(round(self.home_alt_m * 1000.0))
        self.mav.home_position_send(
            lat_i, lon_i, alt_mm,
            0.0, 0.0, 0.0,
            [1.0, 0.0, 0.0, 0.0],
            0.0, 0.0, 0.0,
        )

    def _emit_telemetry(self):
        t_ms = int((time.monotonic() - self.boot_time) * 1000.0) & 0xFFFFFFFF
        t_us = int((time.monotonic() - self.boot_time) * 1e6)

        # ENU -> NED 姿態與速度轉換
        roll_ned = self.roll_enu
        pitch_ned = -self.pitch_enu
        yaw_ned = wrap_pi(-self.yaw_enu + math.pi * 0.5)
        wx_frd = self.wx_flu
        wy_frd = -self.wy_flu
        wz_frd = -self.wz_flu

        x_north = self.enu_y
        y_east = self.enu_x
        z_down = -self.enu_z
        vn = self.enu_vy
        ve = self.enu_vx
        vd = -self.enu_vz

        if not all(math.isfinite(v) for v in (
            self.enu_x, self.enu_y, self.enu_z,
            self.enu_vx, self.enu_vy, self.enu_vz,
            roll_ned, pitch_ned, yaw_ned,
            wx_frd, wy_frd, wz_frd,
        )):
            return

        lat_deg, lon_deg, alt_amsl = self.enu_to_gps(self.enu_x, self.enu_y, self.enu_z)
        clamp_i32 = lambda x: max(-2147483648, min(2147483647, int(round(x))))
        clamp_i16 = lambda x: max(-32768, min(32767, int(round(x))))
        clamp_u16 = lambda x: max(0, min(65535, int(round(x))))
        lat_i = clamp_i32(lat_deg * 1e7)
        lon_i = clamp_i32(lon_deg * 1e7)
        alt_mm = clamp_i32(alt_amsl * 1000.0)
        rel_alt_mm = clamp_i32(self.enu_z * 1000.0)
        hdg_cdeg = int(round((math.degrees(yaw_ned) % 360.0) * 100.0)) % 36000
        hdg_deg = int(round(math.degrees(yaw_ned) % 360.0)) % 360

        # 20Hz: ATTITUDE + LOCAL_POSITION_NED
        self.mav.attitude_send(t_ms, roll_ned, pitch_ned, yaw_ned, wx_frd, wy_frd, wz_frd)
        self.mav.local_position_ned_send(t_ms, x_north, y_east, z_down, vn, ve, vd)

        # 10Hz: GLOBAL_POSITION_INT + VFR_HUD + SERVO_OUTPUT_RAW
        if self._tick % 2 == 0:
            self.mav.global_position_int_send(
                t_ms, lat_i, lon_i, alt_mm, rel_alt_mm,
                clamp_i16(vn * 100.0),
                clamp_i16(ve * 100.0),
                clamp_i16(vd * 100.0),
                hdg_cdeg,
            )
            groundspeed = math.hypot(vn, ve)
            total_thrust = sum(self.motor_thrusts)
            throttle_pct = int(max(0, min(100, round(100.0 * total_thrust / max(0.5, 4.0 * self.max_motor_thrust)))))
            self.mav.vfr_hud_send(groundspeed, groundspeed, hdg_deg, throttle_pct, self.enu_z, self.enu_vz)

            pwms = []
            for f_n in self.motor_thrusts:
                u = max(0.0, min(1.0, float(f_n) / self.max_motor_thrust))
                pwms.append(int(round(1000.0 + u * 1000.0)))
            # Gazebo rotor_0(FL), rotor_1(RL), rotor_2(RR), rotor_3(FR) -> ArduCopter M1(FR), M2(RL), M3(FL), M4(RR)
            self.mav.servo_output_raw_send(
                t_us, 0,
                pwms[3], pwms[1], pwms[0], pwms[2],
                0, 0, 0, 0,
            )

        # 5Hz: GPS_RAW_INT + MISSION_CURRENT
        if self._tick % 4 == 0:
            groundspeed_cms = clamp_u16(math.hypot(vn, ve) * 100.0)
            self.mav.gps_raw_int_send(
                t_us, 3, lat_i, lon_i, alt_mm,
                100, 100, groundspeed_cms, hdg_cdeg, 14,
            )
            wp_seq = min(self.wp_idx + 1, len(self.patrol_waypoints_enu)) if self.fsm_state == 'PATROL' else 0
            self.mav.mission_current_send(wp_seq)

        # 2Hz: SYS_STATUS + BATTERY_STATUS + EKF_STATUS_REPORT + EXTENDED_SYS_STATE
        if self._tick % 10 == 0:
            sim_v_mv = int(round(self.battery_cells * 3.95 * 1000.0))
            sim_curr_ca = int(round(450.0 + sum(self.motor_thrusts) * 200.0))
            sensor_bits = 0x01 | 0x02 | 0x04 | 0x08 | 0x20 | 0x200000  # Gyro+Accel+Mag+AbsPress+GPS+AHRS
            self.mav.sys_status_send(
                sensor_bits, sensor_bits, sensor_bits,
                250, sim_v_mv, sim_curr_ca, 88, 0, 0, 0, 0, 0, 0,
            )
            cell_mv = int(round(3950))
            voltages = [cell_mv] * self.battery_cells + [65535] * (10 - self.battery_cells)
            self.mav.battery_status_send(
                0, 0, mavutil.mavlink.MAV_BATTERY_TYPE_LIPO, 2800,
                voltages, sim_curr_ca, 120, 5, 88,
            )
            self.mav.ekf_status_report_send(0x3F, 0.02, 0.05, 0.03, 0.02, 0.0)
            if self.enu_z < 0.16 and self.fsm_state in ('STANDBY', 'LANDING'):
                landed_state = mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            elif self.fsm_state == 'TAKEOFF':
                landed_state = mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF
            elif self.fsm_state == 'LANDING':
                landed_state = mavutil.mavlink.MAV_LANDED_STATE_LANDING
            else:
                landed_state = mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            self.mav.extended_sys_state_send(mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED, landed_state)

        # 1Hz: HEARTBEAT + HOME_POSITION
        if self._tick % 20 == 0:
            base_mode = (
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                | mavutil.mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED
                | mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
            )
            if self.is_armed:
                base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            sys_state = (
                mavutil.mavlink.MAV_STATE_CRITICAL
                if self.fsm_state == 'EMERGENCY'
                else (mavutil.mavlink.MAV_STATE_ACTIVE if self.is_armed else mavutil.mavlink.MAV_STATE_STANDBY)
            )
            self.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                self._current_copter_mode(),
                sys_state,
            )
            self._send_home_position()
            if not self._startup_banner_sent:
                self._send_statustext('UAV_ROS_NCU Gazebo Harmonic Bridge Ready!')
                self._startup_banner_sent = True

    def loop_step(self):
        if not HAS_PYMAVLINK or self.gcs_sock is None:
            return

        if not self._fc_params_synced and not self._fc_get_inflight and self.fc_get_param_client.service_is_ready():
            self._request_fc_params(start_stream_after=False)

        if self._param_stream_pending_until is not None and time.monotonic() >= self._param_stream_pending_until:
            self._param_stream_pending_until = None
            if self._param_stream_idx is None:
                self._param_stream_idx = 0

        # 1. 接收來自 Mission Planner GCS 的 UDP MAVLink 封包
        for _ in range(30):
            try:
                data, addr = self.gcs_sock.recvfrom(4096)
            except (BlockingIOError, ConnectionRefusedError, OSError):
                break
            if not data:
                break
            self.learned_gcs_addrs.add(addr)
            try:
                msgs = self._rx_mav.parse_buffer(data) or []
            except Exception:
                msgs = []
            for m in msgs:
                self.handle_incoming_mavlink(m)

        # 2. 分批推流參數表 (每次最多 6 筆，不阻塞控制迴圈)
        if self._param_stream_idx is not None:
            for _ in range(6):
                if self._param_stream_idx < len(self._param_names):
                    self._send_param_index(self._param_stream_idx)
                    self._param_stream_idx += 1
                else:
                    self._param_stream_idx = None
                    break

        # 3. 發送定頻遙測封包至 Mission Planner
        self._emit_telemetry()
        self._flush_tx()
        self._tick += 1


def main(args=None):
    rclpy.init(args=args)
    node = SimMavlinkGcsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if getattr(node, 'gcs_sock', None) is not None:
            try:
                node.gcs_sock.close()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
