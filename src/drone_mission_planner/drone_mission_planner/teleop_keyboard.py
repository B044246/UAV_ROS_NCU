#!/usr/bin/env python3
import math
import os
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32MultiArray, String


class DroneTeleopHUD(Node):

    def __init__(self):
        super().__init__('teleop_keyboard')

        self.declare_parameter('board_name', '翔大 H7V1 (SDMODELH7V1)')
        self.declare_parameter('nominal_hover_thrust', 2.16)
        self.declare_parameter('rc_stick_mode', False)
        self.board_name = str(self.get_parameter('board_name').value).strip()
        self.learned_hover_thrust = float(self.get_parameter('nominal_hover_thrust').value)
        self.rc_stick_mode = bool(self.get_parameter('rc_stick_mode').value)

        # 1. 發布鍵盤遙控指令給導航規劃大腦與緊急斷電/解鎖/虛擬 RC 通道
        self.cmd_pub = self.create_publisher(Twist, '/teleop_cmd', 10)
        self.arm_pub = self.create_publisher(Bool, '/ardupilot/cmd_arm', 10)
        self.rc_pub = self.create_publisher(Int32MultiArray, '/ardupilot/rc_override', 10)
        self.mode_pub = self.create_publisher(String, '/ardupilot/cmd_mode', 10)

        # 2. 訂閱真實里程計與數位孿生虛擬里程計 (高度、速度、四元數姿態)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.twin_odom_sub = self.create_subscription(
            Odometry, '/ardupilot/twin_odom', self.twin_odom_callback, 10)

        # 3. 訂閱底層控制器輸出的 4 顆馬達推力與實機 PWM
        self.motor_sub = self.create_subscription(
            Float64MultiArray, '/velocity_controller/commands', self.motor_callback, 10)
        self.pwm_sub = self.create_subscription(
            Float64MultiArray, '/ardupilot/motor_outputs', self.pwm_callback, 10)
        self.fmode_sub = self.create_subscription(
            String, '/flight_mode', self.fmode_callback, 10)

        # 4. 訂閱底層接收到的姿態指令與世界速度指令
        self.att_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.att_callback, 10)
        self.vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.vel_callback, 10)

        # 5. 訂閱空間感測器發布的 6 方位障礙/邊界距離
        self.sensor_sub = self.create_subscription(
            Float64MultiArray, '/drone/spatial_sensors', self.sensor_callback, 10)

        # 6. 訂閱上層 8-態 FSM 狀態、馬達解鎖/Spool狀態、EKF3 健康度與 L1 導航誤差指標
        self.fsm_sub = self.create_subscription(
            String, '/drone/flight_state', self.fsm_callback, 10)
        self.armed_sub = self.create_subscription(
            Bool, '/ardupilot/armed_state', self.armed_callback, 10)
        self.spool_sub = self.create_subscription(
            String, '/ardupilot/spool_state', self.spool_callback, 10)
        self.ekf_sub = self.create_subscription(
            Bool, '/ardupilot/ekf_healthy', self.ekf_callback, 10)
        self.hover_sub = self.create_subscription(
            Float64, '/ardupilot/learned_hover_thrust', self.hover_learn_callback, 10)
        self.nav_sub = self.create_subscription(
            Float64MultiArray, '/drone/nav_metrics', self.nav_callback, 10)

        # 狀態變數 (Odom)
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.roll_rate = 0.0
        self.pitch_rate = 0.0
        self.yaw_rate = 0.0

        # 控制目標狀態
        self.target_z = 2.0             # 預設起飛定高 2.0 公尺
        self.target_vx = 0.0            # 目標前進速度 (m/s)
        self.target_vy = 0.0            # 目標側向速度 (m/s)
        self.target_yaw_rate_deg = 0.0  # 偏航角速度 (度/秒)
        self.patrol_mode = False        # 自主巡航模式旗標
        self.rth_mode = False           # 一鍵返航模式旗標
        self.landing_mode = False       # 平滑垂直降落模式旗標
        self.fsm_state = 'STANDBY'      # 上層 8-態 FSM 狀態
        self.is_armed = False if self.rc_stick_mode else True
        self.fc_mode = 'STABILIZE'
        self.rc_roll = 1500
        self.rc_pitch = 1500
        self.rc_thr = 1000
        self.rc_yaw = 1500
        self.rc_override_active = False
        self.ekf_healthy = True         # EKF3 健康度狀態
        self.spool_state = 'SHUT_DOWN' if self.rc_stick_mode else 'THROTTLE_UNLIMITED'
        self.wp_idx = 0
        self.dist_to_target = 0.0
        self.cross_track_error = 0.0
        self.home_x = 0.0               # 起飛原點 X
        self.home_y = 0.0               # 起飛原點 Y
        self.last_key_action = (
            '虛擬遙控待命：按 [1] 切 STABILIZE -> 按 [K] 解鎖 -> 按 [R/F] 加減油門'
            if self.rc_stick_mode
            else '無 (定點懸停待命)'
        )

        # 空間感測器數據 [前, 後, 左, 右, 頂, 底]
        self.spatial_distances = [2.0, 2.0, 2.0, 2.0, 0.8, 2.0]
        self.has_sensors = False

        # 底層反饋與馬達
        self.motor_thrusts = [0.0, 0.0, 0.0, 0.0]
        self.has_motors = False
        self.motor_pwms = [1000.0, 1000.0, 1000.0, 1000.0]
        self.has_pwms = False
        self.has_twin_odom = False
        self.cmd_thrust = 0.0
        self.cmd_vz = 0.0
        self.has_cmd_vel = False
        self.odom_count = 0
        self.odom_freq = 0.0
        self.has_odom = False

        # 終端設定：進入真實 RAW 模式，免按 Enter
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)

        # 定時器：10Hz 執行鍵盤讀取與更新渲染儀表板
        self.timer = self.create_timer(0.1, self.loop_callback)
        # 1Hz 統計 Odom 頻率
        self.freq_timer = self.create_timer(1.0, self.update_freq)

    def fsm_callback(self, msg: String):
        self.fsm_state = msg.data

    def armed_callback(self, msg: Bool):
        self.is_armed = bool(msg.data)

    def spool_callback(self, msg: String):
        self.spool_state = msg.data

    def ekf_callback(self, msg: Bool):
        self.ekf_healthy = bool(msg.data)

    def hover_learn_callback(self, msg: Float64):
        val = float(msg.data)
        if math.isfinite(val) and val > 1.0:
            self.learned_hover_thrust = val

    def nav_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 3:
            self.wp_idx = int(round(msg.data[0]))
            self.dist_to_target = float(msg.data[1])
            self.cross_track_error = float(msg.data[2])

    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        if not self.has_odom or pos.z < 0.15:
            self.home_x = pos.x
            self.home_y = pos.y

        self.has_odom = True
        self.odom_count += 1
        if not self.has_twin_odom:
            self.x, self.y, self.z = pos.x, pos.y, pos.z
            vel = msg.twist.twist.linear
            self.vx, self.vy, self.vz = vel.x, vel.y, vel.z

        ang = msg.twist.twist.angular
        self.roll_rate = math.degrees(ang.x)
        self.pitch_rate = math.degrees(ang.y)
        self.yaw_rate = math.degrees(ang.z)

        # 四元數轉尤拉角 (度)
        q = msg.pose.pose.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        self.roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            self.pitch = math.degrees(math.copysign(math.pi / 2.0, sinp))
        else:
            self.pitch = math.degrees(math.asin(sinp))

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

    def twin_odom_callback(self, msg: Odometry):
        self.has_twin_odom = True
        self.has_odom = True
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear
        self.x, self.y, self.z = pos.x, pos.y, pos.z
        self.vx, self.vy, self.vz = vel.x, vel.y, vel.z

    def pwm_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.has_pwms = True
            self.motor_pwms = [float(v) for v in msg.data[:4]]

    def fmode_callback(self, msg: String):
        if msg.data:
            self.fc_mode = msg.data.strip()

    def motor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.has_motors = True
            self.motor_thrusts = list(msg.data[:4])

    def att_callback(self, msg: Twist):
        self.cmd_thrust = msg.linear.z

    def vel_callback(self, msg: Twist):
        self.has_cmd_vel = True
        self.cmd_vz = float(msg.linear.z)

    def sensor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 6:
            self.spatial_distances = list(msg.data[:6])
            self.has_sensors = True

    def update_freq(self):
        self.odom_freq = self.odom_count
        self.odom_count = 0

    def get_effective_motor_thrusts(self):
        if self.has_motors:
            return list(self.motor_thrusts), sum(self.motor_thrusts)
        if not self.is_armed:
            return [0.0, 0.0, 0.0, 0.0], 0.0
        if self.cmd_thrust > 0.01:
            per_m = self.cmd_thrust * 0.25
            return [per_m, per_m, per_m, per_m], self.cmd_thrust
        if self.has_cmd_vel and (abs(self.cmd_vz) > 0.01 or (self.has_odom and self.z > 0.15)):
            est_total = max(0.20, self.learned_hover_thrust + 2.5 * self.cmd_vz)
            per_m = est_total * 0.25
            return [per_m, per_m, per_m, per_m], est_total
        if self.has_odom and self.z > 0.15:
            per_m = self.learned_hover_thrust * 0.25
            return [per_m, per_m, per_m, per_m], self.learned_hover_thrust
        return [0.0, 0.0, 0.0, 0.0], 0.0

    def calc_rpm(self, thrust_n):
        """空氣動力學估算轉速: T = kt * (RPM)^2, kt ≈ 1.2e-7 N/(RPM)^2."""
        if thrust_n <= 0.001:
            return 0
        kt = 1.2e-7
        rpm = math.sqrt(max(0.0, thrust_n) / kt)
        return int(round(rpm))

    def progress_bar(self, val, max_val=6.0, length=18):
        ratio = max(0.0, min(1.0, val / max_val))
        filled = int(round(length * ratio))
        bar = '█' * filled + '░' * (length - filled)
        percent = ratio * 100.0
        return f'[{bar}] {percent:5.1f}%'

    def read_keys(self):
        keys = []
        while True:
            rlist, _, _ = select.select([self.fd], [], [], 0.0)
            if not rlist:
                break
            raw = os.read(self.fd, 32)
            if not raw:
                break

            # ANSI 方向鍵
            if b'\x1b[A' in raw:
                keys.append('UP')
            elif b'\x1b[B' in raw:
                keys.append('DOWN')
            elif b'\x1b[D' in raw:
                keys.append('LEFT')
            elif b'\x1b[C' in raw:
                keys.append('RIGHT')
            else:
                for b in raw:
                    if b == 3:  # Ctrl + C
                        raise KeyboardInterrupt
                    elif b in [ord('w'), ord('W')]:
                        keys.append('W')
                    elif b in [ord('s'), ord('S')]:
                        keys.append('S')
                    elif b in [ord('a'), ord('A')]:
                        keys.append('A')
                    elif b in [ord('d'), ord('D')]:
                        keys.append('D')
                    elif b in [ord('r'), ord('R')]:
                        keys.append('R')
                    elif b in [ord('f'), ord('F')]:
                        keys.append('F')
                    elif b in [ord('q'), ord('Q')]:
                        keys.append('Q')
                    elif b in [ord('e'), ord('E')]:
                        keys.append('E')
                    elif b in [ord('h'), ord('H')]:
                        keys.append('H')
                    elif b in [ord('p'), ord('P')]:
                        keys.append('P')
                    elif b in [ord('m'), ord('M')]:
                        keys.append('M')
                    elif b in [ord('l'), ord('L')]:
                        keys.append('L')
                    elif b in [ord('k'), ord('K')]:
                        keys.append('K')
                    elif b in [ord('z'), ord('Z'), ord('0')]:
                        keys.append('Z')
                    elif b == ord('1'):
                        keys.append('1')
                    elif b == ord('2'):
                        keys.append('2')
                    elif b == ord('3'):
                        keys.append('3')
                    elif b in [ord(' '), ord('x'), ord('X')]:
                        keys.append('SPACE')
        return keys

    def _handle_rc_stick_input(self, keys):
        for key in keys:
            if key == '1':
                m = String()
                m.data = 'STABILIZE'
                self.mode_pub.publish(m)
                self.last_key_action = '✈️ 切換飛控模式 -> STABILIZE (純手動自穩) [1]'
            elif key == '2':
                m = String()
                m.data = 'ALT_HOLD'
                self.mode_pub.publish(m)
                self.last_key_action = '✈️ 切換飛控模式 -> ALT_HOLD (氣壓/測距定高) [2]'
            elif key == '3':
                m = String()
                m.data = 'LOITER'
                self.mode_pub.publish(m)
                self.last_key_action = '✈️ 切換飛控模式 -> LOITER (VIO/GPS 定點懸停) [3]'
            elif key == 'K':
                target_arm = not self.is_armed
                if target_arm:
                    self.rc_roll = 1500
                    self.rc_pitch = 1500
                    self.rc_thr = 1000
                    self.rc_yaw = 1500
                    self.rc_override_active = True
                    rc_idle = Int32MultiArray()
                    rc_idle.data = [1500, 1500, 1000, 1500, 0, 0, 0, 0]
                    self.rc_pub.publish(rc_idle)
                    arm_msg = Bool()
                    arm_msg.data = True
                    self.arm_pub.publish(arm_msg)
                    self.last_key_action = '⚡ 發送安全怠速 (Thr=1000µs) 並解鎖 H7V1 (ARM) [K]'
                else:
                    self.rc_roll = 1500
                    self.rc_pitch = 1500
                    self.rc_thr = 1000
                    self.rc_yaw = 1500
                    self.rc_override_active = False
                    rc_rel = Int32MultiArray()
                    rc_rel.data = [0, 0, 0, 0, 0, 0, 0, 0]
                    self.rc_pub.publish(rc_rel)
                    arm_msg = Bool()
                    arm_msg.data = False
                    self.arm_pub.publish(arm_msg)
                    self.last_key_action = '🚨 已釋放 RC 通道並強制上鎖 H7V1 (DISARM) [K]'
            elif key == 'R':
                self.rc_thr = min(1900, self.rc_thr + 50)
                self.rc_override_active = True
                self.last_key_action = f'🔼 推高虛擬油門 Ch3 -> {self.rc_thr} µs [R]'
            elif key == 'F':
                self.rc_thr = max(1000, self.rc_thr - 50)
                self.rc_override_active = True
                self.last_key_action = f'🔽 降低虛擬油門 Ch3 -> {self.rc_thr} µs [F]'
            elif key in ['W', 'UP']:
                self.rc_pitch = max(1100, self.rc_pitch - 50)
                self.rc_override_active = True
                self.last_key_action = f'⬆️ 前推俯仰桿 Ch2 -> {self.rc_pitch} µs (機頭壓低/後槳加速) [W/↑]'
            elif key in ['S', 'DOWN']:
                self.rc_pitch = min(1900, self.rc_pitch + 50)
                self.rc_override_active = True
                self.last_key_action = f'⬇️ 後拉俯仰桿 Ch2 -> {self.rc_pitch} µs (機頭抬高/前槳加速) [S/↓]'
            elif key in ['A', 'LEFT']:
                self.rc_roll = max(1100, self.rc_roll - 50)
                self.rc_override_active = True
                self.last_key_action = f'⬅️ 左推滾轉桿 Ch1 -> {self.rc_roll} µs (右槳加速) [A/←]'
            elif key in ['D', 'RIGHT']:
                self.rc_roll = min(1900, self.rc_roll + 50)
                self.rc_override_active = True
                self.last_key_action = f'➡️ 右推滾轉桿 Ch1 -> {self.rc_roll} µs (左槳加速) [D/→]'
            elif key == 'Q':
                self.rc_yaw = max(1100, self.rc_yaw - 50)
                self.rc_override_active = True
                self.last_key_action = f'↺ 左打偏航桿 Ch4 -> {self.rc_yaw} µs [Q]'
            elif key == 'E':
                self.rc_yaw = min(1900, self.rc_yaw + 50)
                self.rc_override_active = True
                self.last_key_action = f'↻ 右打偏航桿 Ch4 -> {self.rc_yaw} µs [E]'
            elif key == 'SPACE':
                self.rc_roll = 1500
                self.rc_pitch = 1500
                self.rc_yaw = 1500
                self.last_key_action = f'🛑 姿態搖桿回中 (1500µs)，保持當前油門 {self.rc_thr} µs [Space/X]'
            elif key == 'Z':
                self.rc_thr = 1000
                self.rc_roll = 1500
                self.rc_pitch = 1500
                self.rc_yaw = 1500
                self.last_key_action = '⏬ 油門切回怠速 1000 µs + 全搖桿回中 [Z/0]'
            elif key == 'L':
                m = String()
                m.data = 'LAND'
                self.mode_pub.publish(m)
                self.last_key_action = '🛬 發送 ArduPilot 原生降落模式 (LAND) [L]'
            elif key == 'H':
                m = String()
                m.data = 'RTL'
                self.mode_pub.publish(m)
                self.last_key_action = '🏠 發送 ArduPilot 原生返航模式 (RTL) [H]'

        if self.rc_override_active:
            rc_msg = Int32MultiArray()
            rc_msg.data = [self.rc_roll, self.rc_pitch, self.rc_thr, self.rc_yaw, 0, 0, 0, 0]
            self.rc_pub.publish(rc_msg)

    def handle_input(self):
        keys = self.read_keys()
        if self.rc_stick_mode:
            self._handle_rc_stick_input(keys)
            return
        for key in keys:
            # 1. 前進/後退速度 (Vx)
            if key in ['W', 'UP']:
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vx = min(1.2, round(self.target_vx + 0.3, 2))
                self.last_key_action = f'前進加速 -> Vx {self.target_vx:+.1f} m/s [W/↑]'
            elif key in ['S', 'DOWN']:
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vx = max(-1.2, round(self.target_vx - 0.3, 2))
                self.last_key_action = f'後退微調 -> Vx {self.target_vx:+.1f} m/s [S/↓]'

            # 2. 左右平移速度 (Vy)
            elif key in ['A', 'LEFT']:
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vy = min(1.2, round(self.target_vy + 0.3, 2))
                self.last_key_action = f'左移加速 -> Vy {self.target_vy:+.1f} m/s [A/←]'
            elif key in ['D', 'RIGHT']:
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vy = max(-1.2, round(self.target_vy - 0.3, 2))
                self.last_key_action = f'右移加速 -> Vy {self.target_vy:+.1f} m/s [D/→]'

            # 3. 高度升降 (R 升 / F 降)
            elif key == 'R':
                self.landing_mode = False
                self.target_z = min(5.8, self.target_z + 0.2)
                self.last_key_action = f'調高高度 -> {self.target_z:.1f} m [R]'
            elif key == 'F':
                self.landing_mode = False
                self.target_z = max(0.5, self.target_z - 0.2)
                self.last_key_action = f'調低高度 -> {self.target_z:.1f} m [F]'

            # 4. 偏航轉向 (Q 左轉 / E 右轉)
            elif key == 'Q':
                self.landing_mode = False
                self.target_yaw_rate_deg = min(45.0, self.target_yaw_rate_deg + 15.0)
                self.last_key_action = f'左轉偏航 -> YawRate {self.target_yaw_rate_deg:+.1f}°/s [Q]'
            elif key == 'E':
                self.landing_mode = False
                self.target_yaw_rate_deg = max(-45.0, self.target_yaw_rate_deg - 15.0)
                self.last_key_action = f'右轉偏航 -> YawRate {self.target_yaw_rate_deg:+.1f}°/s [E]'

            # 5. 一鍵返航起飛點 (H 當 Home 鍵)
            elif key == 'H':
                self.rth_mode = True
                self.patrol_mode = False
                self.landing_mode = False
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.last_key_action = '🏠 一鍵返航起飛點 (Return-To-Home) [H]'

            # 6. 自主空間巡航模式切換 (P 開啟巡航 / M 切回手動 / L 垂直降落 / K 緊急上鎖/解鎖)
            elif key == 'P':
                self.patrol_mode = True
                self.rth_mode = False
                self.landing_mode = False
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.last_key_action = '🤖 開啟自主範圍巡航探索模式 (L1 航跡導引) [P]'
            elif key == 'L':
                self.landing_mode = True
                self.patrol_mode = False
                self.rth_mode = False
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_yaw_rate_deg = 0.0
                self.last_key_action = '🛬 啟動平滑垂直降落模式 (Smooth Landing) [L]'
            elif key == 'K':
                self.is_armed = not self.is_armed
                arm_msg = Bool()
                arm_msg.data = self.is_armed
                self.arm_pub.publish(arm_msg)
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.last_key_action = (
                    '⚡ 重新安全解鎖馬達 (ARMED) [K]'
                    if self.is_armed
                    else '🚨 緊急斷電上鎖馬達 (KILL / DISARMED) [K]'
                )
            elif key == 'M':
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.last_key_action = '🎮 切回手動速度遙控模式 [M]'

            # 7. 急停煞車 / 定點鎖定
            elif key == 'SPACE':
                self.patrol_mode = False
                self.rth_mode = False
                self.landing_mode = False
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_yaw_rate_deg = 0.0
                self.last_key_action = '🛑 主動煞車定點鎖定懸停 [Space/X]'

        # 發布指令至 /teleop_cmd
        twist = Twist()
        twist.linear.x = float(self.target_vx)
        twist.linear.y = float(self.target_vy)
        twist.linear.z = float(self.target_z)
        twist.angular.z = float(math.radians(self.target_yaw_rate_deg))
        # 使用 angular.y 作為模式信標
        # (2.0 = RTH, 1.0 = 自主巡航, -2.0 = 垂直降落, -1.0 = 手動/急停)
        if self.rth_mode:
            twist.angular.y = 2.0
        elif self.landing_mode:
            twist.angular.y = -2.0
        elif self.patrol_mode:
            twist.angular.y = 1.0
        else:
            twist.angular.y = -1.0
        self.cmd_pub.publish(twist)

    def loop_callback(self):
        self.handle_input()
        self.render_dashboard()

    def render_dashboard(self):
        output = []
        output.append('\033[2J\033[H')

        # 標題欄
        sep_line = '\033[1;36m' + '=' * 72 + '\033[0m'
        sub_sep = '\033[0;34m' + '-' * 72 + '\033[0m'
        output.append(sep_line)
        output.append(
            '\033[1;37;44m   🛸 NCU UAV SPATIAL PERCEPTION & AUTO-BRAKE'
            ' TELEOP HUD - ROS 2 JAZZY  \033[0m'
        )
        output.append(sep_line)

        # 系統狀態與模式
        status_color = '\033[1;32m' if self.has_odom else '\033[1;31m'
        horiz_speed = math.sqrt(self.vx**2 + self.vy**2)
        target_speed = math.hypot(self.target_vx, self.target_vy)

        dist_home = math.hypot(self.x - self.home_x, self.y - self.home_y)
        if not self.has_odom:
            flight_state = 'DISCONNECTED'
        elif self.landing_mode or self.fsm_state == 'LANDING':
            if self.z >= 0.14:
                flight_state = '🛬 SMOOTH LANDING (平滑垂直降落中)'
            else:
                flight_state = '🛬 LANDED / DISARMED (已觸地待命)'
        elif self.z < 0.15:
            flight_state = 'ON GROUND / STANDBY (地面待機升空)'
        elif self.rth_mode or self.fsm_state == 'RTH':
            flight_state = f'🏠 RETURNING HOME (一鍵返航中 | 距起點 {dist_home:.2f}m)'
        elif self.patrol_mode or self.fsm_state == 'PATROL':
            flight_state = (
                f'🤖 AUTONOMOUS PATROL (航點 #{self.wp_idx} | '
                f'XTE={self.cross_track_error:.2f}m)'
            )
        elif target_speed < 0.05 and horiz_speed < 0.08 and abs(self.z - self.target_z) < 0.15:
            flight_state = 'LOCKED HOVER (定點定高鎖定懸停)'
        elif target_speed < 0.05 and horiz_speed >= 0.08:
            flight_state = 'BRAKING (自動主動反推煞車中)'
        elif self.vz > 0.1:
            flight_state = 'CLIMBING (升空中)'
        elif self.vz < -0.1:
            flight_state = 'DESCENDING (下降中)'
        else:
            flight_state = 'NAVIGATING (手動巡航移動中)'

        arm_badge = '\033[1;32mARMED\033[0m' if self.is_armed else '\033[1;31mDISARMED\033[0m'
        output.append(
            f' 📡 系統狀態: {status_color}{flight_state}\033[0m  |  '
            f'FSM: \033[1;35m{self.fsm_state}\033[0m  |  '
            f'{arm_badge} ({self.spool_state})  |  '
            f'Odom: \033[1;33m{int(self.odom_freq):3d} Hz\033[0m'
        )
        output.append(sub_sep)

        # 1. 空間位置與高度狀態
        output.append('\033[1;33m[1. 空間位置與垂直定高 (Position & Altitude)]\033[0m')
        alt_bar = self.progress_bar(self.z, max_val=max(3.0, self.target_z + 0.5), length=18)
        output.append(
            f'  高度 (Z)   : \033[1;32m{self.z:6.3f} m\033[0m / '
            f'目標 \033[1;36m{self.target_z:4.1f} m\033[0m  {alt_bar}'
        )
        output.append(
            f'  垂直爬升率 : \033[1;37m{self.vz:+6.3f} m/s\033[0m   |  '
            f'高度誤差 : \033[1;35m{self.target_z - self.z:+6.3f} m\033[0m'
        )
        output.append(
            f'  平面位置   : X={self.x:+6.3f} m, Y={self.y:+6.3f} m  |  '
            f'地速: \033[1;32m{horiz_speed:5.2f} m/s\033[0m'
        )
        output.append(sub_sep)

        # 2. 空間環境感測與邊界約束 (Spatial Perception Geofence)
        df, db, dl, dr, dt, dbot = self.spatial_distances
        output.append('\033[1;33m[2. 🛡️ 軟體空間感知與虛擬安全邊界雷達 (Virtual Spatial Sensors)]\033[0m')

        # 邊界警報評估
        min_dist = min(df, db, dl, dr)
        if min_dist < 0.4:
            boundary_alert = '\033[1;31m🛑 邊界軟體制動 (BOUNDARY SOFT-BRAKE ACTIVE)\033[0m'
        elif min_dist < 0.8:
            boundary_alert = '\033[1;33m⚠️  接近邊界緩衝區 (PROXIMITY WARNING)\033[0m'
        else:
            boundary_alert = '\033[1;32m🟢 空間充足正常 (SAFE INTERIOR ZONE)\033[0m'

        output.append('  安全空間範圍 : X∈[-4.0, +4.0]m, Y∈[-4.0, +4.0]m, Z∈[0.35, 6.0]m')
        output.append(f'  邊界防撞狀態 : {boundary_alert}')
        output.append(
            f'  前向 (Front) : \033[1;36m{df:4.2f} m\033[0m  |  '
            f'後向 (Back) : \033[1;36m{db:4.2f} m\033[0m'
        )
        output.append(
            f'  左側 (Left)  : \033[1;36m{dl:4.2f} m\033[0m  |  '
            f'右側 (Right): \033[1;36m{dr:4.2f} m\033[0m'
        )
        output.append(
            f'  頂部 (Top)   : \033[1;36m{dt:4.2f} m\033[0m  |  '
            f'底部 (Floor): \033[1;36m{dbot:4.2f} m\033[0m'
        )
        output.append(sub_sep)

        # 3. 姿態與角速度 (Attitude & Angular Rates)
        output.append('\033[1;33m[3. 機體姿態儀 (Attitude Indicator - RPY)]\033[0m')
        output.append(
            f'  滾轉 (Roll)  : \033[1;36m{self.roll:+6.2f}°\033[0m  |  '
            f'角速度: {self.roll_rate:+6.1f}°/s'
        )
        output.append(
            f'  俯仰 (Pitch) : \033[1;36m{self.pitch:+6.2f}°\033[0m  |  '
            f'角速度: {self.pitch_rate:+6.1f}°/s'
        )
        output.append(
            f'  航向 (Yaw)   : \033[1;36m{self.yaw:+6.2f}°\033[0m '
            f'(目標偏航率: \033[1;35m{self.target_yaw_rate_deg:+4.1f}°/s\033[0m)'
        )
        output.append(sub_sep)

        # 4. 馬達推力、轉速與動力遙測 (Motor Dynamics)
        if self.rc_stick_mode or (self.has_pwms and not self.has_motors):
            output.append('\033[1;33m[4. 實機 H7V1 四軸混控輸出 (SERVO_OUTPUT_RAW / BetaFlight-X)]\033[0m')
            bf_names = [
                ('M1 [後右 RR | CW ]', self.motor_pwms[0]),
                ('M2 [前右 FR | CCW]', self.motor_pwms[1]),
                ('M3 [後左 RL | CCW]', self.motor_pwms[2]),
                ('M4 [前左 FL | CW ]', self.motor_pwms[3]),
            ]
            for name, pwm in bf_names:
                bar = self.progress_bar(max(0.0, pwm - 1000.0), max_val=1000.0, length=16)
                output.append(f'  {name} : \033[1;32m{pwm:6.1f} µs\033[0m  {bar}')
            avg_pwm = sum(self.motor_pwms) / 4.0
            output.append(
                f'  四軸平均 PWM : \033[1;32m{avg_pwm:6.1f} µs\033[0m  |  '
                f'飛控當前模式 : \033[1;36m{self.fc_mode}\033[0m'
            )
        else:
            eff_motors, total_thrust = self.get_effective_motor_thrusts()
            output.append('\033[1;33m[4. 各軸馬達輸出與動力遙測 (Motor Dynamics - Smooth Output)]\033[0m')
            motor_names = [
                ('M0 [前左 FL]', eff_motors[0]),
                ('M1 [後左 RL]', eff_motors[1]),
                ('M2 [後右 RR]', eff_motors[2]),
                ('M3 [前右 FR]', eff_motors[3]),
            ]

            for name, t in motor_names:
                rpm = self.calc_rpm(t)
                bar = self.progress_bar(
                    t, max_val=max(3.5, self.learned_hover_thrust * 0.5), length=16
                )
                output.append(
                    f'  {name} : \033[1;32m{t:5.2f} N\033[0m | '
                    f'\033[1;37m{rpm:5d} RPM\033[0m {bar}'
                )

            twr = total_thrust / max(1.0, self.learned_hover_thrust) if self.has_odom else 0.0
            output.append(
                f'  總推力合計 : \033[1;32m{total_thrust:6.2f} N\033[0m '
                f'(推重比 TWR: \033[1;33m{twr:4.2f}\033[0m / '
                f'懸停需 {self.learned_hover_thrust:.2f} N)'
            )
        output.append(sub_sep)

        # 5. 速度指令與操控指南
        if self.rc_stick_mode:
            mode_str = f'\033[1;36m🕹️ 虛擬 RC 遙控器 ({self.fc_mode})\033[0m'
            output.append(f'\033[1;33m[5. 🎮 虛擬遙控搖桿與一鍵指南 (當前: {mode_str})]\033[0m')
            output.append(f'  最新操作動作 : \033[1;32;40m {self.last_key_action} \033[0m')
            output.append(
                f'  搖桿 PWM 輸出: Roll(Ch1)=\033[1;36m{self.rc_roll}\033[0m  '
                f'Pitch(Ch2)=\033[1;36m{self.rc_pitch}\033[0m  '
                f'Thr(Ch3)=\033[1;33m{self.rc_thr}\033[0m  '
                f'Yaw(Ch4)=\033[1;36m{self.rc_yaw}\033[0m µs'
            )
            output.append(
                '  \033[1;32m[1/2/3]\033[0m: 切模式(STAB/ALT/LOIT) | '
                '\033[1;31m[K]\033[0m: 安全解鎖/上鎖 | '
                '\033[1;33m[R/F]\033[0m: 油門 ±50µs'
            )
            output.append(
                '  \033[1;37m[W/S/A/D]\033[0m: 俯仰/滾轉 ±50µs | '
                '\033[1;37m[Q/E]\033[0m: 偏航 ±50µs | '
                '\033[1;36m[Space]\033[0m: 姿態回中 | \033[1;35m[Z]\033[0m: 油門1000'
            )
        else:
            if self.rth_mode:
                mode_str = '\033[1;35m🏠 一鍵返航起飛點 (RTH)\033[0m'
            elif self.landing_mode:
                mode_str = '\033[1;36m🛬 平滑垂直降落模式 (LANDING)\033[0m'
            elif self.patrol_mode:
                mode_str = '\033[1;32m🤖 自主邊界巡航模式\033[0m'
            else:
                mode_str = '\033[1;33m🎮 鍵盤手動速度控制\033[0m'
            output.append(f'\033[1;33m[5. 🎮 操控狀態與快速鍵一覽 (當前: {mode_str})]\033[0m')
            output.append(f'  最新操作動作 : \033[1;32;40m {self.last_key_action} \033[0m')
            output.append(
                f'  前進/側向指令: Vx={self.target_vx:+.2f} m/s, '
                f'Vy={self.target_vy:+.2f} m/s | Alt={self.target_z:.1f} m'
            )
            output.append(
                '  \033[1;37m[W/S/A/D]\033[0m: 前後左右速度  |  '
                '\033[1;37m[R/F]\033[0m: 升降  |  \033[1;37m[Q/E]\033[0m: 偏航轉向'
            )
            output.append(
                '  \033[1;35m[H]\033[0m: 返航(RTH) | \033[1;32m[P]\033[0m: 巡航 | '
                '\033[1;36m[L]\033[0m: 降落 | \033[1;33m[M]\033[0m: 手動 | '
                '\033[1;31m[K]\033[0m: 斷電/解鎖 | \033[1;31m[Space]\033[0m: 急停'
            )
        output.append(sep_line)

        sys.stdout.write('\r' + '\n\r'.join(output) + '\r\n')
        sys.stdout.flush()

    def cleanup(self):
        if getattr(self, 'rc_stick_mode', False):
            try:
                rc_rel = Int32MultiArray()
                rc_rel.data = [0, 0, 0, 0, 0, 0, 0, 0]
                self.rc_pub.publish(rc_rel)
                arm_msg = Bool()
                arm_msg.data = False
                self.arm_pub.publish(arm_msg)
            except Exception:
                pass
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
        sys.stdout.write('\033[0m\r\n遙控與儀表板已安全關閉。\r\n')
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    hud = DroneTeleopHUD()
    try:
        rclpy.spin(hud)
    except KeyboardInterrupt:
        pass
    finally:
        hud.cleanup()
        hud.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
