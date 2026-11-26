#!/usr/bin/env python3
import math
import sys

from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool, Float64, Float64MultiArray, String


class TelemetryDashboard(Node):

    def __init__(self):
        super().__init__('telemetry_dashboard')

        self.declare_parameter('board_name', '翔大 H7V1 (SDMODELH7V1)')
        self.declare_parameter('nominal_hover_thrust', 2.16)
        self.board_name = str(self.get_parameter('board_name').value).strip()
        self.learned_hover_thrust = float(self.get_parameter('nominal_hover_thrust').value)

        # 訂閱真實里程計 (高度、速度、四元數姿態)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 訂閱底層控制器輸出的 4 顆馬達推力 (Gazebo 模擬)
        self.motor_sub = self.create_subscription(
            Float64MultiArray, '/velocity_controller/commands', self.motor_callback, 10)

        # 訂閱翔大 H7V1 實機內建 IMU、姿態、馬達 PWM 與連線狀態話題
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10)
        self.att_sub = self.create_subscription(
            Vector3Stamped, '/ardupilot/attitude', self.attitude_callback, 10)
        self.ardupilot_motor_sub = self.create_subscription(
            Float64MultiArray, '/ardupilot/motor_outputs', self.ardupilot_motor_callback, 10)
        self.bridge_status_sub = self.create_subscription(
            String, '/ardupilot/status', self.status_callback, 10)

        # 訂閱目標姿態與推力指令、以及世界速度指令 (/cmd_vel)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.cmd_callback, 10)
        self.vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # 訂閱鍵盤遙控指令同步目標高度
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)

        # 訂閱空間感測器發布的 6 方位障礙/邊界距離
        self.sensor_sub = self.create_subscription(
            Float64MultiArray, '/drone/spatial_sensors', self.sensor_callback, 10)

        # 訂閱真實飛控電量狀態、飛行模式、安全解鎖狀態與上層 8-態 FSM 狀態
        # (支援 翔大 H7V1 / ArkLab HJ743 / MAVLink Bridge)
        self.battery_sub = self.create_subscription(
            BatteryState, '/battery_state', self.battery_callback, 10)
        self.mode_sub = self.create_subscription(
            String, '/flight_mode', self.mode_callback, 10)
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
        self.sat_sub = self.create_subscription(
            Float64MultiArray, '/ardupilot/saturation_flags', self.sat_callback, 10)
        self.nav_sub = self.create_subscription(
            Float64MultiArray, '/drone/nav_metrics', self.nav_callback, 10)

        # 電量與模式狀態變數
        self.has_battery = False
        self.battery_present = False
        self.battery_voltage = 0.0
        self.battery_current = 0.0
        self.battery_percentage = 1.0
        self.flight_mode_str = 'STANDBY'
        self.fsm_state_str = 'STANDBY'
        self.is_armed = True
        self.ekf_healthy = True
        self.spool_state_str = 'THROTTLE_UNLIMITED'
        self.limit_rp = False
        self.limit_yaw = False
        self.wp_idx = 0
        self.dist_to_target = 0.0
        self.cross_track_error = 0.0
        self.wind_acc_x = 0.0
        self.wind_acc_y = 0.0

        # 狀態變數
        self.spatial_distances = [2.0, 2.0, 2.0, 2.0, 0.8, 2.0]
        self.has_sensors = False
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

        # 目標值與模式
        self.target_z = 2.0
        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw_rate = 0.0
        self.cmd_thrust = 0.0
        self.cmd_vz = 0.0
        self.has_cmd_vel = False
        self.is_rth = False
        self.is_patrol = False
        self.is_landing = False
        self.home_x = 0.0
        self.home_y = 0.0

        # 馬達推力 (N)
        self.motor_thrusts = [0.0, 0.0, 0.0, 0.0]

        # 統計
        self.last_odom_time = 0.0
        self.odom_count = 0
        self.odom_freq = 0.0
        self.has_odom = False
        self.has_motors = False

        # 翔大 H7V1 實機內建 IMU、實體馬達 PWM、姿態與連線狀態
        self.has_imu = False
        self.imu_ax = 0.0
        self.imu_ay = 0.0
        self.imu_az = 9.81
        self.imu_gx = 0.0
        self.imu_gy = 0.0
        self.imu_gz = 0.0
        self.has_ardupilot_motors = False
        self.ardupilot_motor_pwms = [1000.0, 1000.0, 1000.0, 1000.0]
        self.has_bridge_status = False
        self.bridge_connected = False
        self.has_ardupilot_attitude = False
        self.ardupilot_roll_deg = 0.0
        self.ardupilot_pitch_deg = 0.0
        self.ardupilot_yaw_deg = 0.0

        # 更新頻率計時器 (10Hz 刷新終端儀表板)
        self.timer = self.create_timer(0.1, self.render_dashboard)
        self.freq_timer = self.create_timer(1.0, self.update_freq)

    def imu_callback(self, msg: Imu):
        self.has_imu = True
        self.imu_ax = float(msg.linear_acceleration.x)
        self.imu_ay = float(msg.linear_acceleration.y)
        self.imu_az = float(msg.linear_acceleration.z)
        self.imu_gx = math.degrees(float(msg.angular_velocity.x))
        self.imu_gy = math.degrees(float(msg.angular_velocity.y))
        self.imu_gz = math.degrees(float(msg.angular_velocity.z))
        if not self.has_odom and not self.has_ardupilot_attitude:
            q = msg.orientation
            norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z
            if abs(norm_sq - 1.0) < 0.1:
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

    def attitude_callback(self, msg: Vector3Stamped):
        self.has_ardupilot_attitude = True
        self.ardupilot_roll_deg = float(msg.vector.x)
        self.ardupilot_pitch_deg = float(msg.vector.y)
        self.ardupilot_yaw_deg = float(msg.vector.z)
        if not self.has_odom:
            self.roll = self.ardupilot_roll_deg
            self.pitch = self.ardupilot_pitch_deg
            self.yaw = self.ardupilot_yaw_deg

    def ardupilot_motor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.has_ardupilot_motors = True
            self.ardupilot_motor_pwms = [float(v) for v in msg.data[:4]]

    def status_callback(self, msg: String):
        self.has_bridge_status = True
        txt = str(msg.data)
        self.bridge_connected = txt.startswith('CONNECTED')

    def battery_callback(self, msg: BatteryState):
        self.has_battery = True
        self.battery_present = bool(msg.present) and (float(msg.voltage) > 5.0)
        self.battery_voltage = msg.voltage
        self.battery_current = msg.current
        self.battery_percentage = msg.percentage

    def mode_callback(self, msg: String):
        self.flight_mode_str = msg.data

    def fsm_callback(self, msg: String):
        self.fsm_state_str = msg.data

    def armed_callback(self, msg: Bool):
        self.is_armed = bool(msg.data)

    def spool_callback(self, msg: String):
        self.spool_state_str = msg.data

    def ekf_callback(self, msg: Bool):
        self.ekf_healthy = bool(msg.data)

    def hover_learn_callback(self, msg: Float64):
        val = float(msg.data)
        if math.isfinite(val) and val > 1.0:
            self.learned_hover_thrust = val

    def sat_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 3:
            self.limit_rp = bool(msg.data[0] > 0.5)
            self.limit_yaw = bool(msg.data[1] > 0.5)
        if len(msg.data) >= 9:
            self.learned_hover_thrust = float(msg.data[8])

    def nav_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 5:
            self.wp_idx = int(round(msg.data[0]))
            self.dist_to_target = float(msg.data[1])
            self.cross_track_error = float(msg.data[2])
            self.wind_acc_x = float(msg.data[3])
            self.wind_acc_y = float(msg.data[4])

    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        if not self.has_odom or pos.z < 0.15:
            self.home_x = pos.x
            self.home_y = pos.y

        self.has_odom = True
        self.odom_count += 1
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

    def motor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.has_motors = True
            self.motor_thrusts = list(msg.data[:4])

    def cmd_callback(self, msg: Twist):
        self.cmd_thrust = msg.linear.z
        self.target_roll = math.degrees(msg.angular.x)
        self.target_pitch = math.degrees(msg.angular.y)
        self.target_yaw_rate = math.degrees(msg.angular.z)

    def cmd_vel_callback(self, msg: Twist):
        self.has_cmd_vel = True
        self.cmd_vz = float(msg.linear.z)
        if abs(self.target_yaw_rate) < 1e-6:
            self.target_yaw_rate = math.degrees(msg.angular.z)

    def sensor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 6:
            self.spatial_distances = list(msg.data[:6])
            self.has_sensors = True

    def teleop_callback(self, msg: Twist):
        if msg.linear.z > 0.1:
            self.target_z = float(msg.linear.z)
        if msg.angular.y > 1.5:
            self.is_rth = True
            self.is_patrol = False
            self.is_landing = False
        elif msg.angular.y < -1.5:
            self.is_landing = True
            self.is_rth = False
            self.is_patrol = False
        elif msg.angular.y > 0.5:
            self.is_patrol = True
            self.is_rth = False
            self.is_landing = False
        else:
            self.is_rth = False
            self.is_patrol = False
            self.is_landing = False

    def update_freq(self):
        self.odom_freq = self.odom_count
        self.odom_count = 0

    def get_effective_motor_thrusts(self):
        """
        取得各軸馬達推力 (N) 與總推力 (N).

        - 模擬模式 (has_motors=True)：直接使用 `/velocity_controller/commands` 之 4 軸真實推力；
        - 實機 PWM 模式 (has_ardupilot_motors=True)：依據真實馬達 PWM (1000~2000µs)
          解算各軸推力 (最大單軸推力估算為 learned_hover_thrust * 0.75 或保底 8.5N)；
        - 實機回退模式：使用 `/cmd_attitude` 或線上學習懸停推力估算。
        """
        if self.has_motors:
            return list(self.motor_thrusts), sum(self.motor_thrusts)
        if self.has_ardupilot_motors:
            max_single_thrust = max(8.5, self.learned_hover_thrust * 0.75)
            thrusts = []
            for pwm in self.ardupilot_motor_pwms:
                u = max(0.0, min(1.0, (float(pwm) - 1000.0) / 1000.0))
                t_n = (u ** 1.8) * max_single_thrust if u > 0.01 else 0.0
                thrusts.append(round(t_n, 2))
            return thrusts, sum(thrusts)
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
        """繪製平滑文字長條圖."""
        ratio = max(0.0, min(1.0, val / max_val))
        filled = int(round(length * ratio))
        bar = '█' * filled + '░' * (length - filled)
        percent = ratio * 100.0
        return f'[{bar}] {percent:5.1f}%'

    def render_dashboard(self):
        # ANSI 控制碼：清除畫面並將游標移至左上角
        output = []
        output.append('\033[2J\033[H')

        # 標題欄
        sep_line = '\033[1;36m' + '=' * 72 + '\033[0m'
        sub_sep = '\033[0;34m' + '-' * 72 + '\033[0m'
        output.append(sep_line)
        output.append(
            '\033[1;37;44m        🛸 NCU UAV TELEMETRY & SPATIAL DASHBOARD'
            ' - ROS 2 JAZZY         \033[0m'
        )
        output.append(sep_line)

        # 飛行模式與通訊狀態
        is_online = self.has_odom or self.bridge_connected or self.has_imu
        status_color = '\033[1;32m' if is_online else '\033[1;31m'
        flight_state = 'UNKNOWN'
        dist_home = math.hypot(self.x - self.home_x, self.y - self.home_y)
        if not self.has_odom and not self.bridge_connected and not self.has_imu:
            flight_state = 'DISCONNECTED'
        elif not self.has_odom and (self.bridge_connected or self.has_imu):
            flight_state = (
                f'{self.flight_mode_str} ({self.board_name} 實體桌面模式 - 無外部定位)'
            )
        elif self.flight_mode_str not in ['STANDBY', 'UNKNOWN']:
            flight_state = f'{self.flight_mode_str} ({self.board_name} 實體模式)'
        elif self.is_landing or self.fsm_state_str == 'LANDING':
            flight_state = '🛬 SMOOTH LANDING (平滑垂直降落中)'
        elif self.z < 0.15:
            flight_state = 'ON GROUND / STANDBY'
        elif self.is_rth or self.fsm_state_str == 'RTH':
            flight_state = f'🏠 RETURNING HOME (一鍵返航中 | 距起點 {dist_home:.2f}m)'
        elif self.is_patrol or self.fsm_state_str == 'PATROL':
            flight_state = (
                f'🤖 AUTONOMOUS PATROL (航點 #{self.wp_idx} | '
                f'XTE={self.cross_track_error:.2f}m)'
            )
        elif abs(self.z - self.target_z) < 0.15 and abs(self.vz) < 0.1:
            flight_state = 'STEADY HOVER (定高懸停中)'
        elif self.vz > 0.1:
            flight_state = 'CLIMBING (升空中)'
        else:
            flight_state = 'MANEUVERING'

        arm_badge = '\033[1;32mARMED\033[0m' if self.is_armed else '\033[1;31mDISARMED\033[0m'
        ekf_badge = '\033[1;32mEKF_OK\033[0m' if self.ekf_healthy else '\033[1;31mEKF_WAIT\033[0m'
        imu_badge = '\033[1;32mBMI270_OK\033[0m' if self.has_imu else '\033[1;33mNO_IMU\033[0m'
        output.append(
            f' 📡 系統狀態: {status_color}{flight_state}\033[0m | '
            f'FSM: \033[1;35m{self.fsm_state_str}\033[0m | '
            f'{arm_badge} | {ekf_badge} | {imu_badge} | '
            f'Odom: \033[1;33m{int(self.odom_freq):3d} Hz\033[0m'
        )
        output.append(
            f' ⚙️  馬達狀態: \033[1;36m{self.spool_state_str}\033[0m | '
            f'導航誤差: 距目標 \033[1;33m{self.dist_to_target:.2f}m\033[0m '
            f'(L1 XTE=\033[1;32m{self.cross_track_error:.2f}m\033[0m) | '
            f'風場補償: ({self.wind_acc_x:+.2f}, {self.wind_acc_y:+.2f}) m/s²'
        )

        # 若有實體電池或 USB 供電狀態資料，顯示即時電量儀表
        if self.has_battery:
            if self.battery_present:
                raw_pct = (
                    self.battery_percentage * 100.0
                    if self.battery_percentage <= 1.0
                    else self.battery_percentage
                )
                bat_pct = max(0.0, min(100.0, raw_pct))
                bat_bar = self.progress_bar(bat_pct, max_val=100.0, length=16)
                bat_color = '\033[1;32m' if bat_pct > 25.0 else '\033[1;31m'
                output.append(
                    f' 🔋 實體電池: {bat_color}{self.battery_voltage:5.2f} V\033[0m '
                    f'({self.battery_current:4.1f} A) {bat_bar}  |  '
                    f'模式: \033[1;35m{self.flight_mode_str}\033[0m'
                )
            else:
                output.append(
                    ' 🔋 供電狀態: \033[1;33mUSB Type-C 供電 / 未接動力電池 (NO_BAT)\033[0m'
                    f'  |  模式: \033[1;35m{self.flight_mode_str}\033[0m'
                )

        output.append(sub_sep)

        # 1. 空間位置與高度狀態
        output.append('\033[1;33m[1. 空間位置與垂直定高 (Position & Altitude)]\033[0m')
        alt_bar = self.progress_bar(self.z, max_val=3.0, length=20)
        output.append(
            f'  高度 (Z)   : \033[1;32m{self.z:6.3f} m\033[0m / '
            f'目標 {self.target_z:4.1f} m  {alt_bar}'
        )
        output.append(
            f'  垂直爬升率 : \033[1;37m{self.vz:+6.3f} m/s\033[0m   |  '
            f'高度誤差 : \033[1;35m{self.target_z - self.z:+6.3f} m\033[0m'
        )
        horiz_speed = math.sqrt(self.vx**2 + self.vy**2)
        output.append(
            f'  平面位置   : X={self.x:+6.3f} m, Y={self.y:+6.3f} m  |  '
            f'地速: {horiz_speed:5.2f} m/s'
        )
        output.append(sub_sep)

        # 2. 空間環境感測與邊界約束 (Spatial Geofence Sensors)
        df, db, dl, dr, dt, dbot = self.spatial_distances
        output.append('\033[1;33m[2. 🛡️ 軟體空間感知與虛擬安全邊界雷達 (Virtual Spatial Sensors)]\033[0m')
        output.append('  空間範圍限制 : X∈[-4.0, +4.0]m, Y∈[-4.0, +4.0]m, Z∈[0.35, 6.0]m')
        output.append(
            f'  前向: \033[1;36m{df:4.2f} m\033[0m | 後向: \033[1;36m{db:4.2f} m\033[0m | '
            f'左側: \033[1;36m{dl:4.2f} m\033[0m | 右側: \033[1;36m{dr:4.2f} m\033[0m'
        )
        output.append(
            f'  頂部: \033[1;36m{dt:4.2f} m\033[0m | 底部: \033[1;36m{dbot:4.2f} m\033[0m'
        )
        output.append(sub_sep)

        # 3. 姿態與角速度 (Attitude & Angular Rates)
        if self.has_odom:
            att_source = 'Odom/EKF'
        elif self.has_ardupilot_attitude or self.has_imu:
            att_source = 'MAVLink/IMU'
        else:
            att_source = 'Wait'
        output.append(
            f'\033[1;33m[3. 機體姿態儀 (Attitude Indicator - RPY | 來源: {att_source})]\033[0m'
        )
        output.append(
            f'  滾轉 (Roll)  : \033[1;36m{self.roll:+6.2f}°\033[0m '
            f'(目標: {self.target_roll:+4.1f}°)  |  角速度: {self.roll_rate:+6.1f}°/s'
        )
        output.append(
            f'  俯仰 (Pitch) : \033[1;36m{self.pitch:+6.2f}°\033[0m '
            f'(目標: {self.target_pitch:+4.1f}°)  |  角速度: {self.pitch_rate:+6.1f}°/s'
        )
        output.append(
            f'  航向 (Yaw)   : \033[1;36m{self.yaw:+6.2f}°\033[0m '
            f'(偏航率: {self.yaw_rate:+5.1f}°/s)'
        )
        if self.has_imu:
            output.append('  🧭 板載 BMI270 IMU 實時讀數 (50Hz):')
            output.append(
                f'     線加速度 (m/s²): Ax=\033[1;32m{self.imu_ax:+6.2f}\033[0m, '
                f'Ay=\033[1;32m{self.imu_ay:+6.2f}\033[0m, '
                f'Az=\033[1;32m{self.imu_az:+6.2f}\033[0m (靜止重力基準 ≈ +9.81)'
            )
            output.append(
                f'     陀螺儀角速度 (°/s): Gx=\033[1;37m{self.imu_gx:+6.1f}\033[0m, '
                f'Gy=\033[1;37m{self.imu_gy:+6.1f}\033[0m, '
                f'Gz=\033[1;37m{self.imu_gz:+6.1f}\033[0m'
            )
        output.append(sub_sep)

        # 4. 馬達推力、轉速與油門百分比 (Motor Telemetry)
        eff_motors, total_thrust = self.get_effective_motor_thrusts()
        if self.has_motors:
            src_tag = 'Direct Mixer'
        elif self.has_ardupilot_motors:
            src_tag = 'H7V1 PWM (µs)'
        else:
            src_tag = 'FCU/Cmd Est.'
        output.append(f'\033[1;33m[4. 各軸馬達輸出與動力遙測 (Motor Dynamics - {src_tag})]\033[0m')
        pwms = self.ardupilot_motor_pwms if self.has_ardupilot_motors else [None] * 4
        motor_names = [
            ('M0 [前左 FL]', eff_motors[0], pwms[0]),
            ('M1 [後左 RL]', eff_motors[1], pwms[1]),
            ('M2 [後右 RR]', eff_motors[2], pwms[2]),
            ('M3 [前右 FR]', eff_motors[3], pwms[3]),
        ]

        for name, t, pwm in motor_names:
            rpm = self.calc_rpm(t)
            bar = self.progress_bar(
                t, max_val=max(4.0, self.learned_hover_thrust * 0.5), length=16
            )
            if pwm is not None:
                pct = max(0.0, min(100.0, (pwm - 1000.0) / 10.0))
                output.append(
                    f'  {name} : \033[1;32m{t:5.2f} N\033[0m | '
                    f'\033[1;33m{int(round(pwm)):4d} µs ({pct:4.1f}%)\033[0m | '
                    f'\033[1;37m{rpm:5d} RPM\033[0m {bar}'
                )
            else:
                output.append(
                    f'  {name} : \033[1;32m{t:5.2f} N\033[0m | '
                    f'\033[1;37m{rpm:5d} RPM\033[0m {bar}'
                )

        if self.has_odom or self.has_ardupilot_motors:
            twr = total_thrust / max(1.0, self.learned_hover_thrust)
        else:
            twr = 0.0
        output.append(
            f'  總推力合計 : \033[1;32m{total_thrust:6.2f} N\033[0m '
            f'(推重比 TWR: \033[1;33m{twr:4.2f}\033[0m / '
            f'線上學習懸停推力 {self.learned_hover_thrust:.2f} N)'
        )
        output.append(sep_line)
        output.append('\033[0;37m 按 Ctrl + C 即可退出儀表板監控\033[0m\n')

        sys.stdout.write('\n'.join(output))
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    dashboard = TelemetryDashboard()
    try:
        rclpy.spin(dashboard)
    except KeyboardInterrupt:
        # 退出時清空螢幕重置樣式
        sys.stdout.write('\033[0m\n儀表板監控已停止。\n')
        sys.stdout.flush()
    finally:
        dashboard.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
