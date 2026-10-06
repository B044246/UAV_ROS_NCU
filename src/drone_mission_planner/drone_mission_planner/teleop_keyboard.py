#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
import math
import time
import sys
import os
import tty
import termios
import select

class DroneTeleopHUD(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')

        # 1. 發布鍵盤遙控指令給導航規劃大腦
        self.cmd_pub = self.create_publisher(Twist, '/teleop_cmd', 10)

        # 2. 訂閱真實里程計 (高度、速度、四元數姿態)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 3. 訂閱底層控制器輸出的 4 顆馬達推力
        self.motor_sub = self.create_subscription(
            Float64MultiArray, '/velocity_controller/commands', self.motor_callback, 10)

        # 4. 訂閱底層接收到的姿態指令
        self.att_sub = self.create_subscription(
            Twist, '/cmd_attitude', self.att_callback, 10)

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
        self.target_z = 2.0
        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw_rate = 0.0
        self.last_action_desc = "待機 / 懸停 (HOVER)"
        self.last_move_key_time = 0.0

        # 底層反饋與馬達
        self.motor_thrusts = [0.0, 0.0, 0.0, 0.0]
        self.cmd_thrust = 0.0
        self.last_odom_time = 0.0
        self.odom_count = 0
        self.odom_freq = 0.0
        self.has_odom = False

        # 終端設定 (cbreak 模式)
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

        # 定時器：10Hz 處理鍵盤輸入與渲染儀表板
        self.timer = self.create_timer(0.1, self.loop_callback)
        # 1Hz 統計 Odom 頻率
        self.freq_timer = self.create_timer(1.0, self.update_freq)

    def odom_callback(self, msg: Odometry):
        self.has_odom = True
        self.odom_count += 1
        pos = msg.pose.pose.position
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
            self.motor_thrusts = list(msg.data[:4])

    def att_callback(self, msg: Twist):
        self.cmd_thrust = msg.linear.z

    def update_freq(self):
        self.odom_freq = self.odom_count
        self.odom_count = 0

    def calc_rpm(self, thrust_n):
        """空氣動力學估算轉速: T = kt * (RPM)^2, kt ≈ 1.2e-7 N/(RPM)^2"""
        if thrust_n <= 0.001:
            return 0
        kt = 1.2e-7
        rpm = math.sqrt(max(0.0, thrust_n) / kt)
        return int(round(rpm))

    def progress_bar(self, val, max_val=6.0, length=18):
        """繪製平滑文字長條圖"""
        ratio = max(0.0, min(1.0, val / max_val))
        filled = int(round(length * ratio))
        bar = "█" * filled + "░" * (length - filled)
        percent = ratio * 100.0
        return f"[{bar}] {percent:5.1f}%"

    def read_keyboard(self):
        """非阻塞讀取按鍵輸入並支援 ANSI 轉義序列"""
        rlist, _, _ = select.select([self.fd], [], [], 0.02)
        if not rlist:
            return None
        
        raw = os.read(self.fd, 32)
        if not raw:
            return None

        # 判斷特殊鍵或常規按鍵
        # Page Up
        if raw in [b'\x1b[5~']:
            return 'PGUP'
        # Page Down
        if raw in [b'\x1b[6~']:
            return 'PGDN'
        # Home
        if raw in [b'\x1b[H', b'\x1b[1~', b'\x1bOH', b'\x1b[7~']:
            return 'HOME'
        # End
        if raw in [b'\x1b[F', b'\x1b[4~', b'\x1bOF', b'\x1b[8~']:
            return 'END'
        # 方向鍵
        if raw == b'\x1b[A': # Up
            return 'UP'
        if raw == b'\x1b[B': # Down
            return 'DOWN'
        if raw == b'\x1b[D': # Left
            return 'LEFT'
        if raw == b'\x1b[C': # Right
            return 'RIGHT'

        # 單字符按鍵
        try:
            char = raw.decode('utf-8', errors='ignore')
            return char
        except Exception:
            return None

    def handle_input(self):
        key = self.read_keyboard()
        now = time.time()

        if key is not None:
            # 前進 (Pitch 向前傾)
            if key in ['w', 'W', 'UP']:
                self.target_pitch = 0.15 # ~8.6度
                self.last_action_desc = "前進 (Forward [W])"
                self.last_move_key_time = now
            # 後退 (Pitch 向後仰)
            elif key in ['s', 'S', 'DOWN']:
                self.target_pitch = -0.15
                self.last_action_desc = "後退 (Backward [S])"
                self.last_move_key_time = now
            # 左移 (Roll 向左傾)
            elif key in ['a', 'A', 'LEFT']:
                self.target_roll = -0.15
                self.last_action_desc = "左移 (Left [A])"
                self.last_move_key_time = now
            # 右移 (Roll 向右傾)
            elif key in ['d', 'D', 'RIGHT']:
                self.target_roll = 0.15
                self.last_action_desc = "右移 (Right [D])"
                self.last_move_key_time = now
            # 高度增加
            elif key in ['PGUP', 'r', 'R']:
                self.target_z = min(10.0, self.target_z + 0.2)
                self.last_action_desc = f"調高高度 -> {self.target_z:.1f} m [PgUp/R]"
            # 高度降低
            elif key in ['PGDN', 'f', 'F']:
                self.target_z = max(0.4, self.target_z - 0.2)
                self.last_action_desc = f"調低高度 -> {self.target_z:.1f} m [PgDn/F]"
            # 偏航 (逆時針轉向 CCW)
            elif key in ['HOME', 'q', 'Q']:
                self.target_yaw_rate = 0.6 # ~34 deg/s
                self.last_action_desc = "左偏航轉向 CCW [Home/Q]"
                self.last_move_key_time = now
            # 偏航 (順時針轉向 CW)
            elif key in ['END', 'e', 'E']:
                self.target_yaw_rate = -0.6
                self.last_action_desc = "右偏航轉向 CW [End/E]"
                self.last_move_key_time = now
            # 急停 / 煞車回正
            elif key in [' ', 'x', 'X']:
                self.target_pitch = 0.0
                self.target_roll = 0.0
                self.target_yaw_rate = 0.0
                self.last_action_desc = "煞車回正懸停 [Space/X]"
            elif key == '\x03': # Ctrl+C
                raise KeyboardInterrupt
        else:
            # 超過 0.4 秒未按移動鍵，自動回正姿態維持平穩懸停 (Auto-leveling)
            if now - self.last_move_key_time > 0.4:
                self.target_pitch = 0.0
                self.target_roll = 0.0
                self.target_yaw_rate = 0.0
                if "Forward" in self.last_action_desc or "Backward" in self.last_action_desc or \
                   "Left" in self.last_action_desc or "Right" in self.last_action_desc or "偏航" in self.last_action_desc:
                    self.last_action_desc = "懸停維持中 (Auto-Hovered)"

        # 發布指令至 /teleop_cmd
        twist = Twist()
        twist.linear.x = float(self.target_pitch)
        twist.linear.y = float(self.target_roll)
        twist.linear.z = float(self.target_z) # 絕對目標高度
        twist.angular.z = float(self.target_yaw_rate)
        self.cmd_pub.publish(twist)

    def loop_callback(self):
        self.handle_input()
        self.render_dashboard()

    def render_dashboard(self):
        output = []
        # ANSI 清除螢幕並重設游標至左上角
        output.append("\033[2J\033[H")
        
        # 標題欄
        output.append("\033[1;36m========================================================================\033[0m")
        output.append("\033[1;37;44m     🛸 NCU UAV TELEMETRY & KEYBOARD TELEOP HUD - ROS 2 JAZZY          \033[0m")
        output.append("\033[1;36m========================================================================\033[0m")

        # 系統狀態與通訊
        status_color = "\033[1;32m" if self.has_odom else "\033[1;31m"
        flight_state = "UNKNOWN"
        if not self.has_odom:
            flight_state = "DISCONNECTED"
        elif self.z < 0.15:
            flight_state = "ON GROUND / STANDBY (待機中)"
        elif abs(self.z - self.target_z) < 0.15 and abs(self.vz) < 0.1:
            flight_state = "STEADY HOVER (定高懸停中)"
        elif self.vz > 0.1:
            flight_state = "CLIMBING (爬升中)"
        elif self.vz < -0.1:
            flight_state = "DESCENDING (下降中)"
        else:
            flight_state = "MANEUVERING (機動飛行中)"

        output.append(f" 📡 系統狀態: {status_color}{flight_state}\033[0m  |  Odom 頻率: \033[1;33m{int(self.odom_freq):3d} Hz\033[0m  |  總重: 1.20 kg (11.77 N)")
        output.append("\033[0;34m------------------------------------------------------------------------\033[0m")

        # 1. 空間位置與高度狀態
        output.append("\033[1;33m[1. 空間位置與垂直定高 (Position & Altitude)]\033[0m")
        alt_bar = self.progress_bar(self.z, max_val=max(3.0, self.target_z + 0.5), length=20)
        output.append(f"  高度 (Z)   : \033[1;32m{self.z:6.3f} m\033[0m / 目標 \033[1;36m{self.target_z:4.1f} m\033[0m  {alt_bar}")
        output.append(f"  垂直爬升率 : \033[1;37m{self.vz:+6.3f} m/s\033[0m   |  高度誤差 : \033[1;35m{self.target_z - self.z:+6.3f} m\033[0m")
        horiz_speed = math.sqrt(self.vx**2 + self.vy**2)
        output.append(f"  平面位置   : X={self.x:+6.3f} m, Y={self.y:+6.3f} m  |  地速: {horiz_speed:5.2f} m/s")
        output.append("\033[0;34m------------------------------------------------------------------------\033[0m")

        # 2. 姿態與角速度 (Attitude & Angular Rates)
        target_pitch_deg = math.degrees(self.target_pitch)
        target_roll_deg = math.degrees(self.target_roll)
        target_yaw_rate_deg = math.degrees(self.target_yaw_rate)

        output.append("\033[1;33m[2. 機體姿態儀 (Attitude Indicator - RPY)]\033[0m")
        output.append(f"  滾轉 (Roll)  : \033[1;36m{self.roll:+6.2f}°\033[0m (目標: \033[1;35m{target_roll_deg:+4.1f}°\033[0m)  |  角速度: {self.roll_rate:+6.1f}°/s")
        output.append(f"  俯仰 (Pitch) : \033[1;36m{self.pitch:+6.2f}°\033[0m (目標: \033[1;35m{target_pitch_deg:+4.1f}°\033[0m)  |  角速度: {self.pitch_rate:+6.1f}°/s")
        output.append(f"  航向 (Yaw)   : \033[1;36m{self.yaw:+6.2f}°\033[0m (目標偏航率: \033[1;35m{target_yaw_rate_deg:+4.1f}°/s\033[0m)")
        output.append("\033[0;34m------------------------------------------------------------------------\033[0m")

        # 3. 馬達推力、轉速與油門百分比 (Motor Telemetry)
        output.append("\033[1;33m[3. 各軸馬達輸出與動力遙測 (Motor Dynamics)]\033[0m")
        motor_names = [
            ("M0 [前左 FL]", self.motor_thrusts[0]),
            ("M1 [後左 RL]", self.motor_thrusts[1]),
            ("M2 [後右 RR]", self.motor_thrusts[2]),
            ("M3 [前右 FR]", self.motor_thrusts[3]),
        ]

        total_thrust = sum(self.motor_thrusts)
        for name, t in motor_names:
            rpm = self.calc_rpm(t)
            bar = self.progress_bar(t, max_val=5.0, length=18)
            output.append(f"  {name} : \033[1;32m{t:5.2f} N\033[0m | \033[1;37m{rpm:5d} RPM\033[0m {bar}")

        twr = total_thrust / 11.77 if self.has_odom else 0.0
        output.append(f"  總推力合計 : \033[1;32m{total_thrust:6.2f} N\033[0m (推重比 TWR: \033[1;33m{twr:4.2f}\033[0m / 懸停需 11.77 N)")
        output.append("\033[0;34m------------------------------------------------------------------------\033[0m")

        # 4. 即時鍵盤遙控操作指南與狀態
        output.append("\033[1;33m[4. 🎮 即時鍵盤控制 (Live Interactive Teleop)]\033[0m")
        output.append(f"  當前遙控動作 : \033[1;32;40m {self.last_action_desc} \033[0m")
        output.append("  \033[1;37m[W / S]\033[0m 或 \033[1;37m[↑ / ↓]\033[0m : 前進 / 後退 (Pitch ±8.6°)")
        output.append("  \033[1;37m[A / D]\033[0m 或 \033[1;37m[← / →]\033[0m : 左移 / 右移 (Roll ±8.6°)")
        output.append("  \033[1;37m[PgUp / PgDn]\033[0m 或 \033[1;37m[R / F]\033[0m : 調高 / 調低目標高度 (±0.2m)")
        output.append("  \033[1;37m[Home / End]\033[0m  或 \033[1;37m[Q / E]\033[0m : 逆時針(左)偏航 / 順時針(右)偏航")
        output.append("  \033[1;37m[Space (空白鍵) 或 X]\033[0m : 煞車回正水平懸停  |  \033[1;31m[Ctrl + C]\033[0m : 退出")
        output.append("\033[1;36m========================================================================\033[0m")

        sys.stdout.write("\n".join(output))
        sys.stdout.flush()

    def cleanup(self):
        # 恢復終端機原始設定
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
        sys.stdout.write("\033[0m\n遙控與儀表板已關閉。\n")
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
