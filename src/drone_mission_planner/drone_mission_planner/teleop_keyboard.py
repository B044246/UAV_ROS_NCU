#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
import math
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

        # 控制目標狀態 (按一下調整一步，長久保持直到煞車或微調)
        self.target_z = 2.0         # 預設起飛定高 2.0 公尺
        self.target_pitch_deg = 0.0 # 俯仰角 (前後，度)
        self.target_roll_deg = 0.0  # 滾轉角 (左右，度)
        self.target_yaw_rate_deg = 0.0 # 偏航角速度 (度/秒)
        self.last_key_action = "無 (懸停待命)"

        # 底層反饋與馬達
        self.motor_thrusts = [0.0, 0.0, 0.0, 0.0]
        self.cmd_thrust = 0.0
        self.odom_count = 0
        self.odom_freq = 0.0
        self.has_odom = False

        # 終端設定：進入真實 RAW 模式，徹底免按 Enter，即按即生效！
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)

        # 定時器：10Hz 執行鍵盤讀取與更新渲染儀表板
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

    def read_keys(self):
        """無阻塞讀取所有輸入緩衝區，支援單字元與 ANSI 序列"""
        keys = []
        while True:
            rlist, _, _ = select.select([self.fd], [], [], 0.0)
            if not rlist:
                break
            raw = os.read(self.fd, 32)
            if not raw:
                break
            
            # 處理 ANSI 方向鍵與特殊鍵
            if b'\x1b[A' in raw:
                keys.append('UP')
            elif b'\x1b[B' in raw:
                keys.append('DOWN')
            elif b'\x1b[D' in raw:
                keys.append('LEFT')
            elif b'\x1b[C' in raw:
                keys.append('RIGHT')
            else:
                # 逐字元解析一般鍵
                for b in raw:
                    if b == 3: # Ctrl + C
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
                    elif b in [ord(' '), ord('x'), ord('X')]:
                        keys.append('SPACE')
        return keys

    def handle_input(self):
        keys = self.read_keys()
        for key in keys:
            # 1. 平移前後 (Pitch) - 按一下調 +2.5° / -2.5°
            if key in ['W', 'UP']:
                self.target_pitch_deg = min(12.0, self.target_pitch_deg + 2.5)
                self.last_key_action = f"前進微調 -> Pitch {self.target_pitch_deg:+.1f}° [W/↑]"
            elif key in ['S', 'DOWN']:
                self.target_pitch_deg = max(-12.0, self.target_pitch_deg - 2.5)
                self.last_key_action = f"後退微調 -> Pitch {self.target_pitch_deg:+.1f}° [S/↓]"
            
            # 2. 平移左右 (Roll) - 按一下調 -2.5° / +2.5°
            elif key in ['A', 'LEFT']:
                self.target_roll_deg = max(-12.0, self.target_roll_deg - 2.5)
                self.last_key_action = f"左移微調 -> Roll {self.target_roll_deg:+.1f}° [A/←]"
            elif key in ['D', 'RIGHT']:
                self.target_roll_deg = min(12.0, self.target_roll_deg + 2.5)
                self.last_key_action = f"右移微調 -> Roll {self.target_roll_deg:+.1f}° [D/→]"
            
            # 3. 高度升降 (R 升 / F 降) - 按一下調 +0.2m / -0.2m
            elif key == 'R':
                self.target_z = min(10.0, self.target_z + 0.2)
                self.last_key_action = f"調高高度 -> {self.target_z:.1f} m [R]"
            elif key == 'F':
                self.target_z = max(0.4, self.target_z - 0.2)
                self.last_key_action = f"調低高度 -> {self.target_z:.1f} m [F]"

            # 4. 偏航轉向 (Q 左轉 / E 右轉) - 按一下調 +15°/s / -15°/s
            elif key == 'Q':
                self.target_yaw_rate_deg = min(60.0, self.target_yaw_rate_deg + 15.0)
                self.last_key_action = f"左轉偏航 -> YawRate {self.target_yaw_rate_deg:+.1f}°/s [Q]"
            elif key == 'E':
                self.target_yaw_rate_deg = max(-60.0, self.target_yaw_rate_deg - 15.0)
                self.last_key_action = f"右轉偏航 -> YawRate {self.target_yaw_rate_deg:+.1f}°/s [E]"

            # 5. 急停煞車 / 姿態歸零水平懸停
            elif key == 'SPACE':
                self.target_pitch_deg = 0.0
                self.target_roll_deg = 0.0
                self.target_yaw_rate_deg = 0.0
                self.last_key_action = "煞車回正水平懸停 [Space/X]"

        # 發布指令至 /teleop_cmd (轉為弧度制)
        twist = Twist()
        twist.linear.x = float(math.radians(self.target_pitch_deg))
        twist.linear.y = float(math.radians(self.target_roll_deg))
        twist.linear.z = float(self.target_z) # 目標高度
        twist.angular.z = float(math.radians(self.target_yaw_rate_deg))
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
            flight_state = "ON GROUND / STANDBY (地面待機)"
        elif abs(self.z - self.target_z) < 0.15 and abs(self.vz) < 0.1 and abs(self.target_pitch_deg) < 0.1 and abs(self.target_roll_deg) < 0.1:
            flight_state = "STEADY HOVER (定高懸停中)"
        elif self.vz > 0.1:
            flight_state = "CLIMBING (爬升中)"
        elif self.vz < -0.1:
            flight_state = "DESCENDING (下降中)"
        else:
            flight_state = "MANEUVERING (巡航機動中)"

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
        output.append("\033[1;33m[2. 機體姿態儀 (Attitude Indicator - RPY)]\033[0m")
        output.append(f"  滾轉 (Roll)  : \033[1;36m{self.roll:+6.2f}°\033[0m (目標: \033[1;35m{self.target_roll_deg:+4.1f}°\033[0m)  |  角速度: {self.roll_rate:+6.1f}°/s")
        output.append(f"  俯仰 (Pitch) : \033[1;36m{self.pitch:+6.2f}°\033[0m (目標: \033[1;35m{self.target_pitch_deg:+4.1f}°\033[0m)  |  角速度: {self.pitch_rate:+6.1f}°/s")
        output.append(f"  航向 (Yaw)   : \033[1;36m{self.yaw:+6.2f}°\033[0m (目標偏航率: \033[1;35m{self.target_yaw_rate_deg:+4.1f}°/s\033[0m)")
        output.append("\033[0;34m------------------------------------------------------------------------\033[0m")

        # 3. 馬達推力、轉速與動力遙測 (Motor Dynamics)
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

        # 4. 鍵盤微調目標狀態與即時操控指南
        output.append("\033[1;33m[4. 🎮 鍵盤微調目標狀態 (按一下即調整，免按 Enter！)]\033[0m")
        output.append(f"  最新操作動作 : \033[1;32;40m {self.last_key_action} \033[0m")
        output.append(f"  目標俯仰 Pitch : \033[1;35m{self.target_pitch_deg:+5.1f}°\033[0m  (\033[1;37mW / ↑\033[0m 前傾 +2.5°, \033[1;37mS / ↓\033[0m 後仰 -2.5°)")
        output.append(f"  目標滾轉 Roll  : \033[1;35m{self.target_roll_deg:+5.1f}°\033[0m  (\033[1;37mA / ←\033[0m 左傾 -2.5°, \033[1;37mD / →\033[0m 右傾 +2.5°)")
        output.append(f"  目標高度 Alt   : \033[1;36m{self.target_z:5.1f} m\033[0m  (\033[1;37mR\033[0m 上升 +0.2m, \033[1;37mF\033[0m 下降 -0.2m)")
        output.append(f"  目標偏航 YawRate: \033[1;35m{self.target_yaw_rate_deg:+5.1f}°/s\033[0m(\033[1;37mQ\033[0m 逆時針左轉 +15°, \033[1;37mE\033[0m 順時針右轉 -15°)")
        output.append("  \033[1;33m[Space (空白鍵) 或 X]\033[0m : 煞車！姿態立即歸零定高懸停")
        output.append("  \033[1;31m[Ctrl + C]\033[0m : 退出遙控")
        output.append("\033[1;36m========================================================================\033[0m")

        sys.stdout.write("\r" + "\n\r".join(output) + "\r\n")
        sys.stdout.flush()

    def cleanup(self):
        # 恢復終端機原始設定
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
        sys.stdout.write("\033[0m\r\n遙控與儀表板已安全關閉。\r\n")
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
