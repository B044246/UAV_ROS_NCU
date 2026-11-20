#!/usr/bin/env python3
"""
H7V1 實機 <-> Gazebo Harmonic 3D 數位孿生同步節點 (gazebo_h7v1_twin.py)

功能：
1. 訂閱實體翔大 H7V1 飛控發布的 `/ardupilot/pose` (或 `/odom` 備援)。
2. 透過 `ros_gz_bridge` 橋接的 `/world/<world_name>/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`)
   以 30Hz 即時驅動 Gazebo 中的 1:1 ALAN X150 + H7V1 3D CAD 模型姿態與高度。
3. 自動基準高度偏移 (`base_altitude`, 預設 0.60 m) 與首幀氣壓高度歸零，確保裸板桌面測試傾斜機身時
   3D 模型懸浮於地面上方不穿模。
"""

import math
import subprocess
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose


class GazeboH7V1Twin(Node):
    def __init__(self):
        super().__init__('gazebo_h7v1_twin')

        self.declare_parameter('pose_topic', '/ardupilot/pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('world_name', 'empty')
        self.declare_parameter('model_name', 'quadrotor')
        self.declare_parameter('base_altitude', 0.60)
        self.declare_parameter('update_rate_hz', 30.0)
        self.declare_parameter('follow_position', True)
        self.declare_parameter('zero_alt_on_first_msg', True)
        self.declare_parameter('max_xy_m', 5.0)
        self.declare_parameter('tilt_translate', False)
        self.declare_parameter('tilt_deadzone_deg', 5.0)
        self.declare_parameter('tilt_speed_mps', 1.5)
        self.declare_parameter('auto_focus_camera', True)
        self.declare_parameter('headless', False)

        self.pose_topic = str(self.get_parameter('pose_topic').value).strip()
        self.odom_topic = str(self.get_parameter('odom_topic').value).strip()
        self.world_name = str(self.get_parameter('world_name').value).strip()
        self.model_name = str(self.get_parameter('model_name').value).strip()
        self.base_altitude = float(self.get_parameter('base_altitude').value)
        self.update_rate_hz = max(1.0, min(60.0, float(self.get_parameter('update_rate_hz').value)))
        self.follow_position = bool(self.get_parameter('follow_position').value)
        self.zero_alt_on_first_msg = bool(self.get_parameter('zero_alt_on_first_msg').value)
        self.max_xy_m = max(0.5, float(self.get_parameter('max_xy_m').value))
        self.tilt_translate = bool(self.get_parameter('tilt_translate').value)
        self.tilt_deadzone_rad = math.radians(max(0.0, float(self.get_parameter('tilt_deadzone_deg').value)))
        self.tilt_speed_mps = max(0.1, float(self.get_parameter('tilt_speed_mps').value))
        self.auto_focus_camera = bool(self.get_parameter('auto_focus_camera').value)
        self.headless = bool(self.get_parameter('headless').value)

        self.service_name = f'/world/{self.world_name}/set_pose'
        self.client = self.create_client(SetEntityPose, self.service_name)

        self.has_pose = False
        self.using_primary_pose = False
        self.initial_z = None
        self.px = 0.0
        self.py = 0.0
        self.pz = 0.0
        self.virt_x = 0.0
        self.virt_y = 0.0
        self.last_step_time = None
        self.qx = 0.0
        self.qy = 0.0
        self.qz = 0.0
        self.qw = 1.0

        self.in_flight = False
        self.synced_once = False
        self._waiting_srv_logged = False

        self.pose_sub = self.create_subscription(
            PoseStamped, self.pose_topic, self.pose_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )

        self.timer = self.create_timer(1.0 / self.update_rate_hz, self.sync_step)
        mode_desc = '體感傾斜平移 (tilt_translate=True)' if self.tilt_translate else '實機位置+姿態同步 (tilt_translate=False)'
        self.get_logger().info(
            f'🛸 [Gazebo Digital Twin] 已啟動：{self.pose_topic} -> {self.service_name} '
            f'(model={self.model_name}, base_z={self.base_altitude:.2f}m, {self.update_rate_hz:.0f}Hz, {mode_desc})'
        )

    @staticmethod
    def _normalize_quat(qx: float, qy: float, qz: float, qw: float):
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if not math.isfinite(norm) or norm < 1e-6:
            return 0.0, 0.0, 0.0, 1.0
        return qx / norm, qy / norm, qz / norm, qw / norm

    @staticmethod
    def _quat_to_euler(qx: float, qy: float, qz: float, qw: float):
        """Convert ENU/FLU quaternion to (roll, pitch, yaw) in radians."""
        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def _update_pose(self, x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float):
        if self.zero_alt_on_first_msg and self.initial_z is None and math.isfinite(z):
            self.initial_z = z
        z_rel = (z - self.initial_z) if (self.zero_alt_on_first_msg and self.initial_z is not None) else z
        if not math.isfinite(z_rel):
            z_rel = 0.0

        nx, ny, nz, nw = self._normalize_quat(float(qx), float(qy), float(qz), float(qw))

        if self.tilt_translate:
            cx, cy = self.virt_x, self.virt_y
        elif self.follow_position:
            cx = max(-self.max_xy_m, min(self.max_xy_m, float(x) if math.isfinite(x) else 0.0))
            cy = max(-self.max_xy_m, min(self.max_xy_m, float(y) if math.isfinite(y) else 0.0))
        else:
            cx, cy = 0.0, 0.0

        cz = max(0.15, min(10.0, self.base_altitude + z_rel))

        self.px, self.py, self.pz = cx, cy, cz
        self.qx, self.qy, self.qz, self.qw = nx, ny, nz, nw
        self.has_pose = True

    def pose_callback(self, msg: PoseStamped):
        self.using_primary_pose = True
        p = msg.pose.position
        q = msg.pose.orientation
        self._update_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def odom_callback(self, msg: Odometry):
        if self.using_primary_pose:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._update_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def sync_step(self):
        if not self.has_pose or self.in_flight:
            return
        if not self.client.service_is_ready():
            if not self._waiting_srv_logged:
                self.get_logger().info(f'⏳ 等待 Gazebo Pose 服務就緒 ({self.service_name})...')
                self._waiting_srv_logged = True
            return

        if self.tilt_translate:
            now = time.monotonic()
            dt = (now - self.last_step_time) if self.last_step_time is not None else (1.0 / self.update_rate_hz)
            dt = max(0.0, min(0.1, dt))
            self.last_step_time = now

            roll, pitch, yaw = self._quat_to_euler(self.qx, self.qy, self.qz, self.qw)
            pitch_eff = (pitch - math.copysign(self.tilt_deadzone_rad, pitch)) if abs(pitch) > self.tilt_deadzone_rad else 0.0
            roll_eff = (roll - math.copysign(self.tilt_deadzone_rad, roll)) if abs(roll) > self.tilt_deadzone_rad else 0.0

            vx_body = self.tilt_speed_mps * math.sin(pitch_eff)
            vy_body = -self.tilt_speed_mps * math.sin(roll_eff)
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            vx_world = vx_body * cos_y - vy_body * sin_y
            vy_world = vx_body * sin_y + vy_body * cos_y

            self.virt_x = max(-self.max_xy_m, min(self.max_xy_m, self.virt_x + vx_world * dt))
            self.virt_y = max(-self.max_xy_m, min(self.max_xy_m, self.virt_y + vy_world * dt))
            self.px = self.virt_x
            self.py = self.virt_y

        req = SetEntityPose.Request()
        req.entity = Entity(name=self.model_name, type=Entity.MODEL)
        req.pose.position.x = self.px
        req.pose.position.y = self.py
        req.pose.position.z = self.pz
        req.pose.orientation.x = self.qx
        req.pose.orientation.y = self.qy
        req.pose.orientation.z = self.qz
        req.pose.orientation.w = self.qw

        self.in_flight = True
        fut = self.client.call_async(req)
        fut.add_done_callback(self._on_pose_response)

    def _focus_gui_camera(self, target_x: float, target_y: float, target_z: float):
        """將 Gazebo GUI 鏡頭自動對焦至 15cm 微型機身斜上方近景，避免預設 (-6, 0, 6) 視角過遠"""
        cam_x = target_x - 0.45
        cam_y = target_y - 0.35
        cam_z = target_z + 0.40
        req = (
            f'pose: {{ position: {{ x: {cam_x:.3f} y: {cam_y:.3f} z: {cam_z:.3f} }} '
            f'orientation: {{ x: -0.09 y: 0.22 z: 0.34 w: 0.91 }} }}'
        )
        for _ in range(4):
            try:
                res = subprocess.run(
                    [
                        'gz', 'service', '-s', '/gui/move_to/pose',
                        '--reqtype', 'gz.msgs.GUICamera',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1500',
                        '--req', req,
                    ],
                    capture_output=True,
                    text=True,
                    timeout=3.0,
                )
                if res.returncode == 0 and 'true' in res.stdout.lower():
                    return
            except Exception:
                pass
            time.sleep(0.8)

    def _on_pose_response(self, fut):
        self.in_flight = False
        try:
            res = fut.result()
            if res and res.success and not self.synced_once:
                self.synced_once = True
                self.get_logger().info(
                    f'✅ Gazebo 3D 數位孿生模型 ({self.model_name}) 已與 H7V1 姿態即時連動！'
                )
                if self.auto_focus_camera and not self.headless:
                    threading.Thread(
                        target=self._focus_gui_camera,
                        args=(self.px, self.py, self.pz),
                        daemon=True,
                    ).start()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GazeboH7V1Twin()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
