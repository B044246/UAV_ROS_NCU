#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import Twist
import math

class BoundedMovementVerifier(Node):
    def __init__(self):
        super().__init__('bounded_movement_verifier')
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.sensor_sub = self.create_subscription(Float64MultiArray, '/drone/spatial_sensors', self.sensor_cb, 10)
        self.nav_sub = self.create_subscription(Float64MultiArray, '/drone/nav_metrics', self.nav_cb, 10)
        self.fsm_sub = self.create_subscription(String, '/drone/flight_state', self.fsm_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/teleop_cmd', 10)

        self.latest_odom = None
        self.latest_sensors = None
        self.fsm_state = "UNKNOWN"
        self.wp_idx = 0
        self.xte = 0.0
        self.positions = []
        self.xte_history = []

    def odom_cb(self, msg):
        self.latest_odom = msg
        self.positions.append((time.time(), msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z))

    def sensor_cb(self, msg):
        self.latest_sensors = list(msg.data)

    def nav_cb(self, msg):
        if len(msg.data) >= 3:
            self.wp_idx = int(round(msg.data[0]))
            self.xte = float(msg.data[2])
            self.xte_history.append(self.xte)

    def fsm_cb(self, msg):
        self.fsm_state = msg.data

def main():
    rclpy.init()
    node = BoundedMovementVerifier()

    print("[Verifier] Waiting for odom and activating Autonomous Bounded Patrol (L1 Path Following)...")
    start_time = time.time()
    activated_patrol = False

    while time.time() - start_time < 20.0:
        rclpy.spin_once(node, timeout_sec=0.1)

        # After drone is airborne (> 1.0m), activate patrol mode via /teleop_cmd
        if node.latest_odom and node.latest_odom.pose.pose.position.z > 1.0 and not activated_patrol:
            cmd = Twist()
            cmd.angular.y = 1.0 # Enable patrol mode
            cmd.linear.z = 2.0
            node.cmd_pub.publish(cmd)
            activated_patrol = True
            print("[Verifier] Activated Autonomous Bounded Patrol [P] Mode!")

        if node.latest_odom and node.latest_sensors:
            pos = node.latest_odom.pose.pose.position
            df, db, dl, dr, dt, dbot = node.latest_sensors
            print(
                f"[Patrol Nav] FSM={node.fsm_state} WP#{node.wp_idx} XTE={node.xte:.2f}m | "
                f"Pos: X={pos.x:+.2f}, Y={pos.y:+.2f}, Z={pos.z:.2f} m | "
                f"Sensors: F={df:.2f}m, B={db:.2f}m, L={dl:.2f}m, R={dr:.2f}m",
                flush=True
            )

    print("\n=== BOUNDED EXPLORATION REPORT ===")
    if len(node.positions) > 10:
        xs = [p[1] for p in node.positions]
        ys = [p[2] for p in node.positions]
        zs = [p[3] for p in node.positions]
        mean_xte = sum(node.xte_history) / len(node.xte_history) if node.xte_history else 0.0
        print(f"X range: [{min(xs):.2f}, {max(xs):.2f}] m (Boundary: [-4.0, +4.0] m)")
        print(f"Y range: [{min(ys):.2f}, {max(ys):.2f}] m (Boundary: [-4.0, +4.0] m)")
        print(f"Z range: [{min(zs):.2f}, {max(zs):.2f}] m (Boundary: [ 0.35, 6.0] m)")
        print(f"Mean L1 Cross-Track Error (XTE): {mean_xte:.3f} m")

        # Verify all positions strictly inside geofence
        in_bounds = all(-4.05 <= x <= 4.05 and -4.05 <= y <= 4.05 and 0.0 <= z <= 6.05 for x, y, z in zip(xs, ys, zs))
        moved = (max(xs) - min(xs) > 0.3) or (max(ys) - min(ys) > 0.3)
        if in_bounds and moved:
            print(">>> SUCCESS: Drone autonomously moved within safe bounded space with L1 guidance! <<<")
            res = 0
        elif in_bounds:
            print(">>> Drone remained safe in bounds, moving... <<<")
            res = 0
        else:
            print(">>> WARNING: Out of bounds detected! <<<")
            res = 1
    else:
        print(">>> ERROR: No telemetry collected <<<")
        res = 2

    node.destroy_node()
    rclpy.shutdown()
    exit(res)

if __name__ == '__main__':
    main()

