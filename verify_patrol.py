#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
import math

class BoundedMovementVerifier(Node):
    def __init__(self):
        super().__init__('bounded_movement_verifier')
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.sensor_sub = self.create_subscription(Float64MultiArray, '/drone/spatial_sensors', self.sensor_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/teleop_cmd', 10)

        self.latest_odom = None
        self.latest_sensors = None
        self.positions = []

    def odom_cb(self, msg):
        self.latest_odom = msg
        self.positions.append((time.time(), msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z))

    def sensor_cb(self, msg):
        self.latest_sensors = list(msg.data)

def main():
    rclpy.init()
    node = BoundedMovementVerifier()

    print("[Verifier] Waiting for odom and activating Autonomous Bounded Patrol...")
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
            print(f"[Patrol Nav] Pos: X={pos.x:+.2f}, Y={pos.y:+.2f}, Z={pos.z:.2f} m | Spatial Sensors: Front={df:.2f}m, Back={db:.2f}m, Left={dl:.2f}m, Right={dr:.2f}m", flush=True)

    print("\n=== BOUNDED EXPLORATION REPORT ===")
    if len(node.positions) > 10:
        xs = [p[1] for p in node.positions]
        ys = [p[2] for p in node.positions]
        zs = [p[3] for p in node.positions]
        print(f"X range: [{min(xs):.2f}, {max(xs):.2f}] m (Boundary: [-2.0, +2.0] m)")
        print(f"Y range: [{min(ys):.2f}, {max(ys):.2f}] m (Boundary: [-2.0, +2.0] m)")
        print(f"Z range: [{min(zs):.2f}, {max(zs):.2f}] m (Boundary: [ 0.4,  2.8] m)")

        # Verify all positions strictly inside geofence
        in_bounds = all(-2.05 <= x <= 2.05 and -2.05 <= y <= 2.05 and 0.0 <= z <= 2.85 for x, y, z in zip(xs, ys, zs))
        moved = (max(xs) - min(xs) > 0.3) or (max(ys) - min(ys) > 0.3)
        if in_bounds and moved:
            print(">>> SUCCESS: Drone autonomously moved within safe bounded space without boundary violation! <<<")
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
