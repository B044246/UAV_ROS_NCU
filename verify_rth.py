#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import Twist

class RTHVerifier(Node):
    def __init__(self):
        super().__init__('rth_verifier')
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.fsm_sub = self.create_subscription(String, '/drone/flight_state', self.fsm_cb, 10)
        self.nav_sub = self.create_subscription(Float64MultiArray, '/drone/nav_metrics', self.nav_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/teleop_cmd', 10)
        self.latest_odom = None
        self.fsm_state = "UNKNOWN"
        self.xte = 0.0
        self.home_x = None
        self.home_y = None

    def odom_cb(self, msg):
        self.latest_odom = msg
        if self.home_x is None:
            self.home_x = msg.pose.pose.position.x
            self.home_y = msg.pose.pose.position.y

    def fsm_cb(self, msg):
        self.fsm_state = msg.data

    def nav_cb(self, msg):
        if len(msg.data) >= 3:
            self.xte = float(msg.data[2])

def main():
    rclpy.init()
    node = RTHVerifier()

    print("[RTH Verifier] Starting Return-To-Home automated verification test (L1 Path Following)...")
    start_time = time.time()
    phase = "TAKEOFF"
    phase_start = time.time()
    away_pos = None

    while time.time() - start_time < 35.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not node.latest_odom:
            continue

        pos = node.latest_odom.pose.pose.position
        vel = node.latest_odom.twist.twist.linear
        now = time.time()

        if phase == "TAKEOFF":
            if pos.z > 1.2:
                print(f"[Phase: FLY AWAY] Drone airborne at Z={pos.z:.2f}m. Commanding flight away from Home ({node.home_x:.2f}, {node.home_y:.2f})...")
                phase = "FLY_AWAY"
                phase_start = now

        elif phase == "FLY_AWAY":
            # Fly diagonally away
            cmd = Twist()
            cmd.linear.x = 0.6
            cmd.linear.y = 0.6
            cmd.linear.z = 2.0
            cmd.angular.y = -1.0
            node.cmd_pub.publish(cmd)

            dist_from_home = math.hypot(pos.x - node.home_x, pos.y - node.home_y)
            if dist_from_home >= 1.5 or (now - phase_start > 5.0 and dist_from_home > 0.8):
                away_pos = (pos.x, pos.y, pos.z)
                print(f"[Phase: RTH] Reached offset position ({pos.x:.2f}, {pos.y:.2f}), dist={dist_from_home:.2f}m. Triggering Return-To-Home (H Key, angular.y=2.0)!")
                cmd = Twist()
                cmd.angular.y = 2.0  # RTH
                cmd.linear.z = 2.0
                node.cmd_pub.publish(cmd)
                phase = "RTH"
                phase_start = now

        elif phase == "RTH":
            # Maintain RTH beacon command
            cmd = Twist()
            cmd.angular.y = 2.0
            cmd.linear.z = 2.0
            node.cmd_pub.publish(cmd)

            dist_to_home = math.hypot(pos.x - node.home_x, pos.y - node.home_y)
            speed = math.hypot(vel.x, vel.y)
            print(
                f"[RTH Returning] FSM={node.fsm_state} XTE={node.xte:.2f}m | "
                f"Pos: ({pos.x:+.2f}, {pos.y:+.2f}, {pos.z:.2f}) | Dist to Home: {dist_to_home:.2f}m | Horiz Vel: {speed:.2f}m/s",
                flush=True
            )

            if dist_to_home < 0.25 and speed < 0.15:
                print(f"\n>>> SUCCESS: Drone accurately returned to Home! Dist = {dist_to_home:.3f}m (< 0.25m target) <<<")
                node.destroy_node()
                rclpy.shutdown()
                exit(0)

    print("\n=== RTH TEST RESULT ===")
    if node.latest_odom and away_pos:
        pos = node.latest_odom.pose.pose.position
        final_dist = math.hypot(pos.x - node.home_x, pos.y - node.home_y)
        initial_dist = math.hypot(away_pos[0] - node.home_x, away_pos[1] - node.home_y)
        print(f"Displaced distance : {initial_dist:.2f} m")
        print(f"Final distance     : {final_dist:.2f} m")
        if final_dist < 0.35:
            print(">>> SUCCESS: Drone returned near Home point! <<<")
            res = 0
        else:
            print(f">>> FAILED: Drone did not fully converge to Home (final dist = {final_dist:.2f}m) <<<")
            res = 1
    else:
        print(">>> ERROR: Did not complete phases <<<")
        res = 2

    node.destroy_node()
    rclpy.shutdown()
    exit(res)

if __name__ == '__main__':
    main()

