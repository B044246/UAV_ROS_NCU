#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float64

class FlightVerifier(Node):
    def __init__(self):
        super().__init__('flight_verifier')
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.fsm_sub = self.create_subscription(String, '/drone/flight_state', self.fsm_cb, 10)
        self.spool_sub = self.create_subscription(String, '/ardupilot/spool_state', self.spool_cb, 10)
        self.hover_sub = self.create_subscription(Float64, '/ardupilot/learned_hover_thrust', self.hover_cb, 10)
        self.latest_odom = None
        self.fsm_state = "UNKNOWN"
        self.spool_state = "UNKNOWN"
        self.learned_hover = 6.86
        self.history = []

    def odom_cb(self, msg):
        self.latest_odom = msg
        z = msg.pose.pose.position.z
        self.history.append((time.time(), z, msg.header.frame_id, msg.child_frame_id))

    def fsm_cb(self, msg):
        self.fsm_state = msg.data

    def spool_cb(self, msg):
        self.spool_state = msg.data

    def hover_cb(self, msg):
        self.learned_hover = msg.data

def main():
    rclpy.init()
    node = FlightVerifier()
    
    start_time = time.time()
    print("[Verifier] Listening to /odom, /drone/flight_state, and /ardupilot/spool_state for 10 seconds...")

    while time.time() - start_time < 10.0:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.latest_odom:
            pos = node.latest_odom.pose.pose.position
            vel = node.latest_odom.twist.twist.linear
            q = node.latest_odom.pose.pose.orientation
            sinr = 2.0 * (q.w * q.x + q.y * q.z)
            cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
            roll_deg = math.degrees(math.atan2(sinr, cosr))
            sinp = 2.0 * (q.w * q.y - q.z * q.x)
            pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))
            print(
                f"[Flight Status] z = {pos.z:.3f} m, vz = {vel.z:+.3f} m/s | "
                f"Roll = {roll_deg:+.1f}°, Pitch = {pitch_deg:+.1f}° | "
                f"FSM: {node.fsm_state} | Spool: {node.spool_state} | HoverEst: {node.learned_hover:.2f}N",
                flush=True
            )

    print("=== FINAL FLIGHT REPORT ===")
    if node.history:
        initial_z = node.history[0][1]
        final_z = node.history[-1][1]
        max_z = max(h[1] for h in node.history)
        print(f"Initial Altitude : {initial_z:.4f} m")
        print(f"Max Altitude     : {max_z:.4f} m")
        print(f"Final Altitude   : {final_z:.4f} m")
        print(f"Altitude Gain    : {final_z - initial_z:+.4f} m")
        print(f"Final FSM / Spool: {node.fsm_state} / {node.spool_state}")
        if max_z > 0.5:
            print(">>> SUCCESS: Drone successfully took off and achieved flight! <<<")
            res = 0
        else:
            print(">>> WARNING: Drone did not achieve significant lift <<<")
            res = 1
    else:
        print(">>> ERROR: No odometry received on /odom <<<")
        res = 2

    node.destroy_node()
    rclpy.shutdown()
    exit(res)

if __name__ == '__main__':
    main()

