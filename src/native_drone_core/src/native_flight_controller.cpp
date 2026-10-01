#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <cmath>
#include <algorithm>

using std::placeholders::_1;

class NativeFlightController : public rclcpp::Node {
public:
    NativeFlightController() : Node("native_flight_controller") {
        // 訂閱上層 Python 發送的指令 (推力與目標 Roll/Pitch/Yaw)
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_attitude", 10, std::bind(&NativeFlightController::cmd_callback, this, _1));

        // 訂閱感測器/Gazebo 傳來的真實狀態
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&NativeFlightController::odom_callback, this, _1));

        // 發布計算後的馬達轉速給硬體或模擬器
        motor_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/velocity_controller/commands", 10);

        // 設定 100Hz 的內環控制頻率 (10ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10), std::bind(&NativeFlightController::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "純 ROS 2 C++ 底層姿態控制器已成功啟動！(100Hz)");
    }

private:
    // 目標指令 (來自上層)
    double target_thrust_ = 9.81; // 預設懸停推力
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_rate_ = 0.0;

    // 當前狀態 (來自 Odom)
    double current_roll_ = 0.0;
    double current_pitch_ = 0.0;
    double current_yaw_ = 0.0;
    
    // PID 增益設定 (後續可依實機動態調整)
    const double kp_roll_ = 15.0;
    const double kd_roll_ = 2.0;
    const double kp_pitch_ = 15.0;
    const double kd_pitch_ = 2.0;
    const double kp_yaw_rate_ = 5.0;

    double prev_error_roll_ = 0.0;
    double prev_error_pitch_ = 0.0;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        target_thrust_ = msg->linear.z;
        target_roll_ = msg->angular.x;
        target_pitch_ = msg->angular.y;
        target_yaw_rate_ = msg->angular.z;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // 將四元數轉換為尤拉角 (Roll, Pitch, Yaw)
        auto q = msg->pose.pose.orientation;
        double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
        current_roll_ = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2 * (q.w * q.y - q.z * q.x);
        current_pitch_ = (std::abs(sinp) >= 1) ? std::copysign(M_PI / 2, sinp) : std::asin(sinp);

        double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);
    }

    void control_loop() {
        // 1. 內環姿態 PD 控制計算
        double error_roll = target_roll_ - current_roll_;
        double error_pitch = target_pitch_ - current_pitch_;

        double tau_roll = (kp_roll_ * error_roll) + (kd_roll_ * (error_roll - prev_error_roll_));
        double tau_pitch = (kp_pitch_ * error_pitch) + (kd_pitch_ * (error_pitch - prev_error_pitch_));
        double tau_yaw = kp_yaw_rate_ * (target_yaw_rate_ - 0.0); // 簡易 P 控制

        prev_error_roll_ = error_roll;
        prev_error_pitch_ = error_pitch;

        // 2. 馬達混控矩陣 (Mixer)
        double m1 = target_thrust_ - tau_roll + tau_pitch + tau_yaw;
        double m2 = target_thrust_ + tau_roll + tau_pitch - tau_yaw;
        double m3 = target_thrust_ + tau_roll - tau_pitch + tau_yaw;
        double m4 = target_thrust_ - tau_roll - tau_pitch - tau_yaw;

        // 3. 發布指令 (確保數值大於 0 並開根號轉為角速度)
        std_msgs::msg::Float64MultiArray cmd_msg;
        cmd_msg.data.push_back(std::sqrt(std::max(0.0, m1)));
        cmd_msg.data.push_back(std::sqrt(std::max(0.0, m2)));
        cmd_msg.data.push_back(std::sqrt(std::max(0.0, m3)));
        cmd_msg.data.push_back(std::sqrt(std::max(0.0, m4)));

        motor_pub_->publish(cmd_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NativeFlightController>());
    rclcpp::shutdown();
    return 0;
}