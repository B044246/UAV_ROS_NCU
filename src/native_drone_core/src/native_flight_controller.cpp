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
        // 訂閱上層 Python 任務規劃器發送的姿態指令 (推力與目標 Roll/Pitch/Yaw)
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_attitude", 10, std::bind(&NativeFlightController::cmd_callback, this, _1));

        // 訂閱 Gazebo / 狀態估測傳來的真實里程計與姿態
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&NativeFlightController::odom_callback, this, _1));

        // 發布計算後的四軸馬達轉速指令陣列
        motor_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/velocity_controller/commands", 10);

        // 設定 100Hz 的內環控制頻率 (10ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10), std::bind(&NativeFlightController::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "純 ROS 2 C++ 底層姿態控制器已成功啟動！(100Hz)");
    }

private:
    // 目標指令 (來自上層)
    double target_thrust_ = 0.0; // 預設待機 (推力為 0，等待任務規劃器發送起飛指令)
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_rate_ = 0.0;

    // 當前姿態 (來自 Odom)
    double current_roll_ = 0.0;
    double current_pitch_ = 0.0;
    double current_yaw_ = 0.0;

    // 當前角速度 (來自 Odom twist)
    double current_roll_rate_ = 0.0;
    double current_pitch_rate_ = 0.0;
    double current_yaw_rate_ = 0.0;

    // PD 控制增益 (專為 0.70kg 四軸校正的最佳阻尼內環)
    const double kp_roll_ = 2.2;
    const double kd_roll_ = 0.22;
    const double kp_pitch_ = 2.2;
    const double kd_pitch_ = 0.22;
    const double kp_yaw_rate_ = 0.8;

    // 馬達平滑濾波狀態變數 (模擬電調與轉子慣性，消除高頻跳度)
    double m0_filtered_ = 0.0;
    double m1_filtered_ = 0.0;
    double m2_filtered_ = 0.0;
    double m3_filtered_ = 0.0;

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
        const auto & q = msg->pose.pose.orientation;
        double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        current_roll_ = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        current_pitch_ = (std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        // 讀取角速度並套用一階低通濾波 (有效濾除數值離散雜訊，防止 D-term 自激抖動)
        double alpha = 0.35;
        current_roll_rate_ = alpha * msg->twist.twist.angular.x + (1.0 - alpha) * current_roll_rate_;
        current_pitch_rate_ = alpha * msg->twist.twist.angular.y + (1.0 - alpha) * current_pitch_rate_;
        current_yaw_rate_ = alpha * msg->twist.twist.angular.z + (1.0 - alpha) * current_yaw_rate_;
    }

    void control_loop() {
        // 1. 內環姿態 PD 控制計算
        double error_roll = target_roll_ - current_roll_;
        double error_pitch = target_pitch_ - current_pitch_;

        double tau_roll = std::clamp((kp_roll_ * error_roll) - (kd_roll_ * current_roll_rate_), -1.5, 1.5);
        double tau_pitch = std::clamp((kp_pitch_ * error_pitch) - (kd_pitch_ * current_pitch_rate_), -1.5, 1.5);
        double tau_yaw = std::clamp(kp_yaw_rate_ * (target_yaw_rate_ - current_yaw_rate_), -0.8, 0.8);

        // 2. 馬達混控矩陣 (X 配置)
        double base_thrust = target_thrust_ / 4.0;

        if (base_thrust <= 0.001) {
            // 待機或地面未解鎖狀態：推力為 0
            m0_filtered_ = 0.0;
            m1_filtered_ = 0.0;
            m2_filtered_ = 0.0;
            m3_filtered_ = 0.0;
            std_msgs::msg::Float64MultiArray cmd_msg;
            cmd_msg.data = {0.0, 0.0, 0.0, 0.0};
            motor_pub_->publish(cmd_msg);
            return;
        }

        // 3. 馬達混控解飽和演算法 (Mixer Desaturation)
        // 消除 std::max(0.0, mi) 造成的半波整流升力膨脹與單邊推力死鎖翻車
        double diff0 =  tau_roll - tau_pitch + tau_yaw;
        double diff1 =  tau_roll + tau_pitch - tau_yaw;
        double diff2 = -tau_roll + tau_pitch + tau_yaw;
        double diff3 = -tau_roll - tau_pitch - tau_yaw;

        double min_diff = std::min({diff0, diff1, diff2, diff3});
        double max_diff = std::max({diff0, diff1, diff2, diff3});

        double scale = 1.0;
        if (base_thrust + min_diff < 0.0) {
            scale = std::min(scale, base_thrust / (-min_diff + 1e-6));
        }
        const double max_single_motor_thrust = 4.0;
        if (base_thrust + max_diff > max_single_motor_thrust) {
            scale = std::min(scale, (max_single_motor_thrust - base_thrust) / (max_diff + 1e-6));
        }
        scale = std::clamp(scale, 0.0, 1.0);

        double m0 = base_thrust + diff0 * scale;
        double m1 = base_thrust + diff1 * scale;
        double m2 = base_thrust + diff2 * scale;
        double m3 = base_thrust + diff3 * scale;

        // 4. 馬達輸出動態一階平滑 (Motor Slew/ESC Smoothing，徹底消除轉速階躍抽搐)
        const double motor_filter_alpha = 0.35;
        m0_filtered_ = motor_filter_alpha * m0 + (1.0 - motor_filter_alpha) * m0_filtered_;
        m1_filtered_ = motor_filter_alpha * m1 + (1.0 - motor_filter_alpha) * m1_filtered_;
        m2_filtered_ = motor_filter_alpha * m2 + (1.0 - motor_filter_alpha) * m2_filtered_;
        m3_filtered_ = motor_filter_alpha * m3 + (1.0 - motor_filter_alpha) * m3_filtered_;

        // 5. 發布平滑指令至各軸推進器
        std_msgs::msg::Float64MultiArray cmd_msg;
        cmd_msg.data.push_back(std::max(0.0, m0_filtered_));
        cmd_msg.data.push_back(std::max(0.0, m1_filtered_));
        cmd_msg.data.push_back(std::max(0.0, m2_filtered_));
        cmd_msg.data.push_back(std::max(0.0, m3_filtered_));

        motor_pub_->publish(cmd_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NativeFlightController>());
    rclcpp::shutdown();
    return 0;
}