#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <cmath>
#include <algorithm>
#include <array>

using std::placeholders::_1;

class NativeFlightController : public rclcpp::Node {
public:
    NativeFlightController() : Node("native_flight_controller") {
        // 訂閱上層 Python 任務規劃器發送的姿態指令 (推力與目標 Roll/Pitch/Yaw)
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_attitude", 10, std::bind(&NativeFlightController::cmd_callback, this, _1));

        // 訂閱安全解鎖/上鎖指令 (/ardupilot/cmd_arm)
        arm_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/ardupilot/cmd_arm", 10, std::bind(&NativeFlightController::arm_callback, this, _1));

        // 訂閱 Gazebo / 狀態估測傳來的真實里程計與姿態
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&NativeFlightController::odom_callback, this, _1));

        // 發布計算後的四軸馬達轉速指令陣列
        motor_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/velocity_controller/commands", 10);

        // 發布統一安全解鎖與 Spool 狀態供儀表板與測試腳本無縫讀取
        armed_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/ardupilot/armed_state", 10);
        spool_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/ardupilot/spool_state", 10);
        saturation_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/ardupilot/saturation_flags", 10);

        // 設定 100Hz 的內環控制頻率 (10ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10), std::bind(&NativeFlightController::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "純 ROS 2 C++ 底層姿態控制器已成功啟動！(100Hz | Armed=TRUE)");
    }

private:
    // 目標指令 (來自上層)
    double target_thrust_ = 0.0; // 預設待機 (推力為 0，等待任務規劃器發送起飛指令)
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_rate_ = 0.0;
    bool is_armed_ = true;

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
    const double mot_spin_min_ = 0.05;

    // 馬達平滑濾波狀態變數 (模擬電調與轉子慣性，消除高頻跳度)
    double m0_filtered_ = 0.0;
    double m1_filtered_ = 0.0;
    double m2_filtered_ = 0.0;
    double m3_filtered_ = 0.0;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr spool_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr saturation_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

public:
    bool is_armed() const { return is_armed_; }
    std::array<double, 4> get_motor_filtered() const {
        return {m0_filtered_, m1_filtered_, m2_filtered_, m3_filtered_};
    }

    void arm_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        is_armed_ = msg->data;
        if (!is_armed_) {
            m0_filtered_ = 0.0;
            m1_filtered_ = 0.0;
            m2_filtered_ = 0.0;
            m3_filtered_ = 0.0;
        }
    }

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
        std_msgs::msg::Bool armed_msg;
        armed_msg.data = is_armed_;
        armed_pub_->publish(armed_msg);

        // 1. 內環姿態 PD 控制計算
        double error_roll = target_roll_ - current_roll_;
        double error_pitch = target_pitch_ - current_pitch_;

        double tau_roll = std::clamp((kp_roll_ * error_roll) - (kd_roll_ * current_roll_rate_), -1.5, 1.5);
        double tau_pitch = std::clamp((kp_pitch_ * error_pitch) - (kd_pitch_ * current_pitch_rate_), -1.5, 1.5);
        double tau_yaw = std::clamp(kp_yaw_rate_ * (target_yaw_rate_ - current_yaw_rate_), -0.8, 0.8);

        // 2. 馬達混控矩陣 (X 配置)
        double base_thrust = target_thrust_ / 4.0;

        if (!is_armed_ || base_thrust <= 0.001) {
            // 待機或地面未解鎖狀態：推力為 0
            m0_filtered_ = 0.0;
            m1_filtered_ = 0.0;
            m2_filtered_ = 0.0;
            m3_filtered_ = 0.0;

            std_msgs::msg::String spool_msg;
            spool_msg.data = is_armed_ ? "SPIN_WHEN_ARMED" : "SHUT_DOWN";
            spool_pub_->publish(spool_msg);

            std_msgs::msg::Float64MultiArray sat_msg;
            sat_msg.data = {0.0, 0.0, 0.0, is_armed_ ? 1.0 : 0.0, 0.0, 0.0, 0.0, is_armed_ ? 1.0 : 0.0, 6.86};
            saturation_pub_->publish(sat_msg);

            std_msgs::msg::Float64MultiArray cmd_msg;
            cmd_msg.data = {0.0, 0.0, 0.0, 0.0};
            motor_pub_->publish(cmd_msg);
            return;
        }

        // 3. 馬達混控解飽和演算法 (姿態優先於偏航 Roll/Pitch Priority over Yaw)
        const double max_single_motor_thrust = 4.0;
        base_thrust = std::min(base_thrust, max_single_motor_thrust * 0.85);

        std::array<double, 4> rp_diff = {
             tau_roll - tau_pitch,
             tau_roll + tau_pitch,
            -tau_roll + tau_pitch,
            -tau_roll - tau_pitch
        };

        double min_rp = *std::min_element(rp_diff.begin(), rp_diff.end());
        double max_rp = *std::max_element(rp_diff.begin(), rp_diff.end());

        double rp_scale = 1.0;
        bool limit_rp = false;
        if (base_thrust + min_rp < mot_spin_min_) {
            rp_scale = std::min(rp_scale, std::max(0.0, base_thrust - mot_spin_min_) / (-min_rp + 1e-6));
            limit_rp = true;
        }
        if (base_thrust + max_rp > max_single_motor_thrust) {
            rp_scale = std::min(rp_scale, std::max(0.0, max_single_motor_thrust - base_thrust) / (max_rp + 1e-6));
            limit_rp = true;
        }
        rp_scale = std::clamp(rp_scale, 0.0, 1.0);

        std::array<double, 4> motor_rp{};
        for (int i = 0; i < 4; ++i) {
            motor_rp[i] = base_thrust + rp_diff[i] * rp_scale;
        }

        std::array<double, 4> yaw_sign = { +1.0, -1.0, +1.0, -1.0 };
        double yaw_allowed = std::abs(tau_yaw);
        bool limit_yaw = false;
        for (int i = 0; i < 4; ++i) {
            double signed_yaw = yaw_sign[i] * tau_yaw;
            if (signed_yaw < 0.0) {
                double room_down = std::max(0.0, motor_rp[i] - mot_spin_min_);
                if (-signed_yaw > room_down) {
                    yaw_allowed = std::min(yaw_allowed, room_down);
                    limit_yaw = true;
                }
            } else if (signed_yaw > 0.0) {
                double room_up = std::max(0.0, max_single_motor_thrust - motor_rp[i]);
                if (signed_yaw > room_up) {
                    yaw_allowed = std::min(yaw_allowed, room_up);
                    limit_yaw = true;
                }
            }
        }
        double final_tau_yaw = std::copysign(yaw_allowed, tau_yaw);

        double m0 = std::clamp(motor_rp[0] + final_tau_yaw, mot_spin_min_, max_single_motor_thrust);
        double m1 = std::clamp(motor_rp[1] - final_tau_yaw, mot_spin_min_, max_single_motor_thrust);
        double m2 = std::clamp(motor_rp[2] + final_tau_yaw, mot_spin_min_, max_single_motor_thrust);
        double m3 = std::clamp(motor_rp[3] - final_tau_yaw, mot_spin_min_, max_single_motor_thrust);

        std_msgs::msg::String spool_msg;
        spool_msg.data = "THROTTLE_UNLIMITED";
        spool_pub_->publish(spool_msg);

        std_msgs::msg::Float64MultiArray sat_msg;
        sat_msg.data = {limit_rp ? 1.0 : 0.0, limit_yaw ? 1.0 : 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 3.0, 6.86};
        saturation_pub_->publish(sat_msg);

        // 4. 馬達輸出動態一階平滑 (Motor Slew/ESC Smoothing，徹底消除轉速階躍抽搐)
        const double motor_filter_alpha = 0.35;
        m0_filtered_ = motor_filter_alpha * m0 + (1.0 - motor_filter_alpha) * m0_filtered_;
        m1_filtered_ = motor_filter_alpha * m1 + (1.0 - motor_filter_alpha) * m1_filtered_;
        m2_filtered_ = motor_filter_alpha * m2 + (1.0 - motor_filter_alpha) * m2_filtered_;
        m3_filtered_ = motor_filter_alpha * m3 + (1.0 - motor_filter_alpha) * m3_filtered_;

        // 5. 發布平滑指令至各軸推進器
        std_msgs::msg::Float64MultiArray cmd_msg;
        cmd_msg.data.push_back(std::max(mot_spin_min_, m0_filtered_));
        cmd_msg.data.push_back(std::max(mot_spin_min_, m1_filtered_));
        cmd_msg.data.push_back(std::max(mot_spin_min_, m2_filtered_));
        cmd_msg.data.push_back(std::max(mot_spin_min_, m3_filtered_));

        motor_pub_->publish(cmd_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NativeFlightController>());
    rclcpp::shutdown();
    return 0;
}