#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <cmath>
#include <algorithm>

#include "ardupilot_drone_core/ac_attitude_control.hpp"

using std::placeholders::_1;

/**
 * @brief ArduPilot (ArduCopter) 工業級雙閉環串級姿態與角速度控制器節點
 * 
 * 架構遵循 ArduPilot 官方 AC_AttitudeControl_Multi 與 AP_MotorsMatrix：
 * 1. 外環 (Angle Loop): 採用 AP_Math::sqrt_controller 平方根非線性比例控制，
 *    限制最大角加速度 (ATC_ACCEL_R/P_MAX)，將姿態誤差轉化為目標機體角速度 (Target Body Rates)。
 * 2. 內環 (Angular Rate Loop): 採用高頻 (200Hz) AC_PID 控制器，
 *    具備微分項 PT1 低通濾波器 (FLTD) 與雙向抗積分飽和 (Conditional I-term Clamping)。
 * 3. 混控分配層 (AP_MotorsMatrix): 實作「姿態優先於偏航 (Roll/Pitch Priority over Yaw)」
 *    動態解飽和演算法，確保劇烈偏航或大角度機動時絕不犧牲水平姿態穩定性。
 */
class ArduPilotFlightController : public rclcpp::Node {
public:
    ArduPilotFlightController() : Node("ardupilot_flight_controller") {
        // 宣告並讀取 ArduCopter 標準參數
        this->declare_parameter("ATC_ANG_RLL_P", 4.5);
        this->declare_parameter("ATC_ANG_PIT_P", 4.5);
        this->declare_parameter("ATC_ACCEL_R_MAX", 18.0);
        this->declare_parameter("ATC_ACCEL_P_MAX", 18.0);

        this->declare_parameter("ATC_RAT_RLL_P", 0.48);
        this->declare_parameter("ATC_RAT_RLL_I", 0.12);
        this->declare_parameter("ATC_RAT_RLL_D", 0.008);
        this->declare_parameter("ATC_RAT_RLL_IMAX", 0.35);
        this->declare_parameter("ATC_RAT_RLL_FLTD", 20.0);

        this->declare_parameter("ATC_RAT_PIT_P", 0.48);
        this->declare_parameter("ATC_RAT_PIT_I", 0.12);
        this->declare_parameter("ATC_RAT_PIT_D", 0.008);
        this->declare_parameter("ATC_RAT_PIT_IMAX", 0.35);
        this->declare_parameter("ATC_RAT_PIT_FLTD", 20.0);

        this->declare_parameter("ATC_RAT_YAW_P", 0.80);
        this->declare_parameter("ATC_RAT_YAW_I", 0.10);
        this->declare_parameter("ATC_RAT_YAW_D", 0.00);
        this->declare_parameter("ATC_RAT_YAW_IMAX", 0.25);
        this->declare_parameter("ATC_RAT_YAW_FLTE", 5.0);

        this->declare_parameter("MOT_MAX_THRUST", 4.0);
        this->declare_parameter("MOT_SLEW_ALPHA", 0.40);

        load_parameters();

        // 1. 訂閱上層任務規劃器 (mission_planner) 或 MAVROS 姿態目標指令
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_attitude", 10, std::bind(&ArduPilotFlightController::cmd_callback, this, _1));

        mavros_att_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/mavros/setpoint_raw/target_attitude", 10, std::bind(&ArduPilotFlightController::cmd_callback, this, _1));

        // 2. 訂閱里程計狀態估測 (/odom)
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&ArduPilotFlightController::odom_callback, this, _1));

        // 3. 發布 4 軸推進器推力指令至 motor_bridge / Gazebo
        motor_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/velocity_controller/commands", 10);

        // 4. 發布 ArduPilot 內環目標角速度供除錯與儀表板監控
        rate_target_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
            "/ardupilot/target_body_rates", 10);

        // 5. 發布相容 MAVROS 的本地位置里程計
        mavros_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/mavros/local_position/odom", 10);

        // 啟動 200Hz (5ms) 工業級飛控內環定時器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5), std::bind(&ArduPilotFlightController::control_loop, this));

        RCLCPP_INFO(
            this->get_logger(),
            "✅ [ArduCopter SITL Core] AC_AttitudeControl_Multi + AP_MotorsMatrix 已啟動！(200Hz 雙閉環串級控制)"
        );
    }

private:
    double dt_ = 0.005; // 200Hz (5ms)

    // ArduCopter 外環參數
    double ang_rll_p_ = 4.5;
    double ang_pit_p_ = 4.5;
    double accel_r_max_ = 18.0;
    double accel_p_max_ = 18.0;
    double max_single_motor_thrust_ = 4.0;
    double motor_slew_alpha_ = 0.40;

    // ArduCopter 內環 AC_PID 實例
    ardupilot_core::AC_PID pid_rate_roll_;
    ardupilot_core::AC_PID pid_rate_pitch_;
    ardupilot_core::AC_PID pid_rate_yaw_;

    // 目標姿態與總推力
    double target_thrust_ = 0.0;
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_rate_ = 0.0;

    // 當前機體姿態與角速度
    double current_roll_ = 0.0;
    double current_pitch_ = 0.0;
    double current_yaw_ = 0.0;
    double current_roll_rate_ = 0.0;
    double current_pitch_rate_ = 0.0;
    double current_yaw_rate_ = 0.0;

    // 電調轉子平滑狀態
    std::array<double, 4> motor_filtered_{0.0, 0.0, 0.0, 0.0};

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr mavros_att_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rate_target_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr mavros_odom_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void load_parameters() {
        ang_rll_p_ = this->get_parameter("ATC_ANG_RLL_P").as_double();
        ang_pit_p_ = this->get_parameter("ATC_ANG_PIT_P").as_double();
        accel_r_max_ = this->get_parameter("ATC_ACCEL_R_MAX").as_double();
        accel_p_max_ = this->get_parameter("ATC_ACCEL_P_MAX").as_double();

        pid_rate_roll_.set_gains(
            this->get_parameter("ATC_RAT_RLL_P").as_double(),
            this->get_parameter("ATC_RAT_RLL_I").as_double(),
            this->get_parameter("ATC_RAT_RLL_D").as_double(),
            this->get_parameter("ATC_RAT_RLL_IMAX").as_double(),
            this->get_parameter("ATC_RAT_RLL_FLTD").as_double()
        );
        pid_rate_pitch_.set_gains(
            this->get_parameter("ATC_RAT_PIT_P").as_double(),
            this->get_parameter("ATC_RAT_PIT_I").as_double(),
            this->get_parameter("ATC_RAT_PIT_D").as_double(),
            this->get_parameter("ATC_RAT_PIT_IMAX").as_double(),
            this->get_parameter("ATC_RAT_PIT_FLTD").as_double()
        );
        pid_rate_yaw_.set_gains(
            this->get_parameter("ATC_RAT_YAW_P").as_double(),
            this->get_parameter("ATC_RAT_YAW_I").as_double(),
            this->get_parameter("ATC_RAT_YAW_D").as_double(),
            this->get_parameter("ATC_RAT_YAW_IMAX").as_double(),
            this->get_parameter("ATC_RAT_YAW_FLTE").as_double()
        );

        max_single_motor_thrust_ = this->get_parameter("MOT_MAX_THRUST").as_double();
        motor_slew_alpha_ = this->get_parameter("MOT_SLEW_ALPHA").as_double();
    }

    void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        target_thrust_ = msg->linear.z;
        target_roll_ = msg->angular.x;
        target_pitch_ = msg->angular.y;
        target_yaw_rate_ = msg->angular.z;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto & q = msg->pose.pose.orientation;
        double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        current_roll_ = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        current_pitch_ = (std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        // 陀螺儀角速度低通濾波 (模擬 ArduPilot INS_GYRO_FILTER)
        const double gyro_alpha = 0.45;
        current_roll_rate_ = gyro_alpha * msg->twist.twist.angular.x + (1.0 - gyro_alpha) * current_roll_rate_;
        current_pitch_rate_ = gyro_alpha * msg->twist.twist.angular.y + (1.0 - gyro_alpha) * current_pitch_rate_;
        current_yaw_rate_ = gyro_alpha * msg->twist.twist.angular.z + (1.0 - gyro_alpha) * current_yaw_rate_;

        // 同步轉發至 MAVROS 標準里程計 Topic
        mavros_odom_pub_->publish(*msg);
    }

    void control_loop() {
        // 未解鎖或地面怠速狀態：重置 PID 積分器並輸出 0 推力
        if (target_thrust_ <= 0.05) {
            pid_rate_roll_.reset();
            pid_rate_pitch_.reset();
            pid_rate_yaw_.reset();
            motor_filtered_ = {0.0, 0.0, 0.0, 0.0};

            std_msgs::msg::Float64MultiArray zero_msg;
            zero_msg.data = {0.0, 0.0, 0.0, 0.0};
            motor_pub_->publish(zero_msg);
            return;
        }

        // 地面起飛保護：當總推力尚處於地面階段時，鎖住積分器防止地面摩擦累積 I-term (ArduCopter Land Detector 保護)
        bool limit_integrator = (target_thrust_ < 5.0);

        // =================================================================
        // 1. 外環姿態控制 (AC_AttitudeControl::attitude_controller_run_quat)
        //    使用 sqrt_controller 計算目標機體角速度 (rad/s)
        // =================================================================
        double err_roll = target_roll_ - current_roll_;
        double err_pitch = target_pitch_ - current_pitch_;

        double target_roll_rate = ardupilot_core::sqrt_controller(
            err_roll, ang_rll_p_, accel_r_max_, dt_);
        double target_pitch_rate = ardupilot_core::sqrt_controller(
            err_pitch, ang_pit_p_, accel_p_max_, dt_);

        // 發布目標角速度供監控
        geometry_msgs::msg::Vector3 rate_msg;
        rate_msg.x = target_roll_rate;
        rate_msg.y = target_pitch_rate;
        rate_msg.z = target_yaw_rate_;
        rate_target_pub_->publish(rate_msg);

        // =================================================================
        // 2. 內環角速度 PID 控制 (AC_AttitudeControl_Multi::rate_controller_run)
        // =================================================================
        double tau_roll = std::clamp(
            pid_rate_roll_.update_all(target_roll_rate, current_roll_rate_, dt_, limit_integrator),
            -1.5, 1.5
        );
        double tau_pitch = std::clamp(
            pid_rate_pitch_.update_all(target_pitch_rate, current_pitch_rate_, dt_, limit_integrator),
            -1.5, 1.5
        );
        double tau_yaw = std::clamp(
            pid_rate_yaw_.update_all(target_yaw_rate_, current_yaw_rate_, dt_, limit_integrator),
            -0.8, 0.8
        );

        // =================================================================
        // 3. 電機混控與姿態優先解飽和 (AP_MotorsMatrix::output_armed_stabilizing)
        // =================================================================
        auto mix_out = ardupilot_core::AP_MotorsMatrix::output_armed_stabilizing(
            target_thrust_,
            tau_roll,
            tau_pitch,
            tau_yaw,
            max_single_motor_thrust_
        );

        // =================================================================
        // 4. 電調與旋翼動態平滑輸出
        // =================================================================
        std_msgs::msg::Float64MultiArray cmd_msg;
        cmd_msg.data.resize(4);
        for (size_t i = 0; i < 4; ++i) {
            motor_filtered_[i] = motor_slew_alpha_ * mix_out.thrust_newtons[i]
                               + (1.0 - motor_slew_alpha_) * motor_filtered_[i];
            cmd_msg.data[i] = std::max(0.0, motor_filtered_[i]);
        }

        motor_pub_->publish(cmd_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArduPilotFlightController>());
    rclcpp::shutdown();
    return 0;
}
