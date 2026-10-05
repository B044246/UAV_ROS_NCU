#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "Drone_basicdynamics.h" // 引入 Simulink 模型標頭檔
    
class SimulinkWrapperNode : public rclcpp::Node {
public:
    SimulinkWrapperNode() : Node("simulink_wrapper_node") {
        // 1. 初始化 Simulink 模型
        drone_model_.initialize();
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/drone/odom", 10);

        // 2. 設定執行頻率 (依據 Simulink 設定，例如 100Hz = 10ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&SimulinkWrapperNode::timer_callback, this));
        RCLCPP_INFO(this->get_logger(), "Simulink 控制核心已啟動");
    }
private:
    Drone_basicdynamics drone_model_; // 宣告模型實例
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void timer_callback() {
        // 執行一步運算
        drone_model_.step();

        // 提取 Simulink 算出的狀態 (假設讀取工作區變數 rtDW 或 rtX)
        // 注意：需請負責 MATLAB 的組員確認實際輸出的變數名稱
        double pos_x = drone_model_.rtX._x_pos_CSTATE; 
        double pos_y = drone_model_.rtX._y_pos_CSTATE;
        double pos_z = drone_model_.rtX._z_pos_CSTATE;

        // 發布 Odometry 給 RViz 或檢測視窗使用
        auto msg = nav_msgs::msg::Odometry();
        msg.header.stamp = this->now();
        msg.header.frame_id = "world";
        msg.pose.pose.position.x = pos_x;
        msg.pose.pose.position.y = pos_y;
        msg.pose.pose.position.z = pos_z;
        odom_pub_->publish(msg);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimulinkWrapperNode>());
    rclcpp::shutdown();
    return 0;
}