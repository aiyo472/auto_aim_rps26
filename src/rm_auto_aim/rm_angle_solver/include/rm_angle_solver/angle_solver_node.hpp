#pragma once

#include <mutex>
#include <array>
#include <string>      
#include <vector> 
#include <fstream>     

// ROS
#include <std_msgs/msg/float64.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rm_angle_solver/angle_solver.hpp"
#include "auto_aim_interfaces/msg/send_data.hpp"
#include "auto_aim_interfaces/msg/recieve_data.hpp"
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "auto_aim_interfaces/msg/anglesolver.hpp"
#include "auto_aim_interfaces/msg/target_pose.hpp"
#include "auto_aim_interfaces/msg/enemy_info.hpp"
#include "rm_interfaces/msg/sentry_lock_enemy.hpp"
#include "rm_interfaces/msg/shoot_priority.hpp"
// #include "rm_angle_solver/MPC.hpp"
// #include "rm_utils/logger/ros_log_wrapper.hpp"

namespace rps::angle_solver
{

typedef std::vector<TargetArmor> TargetArmors;

class RMAngleSolver : public rclcpp::Node
{
public:
    explicit RMAngleSolver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

    ~RMAngleSolver() = default;

private:
    void angleSolverCallBack(const auto_aim_interfaces::msg::TrackerTarget::SharedPtr msg);

    void robotStatusCallBack(const auto_aim_interfaces::msg::RecieveData::SharedPtr msg);

    /**
     * @brief 根据目标的运动状态和自己云台的运动状态选择打击装甲板
     * @param msg 目标的运动状态
     * @param predict_time 预测时间
     * @param robot_status pitch,yaw角度
     * @return Eigen::Vector2d 选择装甲板对应的云台姿态
     */
   
    bool solve(const auto_aim_interfaces::msg::TrackerTarget& msg);

    void publishMarkers(const auto_aim_interfaces::msg::TrackerTarget & msg,
                        const Eigen::Vector3d target_pose,const auto_aim_interfaces::msg::SendData & send_msg);
    void setparams();
    // void update_params();

    auto_aim_interfaces::msg::SendData send_msg;
    auto_aim_interfaces::msg::Anglesolver angle_solver_msg;
    auto_aim_interfaces::msg::TargetPose target_pose_msg;
    rm_interfaces::msg::SentryLockEnemy sentry_lock_enemy_msg;

    visualization_msgs::msg::Marker aiming_point_;
    visualization_msgs::msg::Marker aimming_line_marker_;
    visualization_msgs::msg::Marker trajectory_marker_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr latency_sub_;
    rclcpp::Subscription<auto_aim_interfaces::msg::TrackerTarget>::SharedPtr target_sub_;
    rclcpp::Subscription<auto_aim_interfaces::msg::RecieveData>::SharedPtr robot_status_sub_;
    rclcpp::Subscription<rm_interfaces::msg::ShootPriority>::SharedPtr shoot_priority_sub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::SendData>::SharedPtr send_pack_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::Anglesolver>::SharedPtr  angle_solver_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::TargetPose>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<rm_interfaces::msg::SentryLockEnemy>::SharedPtr sentry_lock_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

    std::unique_ptr<AngleSolver> angle_solver_;
    int program_mode_;
    bool debug_;

    double default_small_shoot_speed_;
    double default_big_shoot_speed_;

    Eigen::Vector3d target_pose;
    bool enable_shoot_;

    // bool active_enemy_mode_;
    // double active_enemy_thres_;
    // double inactive_enemy_thres_;

    double robot_pitch_;
    double robot_yaw_;
    GimbalPose mpc_predict_gimbal_pose_;
    double dt_;
    int mode;

    std::vector<std::string> class_names_;
    std::unordered_map<std::string, int> label_to_id_;
};

}

