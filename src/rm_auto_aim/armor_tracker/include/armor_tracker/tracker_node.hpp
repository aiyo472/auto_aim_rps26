// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
#define ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_

// ROS
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <camera_info_manager/camera_info_manager.hpp>


// STD
#include <memory>
#include <string>
#include <vector>

#include "armor_tracker/tracker.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/armor_info.hpp"
#include "auto_aim_interfaces/msg/enemy_info.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"
#include "auto_aim_interfaces/msg/tracker_predict.hpp"
#include "auto_aim_interfaces/msg/tracker_target.hpp"
#include "auto_aim_interfaces/msg/recieve_data.hpp"

namespace rps::auto_aim {
using tf2_filter = tf2_ros::MessageFilter<auto_aim_interfaces::msg::Armors>;

class ArmorTrackerNode : public rclcpp::Node {
public:
    explicit ArmorTrackerNode(const rclcpp::NodeOptions &options);
    

private:
    void armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg);

    void publishMarkers(const auto_aim_interfaces::msg::TrackerTarget &tracker_target);

    void publishArmorInfo(auto_aim_interfaces::msg::TrackerInfo &armor_info, const int &index);

    // void update_params();//已弃用

    // Reset tracker service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;

    // Camera info
    std::string camera_name_;
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    std::shared_ptr <sensor_msgs::msg::CameraInfo> cam_info_;

    // Subscriber with tf2 message_filter
    // std::string target_frame_;
    std::string odom_aim_frame_;
    Eigen::Matrix3d imu_to_camera_;
    std::string target_frame_;
    std::shared_ptr <tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr <tf2_ros::TransformListener> tf2_listener_;
    std::shared_ptr <tf2_filter> tf2_filter_;
    message_filters::Subscriber <auto_aim_interfaces::msg::Armors> armors_sub_;
    //ReceiveData subscrpition
    rclcpp::Subscription<auto_aim_interfaces::msg::RecieveData>::SharedPtr recieve_sub_;
      // rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
    // Camera info sub
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;

    // Tracker publisher
    rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr odd_armor_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr even_armor_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr outpose_armor_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::TrackerPredict>::SharedPtr predict_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::TrackerTarget>::SharedPtr target_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_pub_;

    // Visualization marker publisher
    visualization_msgs::msg::Marker position_marker_;
    visualization_msgs::msg::Marker linear_v_marker_;
    visualization_msgs::msg::Marker angular_v_marker_;
    visualization_msgs::msg::Marker armor_marker_;
    visualization_msgs::msg::Marker enemy_marker_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    // Dynamic Parameter
    rcl_interfaces::msg::SetParametersResult 
        onSetParameters(std::vector<rclcpp::Parameter> parameters);
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr
        on_set_parameters_callback_handle_;
    // Maximum allowable armor distance in the XOY plane
    double max_armor_distance_;

    // The time when the last message was received
    rclcpp::Time last_time_;
    double dt_;
    

    // Armor tracker
    // Armor model
    double lost_time_thres_armor;
    // Enemy model
    double lost_time_thres_enemy;
    double change_target_time_thres;
    // Outpost model
    double lost_time_thres_outpost;

    std::unique_ptr <Tracker> tracker_;
    bool debug_;



};

}  // namespace rps::auto_aim

#endif  // ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
