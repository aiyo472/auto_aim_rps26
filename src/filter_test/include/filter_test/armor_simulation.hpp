#pragma once

#include <cmath>
#include <functional>
#include <random>
#include <rclcpp/rclcpp.hpp>

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <filter_test/msg/simulation.hpp>
#include <auto_aim_interfaces/msg/armors.hpp>
#include <auto_aim_interfaces/msg/armor.hpp>
#include "auto_aim_interfaces/msg/target_pose.hpp"
#include "auto_aim_interfaces/msg/send_data.hpp"
#include "auto_aim_interfaces/msg/recieve_data.hpp"
#include "rm_utils/common.hpp"
#include "rm_utils/math.hpp"
#include "rm_utils/angle_optimizer.hpp"

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

using namespace std::chrono_literals;
// namespace rps::filter_test {

class ArmorSimulation : public rclcpp::Node {
public:
  ArmorSimulation(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void publishSimulation();
  void addNoiseToPose(auto_aim_interfaces::msg::Armor &armor);
  std::array<geometry_msgs::msg::Point, 6> calculateArmorCorners(
                auto_aim_interfaces::msg::Armor& armor_pose, 
                double& armor_yaw,
                double armor_pitch);
  void removeZeroPointArmors(auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg);


  // 创建四元数（绕Z轴旋转yaw）
  geometry_msgs::msg::Quaternion createQuaternion(double yaw) {
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    return tf2::toMsg(q);
  }
  std::mt19937 random_engine_;
  std::normal_distribution<double> noise_distribution_;

  std::string mode;

  double x, y, z1, z2;
  double yaw;
  double x_v, y_v, yaw_v;
  double r1, r2;
  double x_a, y_a, yaw_a;
  double last_v_yaw;

  rclcpp::Publisher<filter_test::msg::Simulation>::SharedPtr sim_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armor_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;

  rclcpp::TimerBase::SharedPtr timer_1_;
  rclcpp::TimerBase::SharedPtr timer_2_;

  Eigen::Matrix3d imu_to_camera_;
  std::shared_ptr <tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr <tf2_ros::TransformListener> tf2_listener_;

  rclcpp::Time last_t;

  double publish_rate;
  double linear_acc, angle_acc;
  double linear_limit, angle_limit;
  double linear_speed_limit, angle_speed_limit;
  bool using_noise;


  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker armor_marker_;
  visualization_msgs::msg::MarkerArray marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  Eigen::Matrix3d K_;
  std::vector<cv::Point3f> small_pts_reproject_;

};

// }// namespace rps::filter_test  

