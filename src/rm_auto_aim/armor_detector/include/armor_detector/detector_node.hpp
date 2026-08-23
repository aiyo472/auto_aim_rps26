// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__DETECTOR_NODE_HPP_
#define ARMOR_DETECTOR__DETECTOR_NODE_HPP_

// C++ standard library
#include <map>
#include <memory>
#include <string>
#include <vector>

// Third-party
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

// ROS2
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <message_filters/subscriber.h>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "armor_detector/armor.hpp"
#include "armor_detector/neural_net_detector/detector.hpp"
#include "armor_detector/traditional_detector/detector.hpp"
#include "armor_detector/traditional_detector/number_classifier.hpp"
#include "armor_detector/armor_pose_estimator.hpp"
#include "armor_detector/hikcamera.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/tracker_target.hpp"
#include "auto_aim_interfaces/msg/recieve_data.hpp"
#include "auto_aim_interfaces/msg/target_pose.hpp"
#include "rm_interfaces/msg/shoot_priority.hpp"
#include "rm_interfaces/msg/shoot_msg.hpp"
#include "rm_interfaces/msg/enemy_invincible.hpp"
#include "rm_utils/common.hpp"
#include "rm_utils/recorder.hpp"
#include "rm_utils/angle_optimizer.hpp"

namespace rps::auto_aim {
using tf2_filter_TargetPose = tf2_ros::MessageFilter<auto_aim_interfaces::msg::TargetPose>;
using tf2_filter_Target = tf2_ros::MessageFilter<auto_aim_interfaces::msg::TrackerTarget>;
static const std::map<int, std::map<std::string, int>> target_priority{
        {0, {{"1", 5}, {"2", 7}, {"3", 6}, {"4", 6}, {"guard", 3}, {"outpost", 1}, {"base", 1}}},
        {1, {{"1", 5}, {"2", 6}, {"3", 3}, {"4", 3}, {"guard", 2}, {"outpost", 7}, {"base", 1}}},
        {2, {{"1", 5}, {"2", 6}, {"3", 3}, {"4", 3}, {"guard", 2}, {"outpost", 1}, {"base", 7}}},
        {3, {{"1", 5}, {"2", 1}, {"3", 3}, {"4", 3}, {"guard", 2}, {"outpost", 6}, {"base", 1}}},
        {4, {{"1", 6}, {"2", 3}, {"3", 4}, {"4", 4}, {"guard", 2}, {"outpost", 1}, {"base", 1}}},
        {5, {{"1", 6}, {"2", 3}, {"3", 4}, {"4", 4}, {"guard", 2}, {"outpost", 1}, {"base", 1}}},
        {6, {{"1", 5}, {"2", 1}, {"3", 3}, {"4", 3}, {"guard", 2}, {"outpost", 6}, {"base", 1}}},
        {7, {{"1", 4}, {"2", 6}, {"3", 2}, {"4", 2}, {"guard", 1}, {"outpost", 5}, {"base", 1}}}
};

class ArmorDetectorNode : public rclcpp::Node {
public:
    ArmorDetectorNode(const rclcpp::NodeOptions &options);

    ~ArmorDetectorNode();

private:
    void imageCallback();

    void readLocalVideo(cv::Mat &image);

    void targetPoseCallback(const auto_aim_interfaces::msg::TargetPose::SharedPtr &msg);

    void trackerMsgCallback(const auto_aim_interfaces::msg::TrackerTarget::SharedPtr &msg);

    std::unique_ptr <TraditionalDetector> initTraditionalDetector();

    std::unique_ptr <NeuralNetDetector> initNeuralNetDetector();

    std::vector <Armor> detectArmorsByCV(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg,
                                            const cv::Mat &image);

    std::vector <Armor> detectArmorsByNet(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg,
                                            const cv::Mat &image);

    void createDebugPublishers();

    void destroyDebugPublishers();

    void publishMarkers();

    void update_params();

    // Dynamic Parameter
    rcl_interfaces::msg::SetParametersResult 
        onSetParameters(std::vector<rclcpp::Parameter> parameters);
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr
        on_set_parameters_callback_handle_;


    std::unique_ptr <Recorder> createRecorder(const std::string &path);

    float calculateDistanceToCenter(const cv::Point2f &image_point);

    // 用于哨兵的装甲板优先级设置
    auto_aim_interfaces::msg::Armor setPriority(Armor &armor,
                                                auto_aim_interfaces::msg::Armor &armor_msg,
                                                const float &image_distance,
                                                const int &program_mode,
                                                double &min_distance);

    void publishCompressedImage(cv::Mat image, sensor_msgs::msg::Image::SharedPtr img_msg);

    // Armor Detector
    std::unique_ptr <TraditionalDetector> traditional_detector_;
    std::unique_ptr <NeuralNetDetector> neural_net_detector_;
    sensor_msgs::msg::Image::SharedPtr img_msg;
    auto_aim_interfaces::msg::TargetPose target_pose_msg;
    std::string armor_color_;


    // Pose Solver
    bool use_ba_;
    std::unique_ptr <ArmorPoseEstimator> armor_pose_estimator_;

    // Detected armors publisher
    auto_aim_interfaces::msg::Armors armors_msg_;
    rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_pub_;


    // Visualization marker publisher
    visualization_msgs::msg::Marker armor_marker_;
    visualization_msgs::msg::Marker text_marker_;
    visualization_msgs::msg::MarkerArray marker_array_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    // Camera info part
    std::string camera_name_;
    std::unique_ptr <camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    // CameraInfo publisher
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    cv::Point2f cam_center_;
    double f;//jiaoju
    cv::Mat camera_matrix;
    Eigen::Matrix3d eigen_matrix;
    cv::Point2f targeting_center_;// 自瞄准心
    double u_axis_offset;// 相机中心横轴偏移量
    double v_axis_offset;// 相机中心纵轴偏移量


    // Subscriber with tf2 message_filter
    std::string target_frame_;
    std::string odom_aim_frame_;
    Eigen::Matrix3d imu_to_camera_;
    std::shared_ptr <tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr <tf2_ros::TransformListener> tf2_listener_;
    message_filters::Subscriber <auto_aim_interfaces::msg::TargetPose> target_pose_sub_;
    std::shared_ptr <tf2_filter_TargetPose> tf2_filter_1;
    std::shared_ptr <tf2_filter_Target> tf2_filter_2;
    Eigen::Vector3d target_pose_pu;

    //ReceiveData subscrpition
    rclcpp::Subscription<auto_aim_interfaces::msg::RecieveData>::SharedPtr recieve_sub_;

    // // Image subscrpition
    // rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    std::unique_ptr <Camera::HikCamera> cameraReader;
    std::thread image_thread_;
    int gain, exposure_time;
    bool flip_x, flip_y;
    float gamma;

    rclcpp::Subscription<rm_interfaces::msg::EnemyInvincible>::SharedPtr enemy_invincible_sub_;
    rclcpp::Subscription<rm_interfaces::msg::ShootPriority>::SharedPtr shoot_priority_sub_;
    rclcpp::Subscription<rm_interfaces::msg::ShootMsg>::SharedPtr shoot_mode_sub_;


    // Debug information
        //VideoCapture
        bool use_local_video_;
        cv::VideoCapture cap_;
        std::string video_path_;
        int camera_index_;   //貌似没什么鸟用，懒得改了
        rclcpp::TimerBase::SharedPtr video_timer_;
        bool video_restarting_ = false;  // 标记是否正在重启视频
        int video_restart_retry_ = 0;    // 重启重试次数
        bool slow_play_;          // 是否启用慢速播放
        double slow_play_scale_;  // 慢速播放倍数
        bool is_original_video_speed_;  // 是否按视频原生FPS原速播放

    bool debug_, recording;
    rclcpp::Publisher<auto_aim_interfaces::msg::DebugLights>::SharedPtr lights_data_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::DebugArmors>::SharedPtr armors_data_pub_;

    message_filters::Subscriber <auto_aim_interfaces::msg::TrackerTarget> armor_sequence_sub_;
    image_transport::Publisher binary_img_pub_;
    image_transport::Publisher gray_img_pub_;
    image_transport::Publisher number_img_pub_;
    image_transport::Publisher result_img_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_img_pub_;
    image_transport::Publisher initial_img_pub_;


    auto_aim_interfaces::msg::TrackerTarget tracker_msg_;
    std::string name;
    int count, number;
    // std::string image_save_folder_; 
    int program_mode; // 0:sentry 1:infantry 2:hero
    int shoot_priority = 0;//决策给自瞄的优先级
    enum class RuneMode {
        AUTO_AIM = 0,
        BUFF = 1
    };
    RuneMode mode = RuneMode::AUTO_AIM;


    bool use_net_;
    bool use_tradition_correct_;
    bool resize_img_;

    std::unique_ptr <Recorder> initial_img_recorder_;  // 假设 Recorder 类在 rps::record_node 命名空间下
    std::unique_ptr <Recorder> result_img_recorder_;
    bool enable_initial_img_recorder;
    bool enable_result_img_recorder;
    enum {
        MANUAL_RECORD,//手动录制
        AUTO_RECORD   //自动录制
    } record_mode_;

    int game_state;
    std::string engine_name_;

    std::atomic<bool> shutting_down_{false};
};

}  // namespace rps::auto_aim

#endif  // ARMOR_DETECTOR__DETECTOR_NODE_HPP_
