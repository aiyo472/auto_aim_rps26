// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#include "armor_detector/detector_node.hpp"

// C++ standard library
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>

// Third-party
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

// ROS2
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/subscriber_filter.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/qos.hpp>
#include <rmw/qos_profiles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/create_timer_ros.h>

namespace rps::auto_aim {
ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions &options)
        : Node("armor_detector", options) 
{
    RCLCPP_INFO(this->get_logger(), "Starting DetectorNode!");
    //获取步兵or哨兵模式
    program_mode = this->declare_parameter("program_mode", 0);
    if (program_mode == MODE::SENTRY_MODE) {
        RCLCPP_INFO(this->get_logger(), "\033[1;34m当前模式是 哨兵 模式!\033[0m");
    } else if (program_mode == MODE::HERO_MODE) {
        RCLCPP_INFO(this->get_logger(), "\033[1;34m当前模式是 英雄 模式!\033[0m");
    } else {
        RCLCPP_INFO(this->get_logger(), "\033[1;34m当前模式是 步兵 模式!\033[0m");
    }

    //初始化相机参数
    gain = this->declare_parameter("gain", 10);
    exposure_time = this->declare_parameter("exposure_time", 2000);
    flip_x = this->declare_parameter("flip_x", true);
    flip_y = this->declare_parameter("flip_y", true);
    gamma = this->declare_parameter("gamma", 0.6);
    u_axis_offset = this->declare_parameter("u_axis_offset", 0.);
    v_axis_offset = this->declare_parameter("v_axis_offset", 0.);

    //选择初始化传统识别还是网络识别
    use_net_ = this->declare_parameter("use_net", true);
     // 默认识别颜色: 0=蓝方, 1=红方
    int default_detect_color = this->declare_parameter("default_detect_color", 1);
    ArmorColor init_color = (default_detect_color == 0) ? ArmorColor::BLUE : ArmorColor::RED;
    if (use_net_) {
        neural_net_detector_ = initNeuralNetDetector();
        neural_net_detector_->init();
        neural_net_detector_->detect_color = init_color;
        armor_color_ = (neural_net_detector_->detect_color == ArmorColor::RED) ? "red" : "blue";
    } else {
        traditional_detector_ = initTraditionalDetector();
        traditional_detector_->detect_color = init_color;
        traditional_detector_->classifier->shoot_mode = 0;
        armor_color_ = (traditional_detector_->detect_color == ArmorColor::RED) ? "red" : "blue";
    }
    // std::cout<<"11111111111111111111"<<std::endl;


    // TODO:封装成哨兵特有的机器人血量数据---------------------------------------------------
    recieve_sub_ = this->create_subscription<auto_aim_interfaces::msg::RecieveData>(
            "/recieve_pack", rclcpp::SensorDataQoS(),
            [this](const auto_aim_interfaces::msg::RecieveData::SharedPtr msg) {
                if(msg->mode == 0){
                    this->mode = RuneMode::AUTO_AIM;
                }else{
                    this->mode = RuneMode::BUFF;
                }                
                game_state = msg->game_state;
                if (use_net_) {
                    if (msg->current_color == 0) {
                        neural_net_detector_->detect_color = ArmorColor::BLUE;
                    } else {
                        neural_net_detector_->detect_color = ArmorColor::RED;
                    }
                    armor_color_ = (neural_net_detector_->detect_color == ArmorColor::RED) ? "red" : "blue";
                } else {
                    if (msg->current_color == 0) {
                        traditional_detector_->detect_color = ArmorColor::BLUE;
                    } else {
                        traditional_detector_->detect_color = ArmorColor::RED;
                    }
                    armor_color_ = (traditional_detector_->detect_color == ArmorColor::RED) ? "red" : "blue";
                    if (program_mode == MODE::SENTRY_MODE) {
                        // std::cout<<"!!! Setting classifier !!!"<<std::endl;
                        // traditional_detector_->classifier->outpost_blood = msg->enemies_outpost;
                        // traditional_detector_->classifier->enemies_blood_0 = msg->enemies_blood_0;
                        // traditional_detector_->classifier->enemies_blood_1 = msg->enemies_blood_1;
                        // traditional_detector_->classifier->enemies_blood_2 = msg->enemies_blood_2;
                        // traditional_detector_->classifier->enemies_blood_3 = msg->enemies_blood_3;
                        // traditional_detector_->classifier->enemies_blood_4 = msg->enemies_blood_4;
                        // traditional_detector_->classifier->enemies_blood_5 = msg->enemies_blood_5;
                        // traditional_detector_->classifier->+neer = msg->no_engineer;

                        traditional_detector_->classifier->game_type = msg->game_type;
                        traditional_detector_->classifier->game_progress = msg->game_progress;

                        traditional_detector_->classifier->program_mode = program_mode;
                        // traditional_detector_->classifier->enemy_status = msg->enemy_status;
                    }
                }
                // std::cout<<"game_state: "<<game_state<<std::endl;
                if (record_mode_ == AUTO_RECORD && game_state == 4) {
                    if (enable_initial_img_recorder && !initial_img_recorder_) {
                        // std::cout<<"111111111111111"<<std::endl;
                        initial_img_recorder_ = createRecorder("auto_aim/initial_img/");
                    }
                    if (enable_result_img_recorder && !result_img_recorder_) {
                        // std::cout<<"22222222222222"<<std::endl;
                        result_img_recorder_ = createRecorder("auto_aim/result_img/");
                    }
                }

            }
    );
    //------------------------------------------------------------------------------------
    if (program_mode == MODE::SENTRY_MODE) {

        shoot_priority_sub_ = this->create_subscription<rm_interfaces::msg::ShootPriority>(
                "/shoot_priority",
                rclcpp::SensorDataQoS(),
                [this](const rm_interfaces::msg::ShootPriority::SharedPtr msg) {
                    if (msg->shoot_priority >= 0 && msg->shoot_priority <= 7) {
                        shoot_priority = msg->shoot_priority;
                    } else {
                        RCLCPP_ERROR(this->get_logger(), "shoot_priority error");
                    }
                    // if(msg->go_island)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           
                    //     RCLCPP_INFO(this->get_logger(), "go_island goooooooooo");

                }
        );

        //接受决策消息，1为不打对应编号机器人
        enemy_invincible_sub_ = this->create_subscription<rm_interfaces::msg::EnemyInvincible>(
            "/enemy_invincible", 10,
            [this](const rm_interfaces::msg::EnemyInvincible::SharedPtr msg) -> void {
                // RCLCPP_INFO(this->get_logger(), "收到 enemy_invincible 消息");
                for (int i = 0; i < 7; i++) {
                    traditional_detector_->classifier->enemy_invincible[i] = msg->enemy_invincible[i];
                }
                // RCLCPP_INFO(this->get_logger(), "数据: %d", msg->your_field);
            }
        );
        // shoot_mode_sub_ = this->create_subscription<rm_interfaces::msg::ShootMsg>(
        //   "/shoot_pack",
        //   rclcpp::SensorDataQoS(),
        //     [this](const rm_interfaces::msg::ShootMsg::SharedPtr msg) {
        //       traditional_detector_->classifier->shoot_mode = msg->shoot_mode;

        //   }
        // );
    }


    odom_aim_frame_ = this->declare_parameter("target_frame_odom_aim", "odom_aim");
    imu_to_camera_ = Eigen::Matrix3d::Identity();
    use_ba_ = this->declare_parameter("use_ba", true);
    target_frame_ = this->declare_parameter("target_frame", "camera_optical_frame");// 目标坐标系
    resize_img_ = this->declare_parameter("resize_img", true);


    camera_name_ = this->declare_parameter("camera_name", "narrow_stereo");
    camera_info_manager_ =
            std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    auto camera_info_url =
            this->declare_parameter("camera_info_url", "package://rm_vision_bringup/config/camera_info.yaml");
    if (camera_info_manager_->validateURL(camera_info_url)) {
        camera_info_manager_->loadCameraInfo(camera_info_url);
        camera_info_msg_ = camera_info_manager_->getCameraInfo();
    // 初始化 CameraInfo 发布者
    camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/detector/camera_info", 10);
        cam_center_ = cv::Point2f(camera_info_msg_.k[2], camera_info_msg_.k[5]);
        targeting_center_ = cv::Point2f(camera_info_msg_.k[2] + u_axis_offset,
                                        camera_info_msg_.k[5] + v_axis_offset);
        auto cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_msg_);
        armor_pose_estimator_ = std::make_unique<ArmorPoseEstimator>(cam_info_);
        armor_pose_estimator_->enableBA(use_ba_);
        camera_matrix = cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_info_msg_.k.data())).clone();
        cv2eigen(camera_matrix, eigen_matrix);
        f = camera_info_msg_.k[0];
    } else {
        RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
        return; //退出构造函数，避免后续使用无效参数
    }
    record_mode_ = this->declare_parameter("auto_record", false) ? AUTO_RECORD : MANUAL_RECORD;
    enable_initial_img_recorder = this->declare_parameter("enable_initial_img_recorder", false);
    enable_result_img_recorder = this->declare_parameter("enable_result_img_recorder", false);
    if (record_mode_ == MANUAL_RECORD && enable_initial_img_recorder)
        initial_img_recorder_ = createRecorder("auto_aim/initial_img/");
    if (record_mode_ == MANUAL_RECORD && enable_result_img_recorder)
        result_img_recorder_ = createRecorder("auto_aim/result_img/");
    // Armors Publisher
    armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
            "/detector/armors", rclcpp::SensorDataQoS());

    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    armor_marker_.ns = "armors";
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
    armor_marker_.scale.x = 0.05;
    armor_marker_.scale.z = 0.125;
    armor_marker_.color.a = 0.5;
    armor_marker_.color.g = 0.5;
    armor_marker_.color.b = 1.0;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

    text_marker_.ns = "classification";
    text_marker_.action = visualization_msgs::msg::Marker::ADD;
    text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker_.scale.z = 0.1;
    text_marker_.color.a = 0.6;
    text_marker_.color.r = 1.0;
    text_marker_.color.g = 1.0;
    text_marker_.color.b = 1.0;
    text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

    marker_pub_ =
            this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);

    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    initial_img_pub_ = image_transport::create_publisher(this, "/detector/initial_img", qos);

    // Debug Publishers
    debug_ = this->declare_parameter("debug", true);
    recording = this->declare_parameter("recording", false);
    debug_ ? createDebugPublishers() : destroyDebugPublishers();

// Subscriber with tf2 message_filter

    // 创建tf2的缓冲区
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
            this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);// 设置定时器接口
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);// 创建tf2的转换监听器

    // Set dynamic parameter callback
    on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(std::bind(
        &ArmorDetectorNode::onSetParameters, this, std::placeholders::_1));

    // if (debug_) {
        target_pose_sub_.subscribe(this, "/target_pose", rmw_qos_profile_sensor_data);
        tf2_filter_1 = std::make_shared<tf2_filter_TargetPose>(
                target_pose_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
                this->get_node_clock_interface(), std::chrono::duration<int>(1));// 创建tf2的消息过滤器
        tf2_filter_1->registerCallback(&ArmorDetectorNode::targetPoseCallback, this);

        armor_sequence_sub_.subscribe(this, "/tracker/target", rmw_qos_profile_sensor_data);
        tf2_filter_2 = std::make_shared<tf2_filter_Target>(
                armor_sequence_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
                this->get_node_clock_interface(), std::chrono::duration<int>(1));
        tf2_filter_2->registerCallback(&ArmorDetectorNode::trackerMsgCallback, this);
    // }
    use_local_video_ = declare_parameter("use_local_video", false);
    video_path_ = declare_parameter("video_path", std::string(""));
    camera_index_ = this->declare_parameter("camera_index", -1);
    slow_play_scale_ = this->declare_parameter("slow_play_scale", 2.0); // 默认慢速2倍
    slow_play_ = this->declare_parameter("slow_play", false); // 默认为关闭
    is_original_video_speed_ = this->declare_parameter("is_original_video_speed", false); // 是否按视频原生FPS原速播放

if (use_local_video_) 
{
    bool opened = false;
    RCLCPP_INFO(this->get_logger(), "Using local video source!");
    if (camera_index_ >= 0) {
        opened = cap_.open(camera_index_);
    } else if (!video_path_.empty()) {
        opened = cap_.open(video_path_);
    }
    if (!opened) {
        RCLCPP_WARN(this->get_logger(), "Failed to open local video source.");
    } else {
        if (!is_original_video_speed_) {
            double frame_interval_ms = this->declare_parameter("time_period", 10); 

            video_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(static_cast<int>(frame_interval_ms)),
                std::bind(&ArmorDetectorNode::imageCallback, this)
            );
            RCLCPP_INFO(this->get_logger(), "Local video source enabled.");
        } else {
            // 自动读取视频原生FPS，无需手动填写
            double video_real_fps = cap_.get(cv::CAP_PROP_FPS);
            // 容错：读取异常兜底30fps
            if (video_real_fps < 1.0 || video_real_fps > 200.0) {
                video_real_fps = 30.0;
                RCLCPP_WARN(this->get_logger(), "wrong fps, video_real_fps = 30.");
            }
            // 原速间隔：1000ms / fps
            int interval_ms = static_cast<int>(1000.0 / video_real_fps);

            video_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(interval_ms),
                std::bind(&ArmorDetectorNode::imageCallback, this));

            RCLCPP_INFO(this->get_logger(),
                "Video auto fps: %.2f | frame interval: %d ms",
                video_real_fps, interval_ms);
        }
    }
}

    if(!use_local_video_)
    {
        // 初始化共享内存订阅器
         image_thread_ = std::thread{[this]() -> void {
            cameraReader = std::make_unique<Camera::HikCamera>( exposure_time, gain, 
                                                                flip_x, flip_y, gamma);
            cameraReader->open();
            gain = get_parameter("gain").as_int();
            exposure_time = get_parameter("exposure_time").as_int();
            flip_x = get_parameter("flip_x").as_bool();
            flip_y = get_parameter("flip_y").as_bool();
            gamma = get_parameter("gamma").as_double();
            cameraReader->setExposureTime(exposure_time);
            cameraReader->setGain(gain);
            cameraReader->setFlip(flip_x, flip_y);
            cameraReader->setGamma(gamma);

            while (rclcpp::ok()) {
                imageCallback();
            }
        }};
    }

}


ArmorDetectorNode::~ArmorDetectorNode() {
    shutting_down_.store(true, std::memory_order_release);

    if (video_timer_) {
        video_timer_->cancel();
        video_timer_.reset();
    }

    if (image_thread_.joinable()) {
        image_thread_.join();
    }

    if (image_thread_.joinable()) {
        image_thread_.join();
    }
    // 停止录制线程
    if (initial_img_recorder_ != nullptr) {
        initial_img_recorder_->stop();
        RCLCPP_INFO(this->get_logger(), "initial_img_recorder_ stopped!");
    }
    if (result_img_recorder_ != nullptr) {
        result_img_recorder_->stop();
        RCLCPP_INFO(this->get_logger(), "result_img_recorder_ stopped!");
    }

    if (!use_local_video_ && cameraReader){
        cameraReader->close();
    }

    if (cap_.isOpened()) {
        cap_.release();
    }


    RCLCPP_INFO(this->get_logger(), "HikDetectorNode destroyed!");
    // rclcpp::shutdown();

}

void ArmorDetectorNode::targetPoseCallback(const auto_aim_interfaces::msg::TargetPose::SharedPtr &msg) {

    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg->header;
    ps.pose = msg->pose;

    try {
        target_pose_msg.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    } catch (const tf2::ExtrapolationException &ex) {
        RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
        return;
    }

    Eigen::Vector3d pc(target_pose_msg.pose.position.x, target_pose_msg.pose.position.y,
                        target_pose_msg.pose.position.z);
    target_pose_pu = eigen_matrix * pc / pc(2, 0);

}

void ArmorDetectorNode::trackerMsgCallback(const auto_aim_interfaces::msg::TrackerTarget::SharedPtr &msg) {
    tracker_msg_ = *msg;
    bool is_outpost = (msg->id == "outpost");
    if (use_net_) {
        if (neural_net_detector_ && neural_net_detector_->a_traditional_detector_ &&
            neural_net_detector_->a_traditional_detector_->classifier) {
            neural_net_detector_->a_traditional_detector_->classifier->only_outpost = is_outpost;
        }
    } else {
        if (traditional_detector_ && traditional_detector_->classifier) {
            traditional_detector_->classifier->only_outpost = is_outpost;
        }
    }
}

void ArmorDetectorNode::imageCallback() {
// RCLCPP_INFO(this->get_logger(), "HikDetectorNode is running!");
    // static int count = 0;
    static std::chrono::system_clock::time_point last = 
            std::chrono::system_clock::now();
    auto now = std::chrono::system_clock::now();
    auto lose_time = std::chrono::duration_cast<std::chrono::milliseconds>
                    (now - last).count();

    if (mode != RuneMode::AUTO_AIM) {
        return;
    }
    cv::Mat image;
        if (use_local_video_) {
        readLocalVideo(image);
    } else {
        if (!cameraReader->flag) {
            if (lose_time > 100) {
                RCLCPP_ERROR(this->get_logger(), "HikDetectorNode: no image");
                rclcpp::shutdown();
            }
            return;
        }
        image = cameraReader->getImage();
    }
    last = now;
    
    if (image.empty()) {
        RCLCPP_ERROR(this->get_logger(), "imageCallback: image is empty");
        return;
    }


    // return;
    auto header = std_msgs::msg::Header();
    header.stamp = this->now();
    header.frame_id = "camera_optical_frame";
    img_msg = cv_bridge::CvImage(header, "rgb8", image).toImageMsg();
    // 同步并发布 CameraInfo（使用与图像相同的 header）
    camera_info_msg_.header = img_msg->header;
    if (camera_info_pub_) {
        camera_info_pub_->publish(camera_info_msg_);
    }
    initial_img_pub_.publish(img_msg);

    if (initial_img_recorder_ != nullptr && enable_initial_img_recorder) {
        initial_img_recorder_->addFrame(image);  // 假设 image 是要录制的图像帧
    }
    // return;


    static int counter = 0;
    counter++;
    static std::chrono::system_clock::time_point last_time = std::chrono::system_clock::now();
    auto current = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(current - last_time).count();
    if (duration > 1000) {
        // std::cout << "识别帧率: " << (double)counter / (double)duration * 1000.0f << std::endl;
        double fps = (double) counter / (double) duration * 1000.0f;
        if (fps < 80) {
            RCLCPP_WARN(this->get_logger(), "识别帧率为%f,低于80帧/秒，请注意！", fps);
        } else {
            RCLCPP_INFO(this->get_logger(), "识别帧率: %f", fps);
        }
        counter = 0;
        last_time = current;
    }

    // RCLCPP_INFO(get_logger(), "进入自瞄模式！");
    // return;

    // if (!tf2_buffer_->canTransform("odom_aim", "camera_optical_frame", tf2::TimePointZero)) {
    //     RCLCPP_WARN(this->get_logger(), "No transform available from odom_aim to camera_optical_frame");
    //     return;  
    // }
    // else{
    //     RCLCPP_INFO(this->get_logger(), "已获取相机到odom_aim的变换关系！");
    // }

    try {
        rclcpp::Time target_time = img_msg->header.stamp;
        auto odom_aim_to_gimbal = tf2_buffer_->lookupTransform(
                odom_aim_frame_, img_msg->header.frame_id, target_time,
                rclcpp::Duration::from_seconds(0.01));
        auto msg_q = odom_aim_to_gimbal.transform.rotation;
        //TODO:有没有考虑平移矩阵？
        tf2::Quaternion tf_q;
        tf2::fromMsg(msg_q, tf_q);
        tf2::Matrix3x3 tf2_matrix = tf2::Matrix3x3(tf_q);
        imu_to_camera_ << tf2_matrix.getRow(0)[0], tf2_matrix.getRow(0)[1], tf2_matrix.getRow(0)[2],
                tf2_matrix.getRow(1)[0], tf2_matrix.getRow(1)[1], tf2_matrix.getRow(1)[2],
                tf2_matrix.getRow(2)[0], tf2_matrix.getRow(2)[1], tf2_matrix.getRow(2)[2];
        } catch (const tf2::TransformException &ex) { // 精准捕获TF异常
            RCLCPP_ERROR(this->get_logger(), "Something Wrong when lookUpTransform");
            // RCLCPP_ERROR(this->get_logger(), "TF lookup failed: %s", ex.what());
            return;
        }

    //选择识别
    auto armors = use_net_ ? detectArmorsByNet(img_msg, image) : 
                                detectArmorsByCV(img_msg, image);


    cv::Mat result_image;
    if (debug_ || (result_img_recorder_ != nullptr && enable_result_img_recorder)) {
        // 调试绘制和结果录像放到副本上，避免在零拷贝模式下改写共享内存帧。
        result_image = image.clone();
        if (use_net_) {
            neural_net_detector_->drawResults(result_image);
        } else {
            traditional_detector_->drawResults(result_image);
        }
    }

    if (result_img_recorder_ != nullptr && enable_result_img_recorder) {
        result_img_recorder_->addFrame(result_image);
    }
    // return;
    armors_msg_.header = armor_marker_.header = text_marker_.header = img_msg->header;
    armors_msg_.armors.clear();
    marker_array_.markers.clear();
    armor_marker_.id = 0;
    text_marker_.id = 0;




    // Extract armor poses
    if (armor_pose_estimator_ != nullptr) {
        if (!armors.empty()) {
            // RCLCPP_INFO(this->get_logger(), "detect armor!");
            // std::cout<<"detect armor!"<<std::endl;
            double min_distance = DBL_MAX;
            for (auto &armor: armors) {
                auto_aim_interfaces::msg::Armor armor_msg;
                auto t0 = std::chrono::high_resolution_clock::now();
                bool success = armor_pose_estimator_->
                    extractArmorPoses(armor, imu_to_camera_, armor_msg);
                // auto t1 = std::chrono::high_resolution_clock::now();
                // double elapsed_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(t1 - t0).count();
                // RCLCPP_INFO(this->get_logger(), "imageCallback duration: %.3f ms", elapsed_ms);
                if (success) {
                    std::vector<cv::Point2f> image_points = armor.landmarks();
                    for (size_t i = 0; i < 6; ++i) {
                        armor_msg.detected_points[i].x = image_points[i].x; // 图像x坐标
                        armor_msg.detected_points[i].y = image_points[i].y; // 图像y坐标
                        // z保持0（图像坐标系为2D）
                    }
                    float image_distance = calculateDistanceToCenter(armor.center);
                    armor_msg.distance_to_image_center = image_distance;
                    //TODO:计算每个装甲板的面积
                    armor_msg.number = armor.number;
                    armor_msg.type = ARMOR_TYPE_STR[static_cast<int>(armor.type)];
                    armor_msg.color = armor_color_;
                    armor_msg.area = armor.area;
                    armor_msg = setPriority(armor, armor_msg, image_distance, program_mode, min_distance);
                    armors_msg_.armors.emplace_back(armor_msg);
                    // Fill the markers
                    if (debug_) {
                        armor_marker_.id++;
                        armor_marker_.scale.y = armor.type == ArmorType::SMALL ? 0.135 : 0.23;
                        armor_marker_.pose = armor_msg.pose;
                        text_marker_.id++;
                        // text_marker_.pose.position = armor_msg.pose.position;
                        // text_marker_.pose.position.y -= 0.1;
                        text_marker_.text = armor.classfication_result;
                        marker_array_.markers.emplace_back(armor_marker_);
                        marker_array_.markers.emplace_back(text_marker_);
                    }
                } else {
                    RCLCPP_WARN(this->get_logger(), "PnP failed!");
                }

            }
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "ArmorPoseEstimator is not initialized!");
    }
    //TODO:计算重投影装甲板和识别装甲板的IOU
    // RCLCPP_INFO(this->get_logger(),"publish armor msg!");
    armors_pub_->publish(armors_msg_);

    if (debug_) {
        auto final_time = this->now();
        auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;
        // std::cout<<"latancy: "<<latency<<std::endl;
        RCLCPP_DEBUG_STREAM(this->get_logger(), "Latency: " << latency << "ms");
        // 延时可视化
        std::stringstream latency_ss;
        latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
        auto latency_s = latency_ss.str();
        cv::putText(
                result_image, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);

        // 绘制相机中心
        cv::circle(result_image, cam_center_, 15, cv::Scalar(0, 255, 0), 2);
        // 绘制自瞄准心
        cv::circle(result_image, targeting_center_, 15, cv::Scalar(255, 0, 0), 2);
        cv::line(result_image, cv::Point(targeting_center_.x + 17, targeting_center_.y),
                    cv::Point(targeting_center_.x + 50, targeting_center_.y), cv::Scalar(255, 0, 0), 2);
        cv::line(result_image, cv::Point(targeting_center_.x - 17, targeting_center_.y),
                    cv::Point(targeting_center_.x - 50, targeting_center_.y), cv::Scalar(255, 0, 0), 2);
        cv::line(result_image, cv::Point(targeting_center_.x, targeting_center_.y + 17),
                    cv::Point(targeting_center_.x, targeting_center_.y + 50), cv::Scalar(255, 0, 0), 2);
        cv::line(result_image, cv::Point(targeting_center_.x, targeting_center_.y - 17),
                    cv::Point(targeting_center_.x, targeting_center_.y - 50), cv::Scalar(255, 0, 0), 2);
        // 发给电控点可视化
        cv::circle(result_image, {int(target_pose_pu(0, 0)), int(target_pose_pu(1, 0))}, 8, cv::Scalar(255, 255, 0), 1);
        if (resize_img_)
            cv::resize(result_image, result_image, cv::Size(), 0.5, 0.5);
        result_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", result_image).toImageMsg());


        // publishCompressedImage(image,img_msg);

        // Publishing marker
        publishMarkers();
    }

}

std::unique_ptr <TraditionalDetector> ArmorDetectorNode::initTraditionalDetector() {
    RCLCPP_INFO(this->get_logger(), "初始化传统识别！");
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = 255;
    int binary_thres = declare_parameter("binary_thres", 60, param_desc);

    TraditionalDetector::LightParams l_params = {
            .min_ratio = declare_parameter("light.min_ratio", 0.1),
            .max_ratio = declare_parameter("light.max_ratio", 0.4),
            .max_angle = declare_parameter("light.max_angle", 60.0),
            // .min_fill_ratio = declare_parameter("light.min_fill_ratio", 0.8),
            .color_diff_thresh = static_cast<int>(declare_parameter("light.color_diff_thresh", 25))};//默认25

    TraditionalDetector::ArmorParams a_params = {
            .min_light_ratio = declare_parameter("toltal_tradition.min_light_ratio", 0.7),
            //定值center_distance即为装甲板与灯条的宽长比
            .min_small_center_distance = declare_parameter("toltal_tradition.min_small_center_distance", 0.8),
            .max_small_center_distance = declare_parameter("toltal_tradition.max_small_center_distance", 3.2),
            .min_large_center_distance = declare_parameter("toltal_tradition.min_large_center_distance", 2.5),
            .max_large_center_distance = declare_parameter("toltal_tradition.max_large_center_distance", 5.5),
            // .min_outpost_center_distance = declare_parameter("armor.min_outpost_center_distance", 0.5),
            // .max_outpost_center_distance = declare_parameter("armor.max_outpost_center_distance", 5.5),
            //
            // .max_tilt_angle = declare_parameter("armor.max_tilt_angle", 2.0),
            .min_ratio_area = declare_parameter("toltal_tradition.min_ratio_area", 0.1),
            .max_angle_diff = declare_parameter("toltal_tradition.max_angle_diff", 20.0),//（角度制）
            .max_light_center_offset = declare_parameter("toltal_tradition.max_light_center_offset", 0.5),// 归一化后灯条的偏移量
            .max_angle = declare_parameter("toltal_tradition.max_angle", 50.0)};
    auto detector = std::make_unique<TraditionalDetector>(binary_thres, l_params, a_params);
    // Init classifier
    auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector");
    // auto model_path = pkg_path + "/model/armor_classifier.onnx";//zhongnan
    auto model_path =
    pkg_path + "/model/lenet.onnx";//zhongnan
    // auto model_path = pkg_path + "/model/mlp.onnx";//rps
    auto label_path = pkg_path + "/model/label.txt";
    double threshold = this->declare_parameter("toltal_tradition.classifier_threshold", 0.7);
    std::vector <std::string> ignore_classes =
            this->declare_parameter("toltal_tradition.ignore_classes", std::vector < std::string > {"negative"});
    detector->classifier =
            std::make_unique<NumberClassifier>(model_path, label_path, threshold, ignore_classes);
    count = 0;
    number = 0;
    detector->corner_corrector = std::make_unique<LightCornerCorrector>(debug_);
    return detector;
}

std::unique_ptr <NeuralNetDetector> ArmorDetectorNode::initNeuralNetDetector() {
    RCLCPP_INFO(this->get_logger(), "初始化网络识别");
    auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector");
    // auto model_path = pkg_path + "/model/miao1.trt";//注意更改路径
    double confidence_threshold = this->declare_parameter("net.confidence_threshold", 0.7);
    double nms_threshold = this->declare_parameter("net.nms_threshold", 0.3);
    use_tradition_correct_ = this->declare_parameter("use_tradition_correct", true);

    NeuralNetDetector::ArmorParams net_armor_params = {
            .min_light_ratio = declare_parameter("net.min_light_ratio", 0.3),
            .max_angle = declare_parameter("net.max_angle", 50.0),
            .max_angle_diff = declare_parameter("net.max_angle_diff", 10.0),
            .max_light_center_offset = declare_parameter("net.max_light_center_offset", 0.5),
            .min_width_length_radio = declare_parameter("net.min_width_length_radio", 0.8)
    };
    NeuralNetDetector::ArmorParams traditional_armor_params = {
            .min_light_ratio = declare_parameter("net.traditional_min_light_ratio", 0.3),
            .max_angle = declare_parameter("net.traditional_max_angle", 50.0),
            .max_angle_diff = declare_parameter("net.traditional_max_angle_diff", 10.0),
            .max_light_center_offset = declare_parameter("net.traditional_max_light_center_offset", 0.5),
            .min_width_length_radio = declare_parameter("net.traditional_min_width_length_radio", 0.8)
    };
    engine_name_ = declare_parameter("net.onnx_name", "aim0731.trt");

#ifdef USE_OPENVINO

    auto xml_path = pkg_path + "/model/new.xml";//注意更改路径
    auto bin_path = pkg_path + "/model/new.bin";
    auto detector = std::make_unique<NeuralNetDetector>(xml_path,bin_path,confidence_threshold, nms_threshold, net_armor_params,traditional_armor_params);
#else
    auto model_path = pkg_path + "/model/" + engine_name_;
    
    auto detector = std::make_unique<NeuralNetDetector>(model_path, confidence_threshold, nms_threshold,
                                                        net_armor_params, traditional_armor_params);
#endif

    detector->a_traditional_detector_ = initTraditionalDetector();


    return detector;
}

void ArmorDetectorNode::readLocalVideo(cv::Mat & image)
{
    if (!cap_.isOpened()) {
        RCLCPP_WARN(this->get_logger(), "Video capture is not open!");
        return;
    }

    // 读取帧
    bool read_success = cap_.read(image);

    // 视频播放结束后停止
    if (!read_success || image.empty())
    {
        RCLCPP_INFO(this->get_logger(), "Video ended, stopping.");
        if (video_timer_) {
            video_timer_->cancel();
        }
        return;
    }

    // 颜色通道转换
    if (image.channels() == 1)
    {
        cv::cvtColor(image, image, cv::COLOR_GRAY2RGB);
    }
    else if (image.channels() == 3)
    {
        cv::cvtColor(image, image, cv::COLOR_BGR2RGB);
    }
    else if (image.channels() == 4)
    {
        cv::cvtColor(image, image, cv::COLOR_BGRA2RGB);
    }
}


// void ArmorDetectorNode::update_params() {
//     resize_img_ = get_parameter("resize_img").as_bool();
//     if (use_net_) {//更新网络识别参数
//         const NeuralNetDetector::ArmorParams net_armor_params = {
//                 .min_light_ratio = get_parameter("net_min_light_ratio").as_double(),
//                 .max_angle = get_parameter("net_max_angle").as_double(),
//                 .max_angle_diff = get_parameter("net_max_angle_diff").as_double(),
//                 .max_light_center_offset = get_parameter("net_max_light_center_offset").as_double(),
//                 .min_width_length_radio = get_parameter("net_min_width_length_radio").as_double()
//         };
//         const NeuralNetDetector::ArmorParams traditional_armor_params = {
//                 .min_light_ratio = get_parameter("traditional_min_light_ratio").as_double(),
//                 .max_angle = get_parameter("traditional_max_angle").as_double(),
//                 .max_angle_diff = get_parameter("traditional_max_angle_diff").as_double(),
//                 .max_light_center_offset = get_parameter("traditional_max_light_center_offset").as_double(),
//                 .min_width_length_radio = get_parameter("traditional_min_width_length_radio").as_double()
//         };

//     } else {//更新传统识别参数
//         const TraditionalDetector::LightParams l_params = {
//                 .min_ratio = get_parameter("light.min_ratio").as_double(),
//                 .max_ratio = get_parameter("light.max_ratio").as_double(),
//                 .max_angle = get_parameter("light.max_angle").as_double(),
//                 // .min_fill_ratio = get_parameter("light.min_fill_ratio").as_double(),
//                 .color_diff_thresh = static_cast<int>(get_parameter("light.color_diff_thresh").as_int())};

//         const TraditionalDetector::ArmorParams a_params = {
//                 .min_light_ratio = get_parameter("armor.min_light_ratio").as_double(),
//                 .min_small_center_distance = get_parameter("armor.min_small_center_distance").as_double(),
//                 .max_small_center_distance = get_parameter("armor.max_small_center_distance").as_double(),
//                 .min_large_center_distance = get_parameter("armor.min_large_center_distance").as_double(),
//                 .max_large_center_distance = get_parameter("armor.max_large_center_distance").as_double(),
//                 // .max_tilt_angle = get_parameter("armor.max_tilt_angle").as_double(),//弃用
//                 .min_ratio_area = get_parameter("armor.min_ratio_area").as_double(),
//                 .max_angle_diff = get_parameter("armor.max_angle_diff").as_double(),//（角度制）
//                 .max_light_center_offset = get_parameter("armor.max_light_center_offset").as_double(),// 归一化后灯条的偏移量
//                 .max_angle = get_parameter("armor.max_angle").as_double()};

//         traditional_detector_->l = l_params;
//         traditional_detector_->a = a_params;

//         traditional_detector_->binary_thres = get_parameter("binary_thres").as_int();
//         traditional_detector_->classifier->threshold = get_parameter("classifier_threshold").as_double();
//     }

// }

rcl_interfaces::msg::SetParametersResult
    ArmorDetectorNode::onSetParameters(std::vector<rclcpp::Parameter> parameters) 
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "";

    for (const auto &param : parameters) {
        // 基础参数
        if (param.get_name() == "resize_img") {
            resize_img_ = param.as_bool();
        }
        
        // 网络识别相关参数
        else if (use_net_) {
            if (param.get_name() == "net.min_light_ratio") {
                neural_net_detector_->net_armor_params.min_light_ratio = param.as_double();
            } else if (param.get_name() == "net.max_angle") {
                neural_net_detector_->net_armor_params.max_angle = param.as_double();
            } else if (param.get_name() == "net.max_angle_diff") {
                neural_net_detector_->net_armor_params.max_angle_diff = param.as_double();
            } else if (param.get_name() == "net.max_light_center_offset") {
                neural_net_detector_->net_armor_params.max_light_center_offset = param.as_double();
            } else if (param.get_name() == "net.min_width_length_radio") {
                neural_net_detector_->net_armor_params.min_width_length_radio = param.as_double();
            } else if (param.get_name() == "net.traditional_min_light_ratio") {
                neural_net_detector_->traditional_armor_params.min_light_ratio = param.as_double();
            } else if (param.get_name() == "net.traditional_max_angle") {
                neural_net_detector_->traditional_armor_params.max_angle = param.as_double();
            } else if (param.get_name() == "net.traditional_max_angle_diff") {
                neural_net_detector_->traditional_armor_params.max_angle_diff = param.as_double();
            } else if (param.get_name() == "net.traditional_max_light_center_offset") {
                neural_net_detector_->traditional_armor_params.max_light_center_offset = param.as_double();
            } else if (param.get_name() == "net.traditional_min_width_length_radio") {
                neural_net_detector_->traditional_armor_params.min_width_length_radio = param.as_double();
            }
        }
        
        // 传统识别相关参数
        else if (!use_net_) {
            if (param.get_name() == "light.min_ratio") {
                traditional_detector_->l.min_ratio = param.as_double();
            } else if (param.get_name() == "light.max_ratio") {
                traditional_detector_->l.max_ratio = param.as_double();
            } else if (param.get_name() == "light.max_angle") {
                traditional_detector_->l.max_angle = param.as_double();
            } else if (param.get_name() == "toltal_tradition.min_light_ratio") {
                traditional_detector_->a.min_light_ratio = param.as_double();
            } else if (param.get_name() == "toltal_tradition.min_small_center_distance") {
                traditional_detector_->a.min_small_center_distance = param.as_double();
            } else if (param.get_name() == "toltal_tradition.max_small_center_distance") {
                traditional_detector_->a.max_small_center_distance = param.as_double();
            } else if (param.get_name() == "toltal_tradition.min_large_center_distance") {
                traditional_detector_->a.min_large_center_distance = param.as_double();
            } else if (param.get_name() == "toltal_tradition.max_large_center_distance") {
                traditional_detector_->a.max_large_center_distance = param.as_double();
            } else if (param.get_name() == "toltal_tradition.min_ratio_area") {
                traditional_detector_->a.min_ratio_area = param.as_double();
            } else if (param.get_name() == "toltal_tradition.max_angle_diff") {
                traditional_detector_->a.max_angle_diff = param.as_double();
            } else if (param.get_name() == "toltal_tradition.max_light_center_offset") {
                traditional_detector_->a.max_light_center_offset = param.as_double();
            } else if (param.get_name() == "toltal_tradition.max_angle") {
                traditional_detector_->a.max_angle = param.as_double();
            } else if (param.get_name() == "binary_thres") {
                traditional_detector_->binary_thres = param.as_int();
            } else if (param.get_name() == "toltal_tradition.classifier_threshold") {
                if (traditional_detector_->classifier) {
                    traditional_detector_->classifier->threshold = param.as_double();
                }
            }
        }
        
    }
    
    return result;
}

std::unique_ptr <Recorder> ArmorDetectorNode::createRecorder(const std::string &path) {
    namespace fs = std::filesystem;
    std::string home = std::getenv("HOME");
    std::filesystem::path dir_path = fs::path(home) / path;

    // 创建目录（如果不存在）
    fs::create_directories(dir_path);

    // 查找已有 .avi 文件数量
    int file_count = 0;
    for (const auto &entry: fs::directory_iterator(dir_path)) {
        if (entry.path().extension() == ".avi") {
            ++file_count;
        }
    }

    std::string filename = "video_" + std::to_string(file_count + 1) + ".avi";
    std::filesystem::path video_path = dir_path / filename;

    auto recorder = std::make_unique<Recorder>(
            video_path, 30, cv::Size(1440, 1080));
    recorder->start();
    RCLCPP_INFO(this->get_logger(), "Recorder started! Video file: %s", video_path.string().c_str());
    return recorder;
}

std::vector <Armor>
ArmorDetectorNode::detectArmorsByCV(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg, const cv::Mat &image) {
    // update_params();

    auto armors = traditional_detector_->detect(image);
    // Publish debug info
    if (debug_) {
        binary_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8", traditional_detector_->binary_img).toImageMsg());

        gray_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8",
                                    traditional_detector_->gray_img).toImageMsg());
        // Sort lights and armors data by x coordinate
        std::sort(
                traditional_detector_->debug_lights.data.begin(), traditional_detector_->debug_lights.data.end(),
                [](const auto &l1, const auto &l2) { return l1.center_x < l2.center_x; });
        std::sort(
                traditional_detector_->debug_armors.data.begin(), traditional_detector_->debug_armors.data.end(),
                [](const auto &a1, const auto &a2) { return a1.center_x < a2.center_x; });

        lights_data_pub_->publish(traditional_detector_->debug_lights);
        armors_data_pub_->publish(traditional_detector_->debug_armors);


        if (!armors.empty()) {
            auto all_num_img = traditional_detector_->getAllNumbersImage();
            number_img_pub_.publish(
                    *cv_bridge::CvImage(img_msg->header, "mono8", all_num_img).toImageMsg());
        }

    }

    return armors;
}

std::vector <Armor>
ArmorDetectorNode::detectArmorsByNet(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg, const cv::Mat &image) {
    // Update params
    // update_params();

    auto armors = neural_net_detector_->detect(image, use_tradition_correct_);

    // Publish debug info
    //TODO:优化这个简陋的debug部分，写烦了所以实在是非常简陋。。。方向包括 1. 将一张图像上由网络得出的多个roi二值化图拼成一张图片处理，
    //2.把网络识别的点可视化成灯条信息发布出来（现在这里发布的的debug_lights只有传统的灯条信息）
    if (debug_) {
        binary_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8",
                                    neural_net_detector_->a_traditional_detector_->binary_img).toImageMsg());
        gray_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8",
                                    neural_net_detector_->a_traditional_detector_->gray_img).toImageMsg());
        // Sort lights and armors data by x coordinate
        std::sort(
                neural_net_detector_->a_traditional_detector_->debug_lights.data.begin(),
                neural_net_detector_->a_traditional_detector_->debug_lights.data.end(),
                [](const auto &l1, const auto &l2) { return l1.center_x < l2.center_x; }
        );
        std::sort(
                neural_net_detector_->debug_armors.data.begin(), neural_net_detector_->debug_armors.data.end(),
                [](const auto &a1, const auto &a2) { return a1.center_x < a2.center_x; }
        );

        lights_data_pub_->publish(neural_net_detector_->a_traditional_detector_->debug_lights);
        armors_data_pub_->publish(neural_net_detector_->debug_armors);


        // std::sort(
        //   neural_net_detector_->debug_armors.data.begin(), neural_net_detector_->debug_armors.data.end(),
        //   [](const auto & a1, const auto & a2) { return a1.center_x < a2.center_x; });

        // armors_data_pub_->publish(neural_net_detector_->debug_armors);


    }
    return armors;
}

auto_aim_interfaces::msg::Armor ArmorDetectorNode::setPriority(Armor &armor,
                                                                auto_aim_interfaces::msg::Armor &armor_msg,
                                                                const float &image_distance, const int &program_mode,
                                                                double &min_distance) {

    if (program_mode == MODE::SENTRY_MODE) {
        // 哨兵模式根据装甲板数字
        if (armor.number == "3" || armor.number == "4") {//判断步兵的优先级
            armor.priority = target_priority.at(shoot_priority).at(armor.number);
            if (image_distance < min_distance) {
                min_distance = image_distance;
                armor.priority++;
            }
        } else {
            armor.priority = target_priority.at(shoot_priority).at(armor.number);
        }
    } else {
        armor.priority = 0;
    }
    // else{
    //   // 步兵模式根据离云台中心的距离
    //   // std::cout<<"步兵模式优先级"<<std::endl;
    //   geometry_msgs::msg::PoseStamped ps;
    //   ps.header = armors_msg_.header;
    //   ps.pose = armor_msg.pose;
    //   try {
    //     ps.pose = tf2_buffer_->transform(ps, "gimbal_link").pose;
    //   } catch (const tf2::ExtrapolationException & ex) {
    //     RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
    //     return armor_msg;
    //   }
    //   double distance = std::pow(ps.pose.position.y, 2) + std::pow(ps.pose.position.z, 2);
    //   armor.priority = 0;
    //   if(distance < min_distance)
    //   {
    //     min_distance = distance;
    //     armor.priority++;
    //   }
    // }
    armor_msg.priority = armor.priority;
    return armor_msg;
}

float ArmorDetectorNode::calculateDistanceToCenter(const cv::Point2f &image_point) {
    double cx = targeting_center_.x;
    double cy = targeting_center_.y;
    return cv::norm(image_point - cv::Point2f(cx, cy));
}

void ArmorDetectorNode::createDebugPublishers() {
    marker_pub_ =
            this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);
    lights_data_pub_ =
            this->create_publisher<auto_aim_interfaces::msg::DebugLights>("/detector/debug_lights", 10);
    armors_data_pub_ =
            this->create_publisher<auto_aim_interfaces::msg::DebugArmors>("/detector/debug_armors", 10);


    binary_img_pub_ = image_transport::create_publisher(this, "/detector/binary_img");
    gray_img_pub_ = image_transport::create_publisher(this, "/detector/gray_img");
    number_img_pub_ = image_transport::create_publisher(this, "/detector/number_img");
    result_img_pub_ = image_transport::create_publisher(this, "/detector/result_img");
    compressed_img_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("/detector/compressed_img", 10);
}

void ArmorDetectorNode::publishCompressedImage(cv::Mat image, sensor_msgs::msg::Image::SharedPtr img_msg) {
    (void) std::async(std::launch::async, [this, image, img_msg]() {
        sensor_msgs::msg::CompressedImage compressed_img_msg;
        cv::cvtColor(image, image, cv::COLOR_RGB2BGR);
        std::vector <uchar> compressed_img;
        cv::imencode(".jpg", image, compressed_img, {cv::IMWRITE_JPEG_QUALITY, 50});
        compressed_img_msg.header = img_msg->header;
        compressed_img_msg.format = "jpeg";
        compressed_img_msg.data = compressed_img;
        compressed_img_pub_->publish(compressed_img_msg);
    });
}

void ArmorDetectorNode::destroyDebugPublishers() {
    lights_data_pub_.reset();
    armors_data_pub_.reset();

    // initial_img_pub_.shutdown();
    binary_img_pub_.shutdown();
    gray_img_pub_.shutdown();
    number_img_pub_.shutdown();
    result_img_pub_.shutdown();
    compressed_img_pub_.reset();
}

void ArmorDetectorNode::publishMarkers() {
    using Marker = visualization_msgs::msg::Marker;
    armor_marker_.action = armors_msg_.armors.empty() ? Marker::DELETE : Marker::ADD;
    marker_array_.markers.emplace_back(armor_marker_);
    marker_pub_->publish(marker_array_);
}

}  // namespace rps::auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rps::auto_aim::ArmorDetectorNode)
