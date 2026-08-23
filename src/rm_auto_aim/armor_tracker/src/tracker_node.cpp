#include "armor_tracker/tracker_node.hpp"

// STD
#include <memory>
#include <vector>

namespace rps::auto_aim {
ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions &options)
: Node("armor_tracker", options) {
    RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

    // Maximum allowable armor distance in the XOY plane
    max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);

    debug_ = this->declare_parameter("debug", true);
    odom_aim_frame_ = this->declare_parameter("target_frame_odom_aim", "odom_aim");

    // Tracker
    tracker_ = std::make_unique<Tracker>();
    tracker_->outpost_model->tracking_thres = this->declare_parameter("OutpostModel.tracking_thres", 1);

    // Armor model



    // Enemy model
    // tracker_->enemy_model->q_xy_max = declare_parameter("EnemyModel.q_xy_max", 10.0);
    // tracker_->enemy_model->q_xy_min = declare_parameter("EnemyModel.q_xy_min", 10.0);
    // tracker_->enemy_model->q_z = declare_parameter("EnemyModel.q_z", 10.0);
    // tracker_->enemy_model->q_orient_yaw = declare_parameter("EnemyModel.q_orient_yaw", 10.0);
    // tracker_->enemy_model->q_radius = declare_parameter("EnemyModel.q_radius", 10.0);
    // tracker_->enemy_model->q_dz = declare_parameter("EnemyModel.q_dz", 10.0);
    // tracker_->enemy_model->r_yaw = declare_parameter("EnemyModel.r_yaw", 0.001);
    // tracker_->enemy_model->r_picth = declare_parameter("EnemyModel.r_picth", 0.001);
    // tracker_->enemy_model->r_distance = declare_parameter("EnemyModel.r_distance", 0.001);

    // Accelerator Model
    // tracker_->accelerator_model->q_v = declare_parameter("AcceleratorModel.q_v", 0.01);
    // tracker_->accelerator_model->q_a = declare_parameter("AcceleratorModel.q_a", 0.01);
    // tracker_->accelerator_model->q_v_a = declare_parameter("AcceleratorModel.q_v_a", 0.01);
    // tracker_->accelerator_model->r_v = declare_parameter("AcceleratorModel.r_v", 0.01);

    change_target_time_thres = declare_parameter("EnemyModel.change_target_time_thres", 0.3);

    // Outpost model
    tracker_->outpost_model->q_theta = declare_parameter("OutpostModel.q_theta", 10.0);
    tracker_->outpost_model->q_omega = declare_parameter("OutpostModel.q_omega", 10.0);
    tracker_->outpost_model->q_xy = declare_parameter("OutpostModel.q_xy", 10.0);
    tracker_->outpost_model->q_z = declare_parameter("OutpostModel.q_z", 10.0);
    tracker_->outpost_model->q_radius = declare_parameter("OutpostModel.q_radius", 10.0);
    tracker_->outpost_model->q_orient_yaw = declare_parameter("OutpostModel.q_orient_yaw", 10.0);
    tracker_->outpost_model->q_dz = declare_parameter("OutpostModel.q_dz", 10.0);

    tracker_->outpost_model->r_yaw = declare_parameter("OutpostModel.r_yaw", 0.001);
    tracker_->outpost_model->r_picth = declare_parameter("OutpostModel.r_picth", 0.001);
    tracker_->outpost_model->r_distance = declare_parameter("OutpostModel.r_distance", 0.001);
    tracker_->outpost_model->r_orient_yaw = declare_parameter("OutpostModel.r_orient_yaw", 0.001);

    lost_time_thres_outpost = declare_parameter("OutpostModel.lost_time_thres", 0.3);
    tracker_->outpost_model->min_dz_thres = declare_parameter("OutpostModel.min_dz_thres", 0.05);
    tracker_->outpost_model->max_dz_thres = declare_parameter("OutpostModel.max_dz_thres", 0.05);
    tracker_->outpost_model->yaw_diff_thres = declare_parameter("OutpostModel.yaw_diff_thres", 1.5);
    tracker_->outpost_model->position_diff_thres = declare_parameter("OutpostModel.position_diff_thres", 0.05);
    tracker_->outpost_model->max_match_distance = declare_parameter("OutpostModel.max_match_distance", 0.5);
    tracker_->outpost_model->is_fit_v_yaw = declare_parameter("OutpostModel.is_fit_v_yaw", false);

    tracker_->use_ba_ = this->declare_parameter("use_ba", true);


    last_time_ = this->now();

    // Camera info & PnPSolver init
    camera_name_ = this->declare_parameter("camera_name", "narrow_stereo");
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    auto camera_info_url = this->declare_parameter("camera_info_url", "package://rm_vision_bringup/config/camera_info.yaml");
    if (camera_info_manager_->validateURL(camera_info_url)) {
        camera_info_manager_->loadCameraInfo(camera_info_url);
        camera_info_msg_ = camera_info_manager_->getCameraInfo();
        tracker_->pnp_solver_ = std::make_unique<PnPSolver>(camera_info_msg_.k, 
                                                                camera_info_msg_.d, 
                                                                cv::SOLVEPNP_IPPE);// 采用
                                                                // cv::SOLVEPNP_ITERATIVE);// 采用迭代法求解PnP
        auto cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_msg_);
        tracker_->armor_pose_estimator_ = std::make_unique<ArmorPoseEstimator>(cam_info_);
        tracker_->armor_pose_estimator_->enableBA(tracker_->use_ba_);
        cam_info_sub_.reset();
    }else{
        RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    }

    // Subscriber with tf2 message_filter
    // tf2 relevant
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    // Create the timer interface before call to waitForTransform,
    // to avoid a tf2_ros::CreateTimerInterfaceException exception
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
            this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    // subscriber and filter
    armors_sub_.subscribe(this, "/detector/armors", rmw_qos_profile_sensor_data);
    target_frame_ = this->declare_parameter("target_frame", "odom_aim");
    tf2_filter_ = std::make_shared<tf2_filter>(
            armors_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
            this->get_node_clock_interface(), std::chrono::duration<int>(1));
    // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
    tf2_filter_->registerCallback(&ArmorTrackerNode::armorsCallback, this);

    recieve_sub_ = this->create_subscription<auto_aim_interfaces::msg::RecieveData>(
    "/recieve_pack", rclcpp::SensorDataQoS(),
    [this](const auto_aim_interfaces::msg::RecieveData::SharedPtr msg){
        tracker_->shoot_speed = msg->shoot_speed;
        tracker_->gimbal_pose.pitch = D2R(msg->pitch);
        tracker_->gimbal_pose.yaw = D2R(msg->yaw);
    }
    );

    // Measurement publisher (for debug usage)
    odd_armor_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/odd_armor_info", rclcpp::SensorDataQoS());
    even_armor_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/even_armor_info", rclcpp::SensorDataQoS());
    outpose_armor_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/outpose_armor_info",rclcpp::SensorDataQoS());

    // predict publisher (for debug usage)
    predict_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerPredict>("/tracker/predict", rclcpp::SensorDataQoS());

    // Publisher
    target_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerTarget>("/tracker/target", rclcpp::SensorDataQoS());


    // Set dynamic parameter callback
    on_set_parameters_callback_handle_ =
    this->add_on_set_parameters_callback(std::bind(
        &ArmorTrackerNode::onSetParameters, this, std::placeholders::_1));
    
    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    position_marker_.ns = "position";
    position_marker_.type = visualization_msgs::msg::Marker::SPHERE;//球体
    position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
    position_marker_.color.a = 0.3;
    position_marker_.color.r = 0.5;
    position_marker_.color.g = 0.5;
    position_marker_.color.b = 0.5;
    linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;//箭头
    linear_v_marker_.ns = "linear_v";
    linear_v_marker_.scale.x = 0.03;
    linear_v_marker_.scale.y = 0.05;
    linear_v_marker_.color.a = 0.5;
    linear_v_marker_.color.r = 1.0;
    linear_v_marker_.color.g = 1.0;
    angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;//箭头
    angular_v_marker_.ns = "angular_v";
    angular_v_marker_.scale.x = 0.03;
    angular_v_marker_.scale.y = 0.05;
    angular_v_marker_.color.a = 0.5;
    angular_v_marker_.color.b = 1.0;
    angular_v_marker_.color.g = 1.0;
    armor_marker_.ns = "armors";
    armor_marker_.type = visualization_msgs::msg::Marker::CUBE;//立方体
    armor_marker_.scale.x = 0.03;
    armor_marker_.scale.z = 0.125;
    armor_marker_.color.a = 0.3;
    armor_marker_.color.g = 1.0;
    enemy_marker_.ns = "enemy";
    enemy_marker_.type = visualization_msgs::msg::Marker::CUBE;//立方体
    enemy_marker_.scale.x = 0.03;
    enemy_marker_.scale.y = 0.1;
    enemy_marker_.scale.z = 0.1;
    enemy_marker_.color.a = 0.5;
    enemy_marker_.color.r = 1.0;
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);

    // RCLCPP_INFO(this->get_logger(), "TrackerNode 初始化完成!");
}

void ArmorTrackerNode::armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg) {
    // RCLCPP_INFO(this->get_logger(), "进入armorsCallback！");
    // update_params();
    
    // if(armors_msg->armors.empty())  return;
    

    //Tranform armor position from image frame to world coordinate
    for (auto &armor: armors_msg->armors) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = armors_msg->header;
        ps.pose = armor.pose;
        try {
            armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
        } catch (const tf2::TransformException &ex) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *this->get_clock(), 500, "Error while transforming %s", ex.what());
            return;
        }
    }
    // if(armors_msg->armors.size() == 0) std::cout<<"追踪装甲有size() 异常 为0"<<std::endl;


// Filter abnormal armors
armors_msg->armors.erase(
    std::remove_if(
        armors_msg->armors.begin(), armors_msg->armors.end(),
        [this](const auto_aim_interfaces::msg::Armor &armor) {
                return (abs(armor.pose.position.z) > 1.2 && armor.number !="outpost")||
                // return (abs(armor.pose.position.z) > 5 && armor.number !="outpost")||
                Eigen::Vector2d(armor.pose.position.x, armor.pose.position.y).norm() >
                max_armor_distance_;
            }),
    armors_msg->armors.end());

    // Init message
    auto_aim_interfaces::msg::TrackerInfo odd_armor_info, even_armor_info,outpose_info;
    auto_aim_interfaces::msg::TrackerPredict tracker_predict;
    auto_aim_interfaces::msg::TrackerTarget tracker_target;

    rclcpp::Time time = armors_msg->header.stamp;
    odd_armor_info.header.stamp = even_armor_info.header.stamp = outpose_info.header.stamp=tracker_predict.header.stamp = tracker_target.header.stamp= time;
    odd_armor_info.header.frame_id = even_armor_info.header.frame_id = outpose_info.header.frame_id = tracker_predict.header.frame_id = tracker_target.header.frame_id =
    target_frame_;

    dt_ = (time - last_time_).seconds();
    // RCLCPP_INFO(this->get_logger(), "armorsCallback dt: %f", dt_);
    last_time_ = time;
    tracker_->dt = dt_;
    // tracker_->enemy_model->lost_thres = lost_time_thres_enemy;
    tracker_->outpost_model->lost_thres = lost_time_thres_outpost;
    tracker_->change_armor_thres = change_target_time_thres;
    //判断是否处于跟踪状态
    bool tracked_state = (tracker_->outpost_model->tracker_state != LOST);
                    // || (tracker_->enemy_model->tracker_state != LOST) ;
    //寻找跟踪目标
    bool success = tracker_->findTrackedArmor(armors_msg,tracked_state);
    // std::cout<<"success "<<success<<std::endl;
    // RCLCPP_INFO(get_logger(), "findTrackedArmor!");
    //更新跟踪装甲板
    tracker_->updateTrackedArmor(armors_msg);
    // RCLCPP_INFO(get_logger(), "updateTrackedArmor!");
    //推入跟踪器
    tracker_->pushTrakcer(success);
    // RCLCPP_INFO(get_logger(), "pushTrakcer!");

    //根据不同类型装甲板发布跟踪消息
    if(tracker_->trackered_enemy_id == "outpost"){
        if(tracker_->outpost_model->tracker_state == TEMP_LOST || tracker_->outpost_model->tracker_state == TRACKING){
            //观测信息

            // std::cout<<"发布预测信息"<<std::endl;
            //先验估计
            tracker_predict.enemy.position.x = tracker_->outpost_model->pri_estimation[0];
            tracker_predict.enemy.position.y = tracker_->outpost_model->pri_estimation[2];
            tracker_predict.enemy.position.z = tracker_->outpost_model->pri_estimation[4];
            tracker_predict.enemy.orient_yaw = tracker_->outpost_model->pri_estimation[6];
            tracker_predict.enemy.velocity.x = tracker_->outpost_model->pri_estimation[1];
            tracker_predict.enemy.velocity.y = tracker_->outpost_model->pri_estimation[3];
            tracker_predict.enemy.velocity.z = tracker_->outpost_model->pri_estimation[5];
            tracker_predict.enemy.v_yaw = tracker_->outpost_model->pri_estimation[7]; 
            // std::cout<<"发布预测信息"<<std::endl;
            //后验估计
            // std::cout<<"trackered_enemy_id: "<<tracker_->trackered_enemy_id<<std::endl;
            tracker_target.id = tracker_->trackered_enemy_id;
            
            tracker_target.armors_num = tracker_->enemy_armor_num;
            // std::cout<<"armors_num: "<<tracker_->enemy_armor_num<<std::endl;
            tracker_target.enemy.position.x = tracker_->outpost_model->post_estimation[0];
            tracker_target.enemy.position.y = tracker_->outpost_model->post_estimation[2];
            tracker_target.enemy.position.z = tracker_->outpost_model->post_estimation[4];
            tracker_target.enemy.orient_yaw = tracker_->outpost_model->post_estimation[6];
            tracker_target.enemy.velocity.x = tracker_->outpost_model->post_estimation[1];
            tracker_target.enemy.velocity.y = tracker_->outpost_model->post_estimation[3];
            tracker_target.enemy.velocity.z = tracker_->outpost_model->post_estimation[5];
            tracker_target.enemy.v_yaw = tracker_->outpost_model->post_estimation[7];// TODO:改成发拟合的转速
            tracker_target.enemy.dz = tracker_->outpost_model->post_estimation[8];
            tracker_target.enemy.dz2 = tracker_->outpost_model->post_estimation[9];
            // std::cout << "tracker_target.enemy.dz: " << tracker_target.enemy.dz << std::endl;
            tracker_target.enemy.radius_1 = tracker_->outpost_model->post_estimation[10];
            tracker_target.enemy.radius_2 = tracker_->outpost_model->post_estimation[10];
            tracker_target.enemy.tracking = true;
            tracker_target.match_state = tracker_->match_state;
            //前哨站解算不使用match_state，不对前哨站进行单装甲板锁定//?我在这说什么我怎么听不懂
            for(size_t i = 0; i < tracker_->tracked_armors.size(); i++){
                publishArmorInfo(outpose_info,i);
                outpose_armor_pub_->publish(outpose_info);
            }
        }
    }
    // else{
    //     // EnemyModel 分支
    //     // for(size_t i = 0; i < tracker_->tracked_armors.size(); i++){
    //     //     if(tracker_->tracked_armors[i].index_of_enemy % 2 == 0){
    //     //         publishArmorInfo(even_armor_info, i);
    //     //         even_armor_pub_->publish(even_armor_info);
    //     //     }else{
    //     //         publishArmorInfo(odd_armor_info, i);
    //     //         odd_armor_pub_->publish(odd_armor_info);
    //     //     }
    //     // }
    //     // // 发布enemy model信息
    //     // if(tracker_->enemy_model->tracker_state == TEMP_LOST || tracker_->enemy_model->tracker_state == TRACKING){
    //     //     ...
    //     // }
    // }

    predict_pub_->publish(tracker_predict);
    target_pub_->publish(tracker_target);
    if (debug_) {
        publishMarkers(tracker_target);
    }
    // std::cout<<"---------------------------------"<<std::endl;
}

void ArmorTrackerNode::publishArmorInfo(auto_aim_interfaces::msg::TrackerInfo &armor_info, const int &index){
    armor_info.meas.position.x = tracker_->tracked_armors[index].meas.x;
    armor_info.meas.position.y = tracker_->tracked_armors[index].meas.y;
    armor_info.meas.position.z = tracker_->tracked_armors[index].meas.z;
    armor_info.meas.yaw = tracker_->tracked_armors[index].meas.yaw;
    armor_info.meas.pitch = tracker_->tracked_armors[index].meas.pitch;
    armor_info.meas.distance = tracker_->tracked_armors[index].meas.distance;
    armor_info.meas.orient_yaw = tracker_->tracked_armors[index].meas.orient_yaw;

    armor_info.pri_e_armor.position.x = tracker_->tracked_armors[index].pri_e_A.x;
    armor_info.pri_e_armor.position.y = tracker_->tracked_armors[index].pri_e_A.y;
    armor_info.pri_e_armor.position.z = tracker_->tracked_armors[index].pri_e_A.z;
    armor_info.pri_e_armor.yaw = tracker_->tracked_armors[index].pri_e_A.yaw;
    armor_info.pri_e_armor.pitch = tracker_->tracked_armors[index].pri_e_A.pitch;
    armor_info.pri_e_armor.distance = tracker_->tracked_armors[index].pri_e_A.distance;
    armor_info.pri_e_armor.orient_yaw = tracker_->tracked_armors[index].pri_e_A.orient_yaw;

    armor_info.post_e_armor.position.x = tracker_->tracked_armors[index].post_e_A.x;
    armor_info.post_e_armor.position.y = tracker_->tracked_armors[index].post_e_A.y;
    armor_info.post_e_armor.position.z = tracker_->tracked_armors[index].post_e_A.z;
    armor_info.post_e_armor.yaw = tracker_->tracked_armors[index].post_e_A.yaw;
    armor_info.post_e_armor.pitch = tracker_->tracked_armors[index].post_e_A.pitch;
    armor_info.post_e_armor.distance = tracker_->tracked_armors[index].post_e_A.distance;
    armor_info.post_e_armor.orient_yaw = tracker_->tracked_armors[index].post_e_A.orient_yaw;


    armor_info.pri_e_enemy.position.x = tracker_->tracked_armors[index].pri_e_E.x;
    armor_info.pri_e_enemy.position.y = tracker_->tracked_armors[index].pri_e_E.y;
    armor_info.pri_e_enemy.position.z = tracker_->tracked_armors[index].pri_e_E.z;
    armor_info.pri_e_enemy.yaw = tracker_->tracked_armors[index].pri_e_E.yaw;
    armor_info.pri_e_enemy.pitch = tracker_->tracked_armors[index].pri_e_E.pitch;
    armor_info.pri_e_enemy.distance = tracker_->tracked_armors[index].pri_e_E.distance;
    armor_info.pri_e_enemy.orient_yaw = tracker_->tracked_armors[index].pri_e_E.orient_yaw;

    armor_info.post_e_enemy.position.x = tracker_->tracked_armors[index].post_e_E.x;
    armor_info.post_e_enemy.position.y = tracker_->tracked_armors[index].post_e_E.y;
    armor_info.post_e_enemy.position.z = tracker_->tracked_armors[index].post_e_E.z;
    armor_info.post_e_enemy.yaw = tracker_->tracked_armors[index].post_e_E.yaw;
    armor_info.post_e_enemy.pitch = tracker_->tracked_armors[index].post_e_E.pitch;
    armor_info.post_e_enemy.distance = tracker_->tracked_armors[index].post_e_E.distance;
    armor_info.post_e_enemy.orient_yaw = tracker_->tracked_armors[index].post_e_E.orient_yaw;
}

// TODO:两个模型的可视化
void ArmorTrackerNode::publishMarkers(const auto_aim_interfaces::msg::TrackerTarget &tracker_target) {
    // std::cout<<"publishMarker!"<<std::endl;
    position_marker_.header = tracker_target.header;
    linear_v_marker_.header = tracker_target.header;
    angular_v_marker_.header = tracker_target.header;
    armor_marker_.header = tracker_target.header;
    enemy_marker_.header = tracker_target.header;

    visualization_msgs::msg::MarkerArray marker_array;
    // 绘制整车观测模型
    if (tracker_target.enemy.tracking) {
        double orient_yaw = tracker_target.enemy.orient_yaw, r1 = tracker_target.enemy.radius_1, r2 = tracker_target.enemy.radius_2;
        double xc = tracker_target.enemy.position.x, yc = tracker_target.enemy.position.y, za = tracker_target.enemy.position.z;
        double vx = tracker_target.enemy.velocity.x, vy = tracker_target.enemy.velocity.y, vz = tracker_target.enemy.velocity.z;
        double dz = tracker_target.enemy.dz;
        double dz2 = tracker_target.enemy.dz2;

        position_marker_.action = visualization_msgs::msg::Marker::ADD;
        position_marker_.pose.position.x = xc;
        position_marker_.pose.position.y = yc;
        position_marker_.pose.position.z = za;
        if(tracker_target.id == "outpost")
        {
            position_marker_.pose.position.z = za;
        }
        linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
        linear_v_marker_.points.clear();
        linear_v_marker_.points.emplace_back(position_marker_.pose.position);
        geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
        arrow_end.x += vx / 2;
        arrow_end.y += vy / 2;
        arrow_end.z += vz / 2;
        linear_v_marker_.points.emplace_back(arrow_end);

        angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
        angular_v_marker_.points.clear();
        angular_v_marker_.points.emplace_back(position_marker_.pose.position);
        arrow_end = position_marker_.pose.position;
        arrow_end.z += tracker_target.enemy.v_yaw / M_PI;
        angular_v_marker_.points.emplace_back(arrow_end);

        enemy_marker_.action = visualization_msgs::msg::Marker::ADD;
        enemy_marker_.scale.y = tracker_target.id == "1" ? 0.23 : 0.135;
        bool is_current_pair = true;
        size_t a_n = tracker_target.armors_num;
        geometry_msgs::msg::Point p_a;
        double r = 0;
        for (size_t i = 0; i < a_n; i++) {
            double tmp_yaw = orient_yaw + i * (2 * M_PI / a_n);
            // Only 4 armors has 2 radius and height
            if (a_n == 4) {
                r = is_current_pair ? r1 : r2;
                p_a.z = za + (is_current_pair ? 0 : dz);
                is_current_pair = !is_current_pair;
            } else if(a_n == 3) {
                r = r1;
                // 对于前哨站(outpost)只有3个装甲板的情况
                p_a.z = za;
                if (i == 1) {
                    p_a.z += dz;
                }
                else if (i == 2) {
                    p_a.z += dz2;
                }
            }
            p_a.x = xc - r * cos(tmp_yaw);
            p_a.y = yc - r * sin(tmp_yaw);

            enemy_marker_.id = i;
            enemy_marker_.pose.position = p_a;
            tf2::Quaternion q;
            q.setRPY(0, tracker_target.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
            enemy_marker_.pose.orientation = tf2::toMsg(q);
            marker_array.markers.emplace_back(enemy_marker_);
        }
    } else {
        position_marker_.action = visualization_msgs::msg::Marker::DELETE;
        linear_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
        angular_v_marker_.action = visualization_msgs::msg::Marker::DELETE;

        enemy_marker_.action = visualization_msgs::msg::Marker::DELETE;
        marker_array.markers.emplace_back(enemy_marker_);
    }

    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.scale.y = tracker_target.id == "1" ? 0.23 : 0.135;
    geometry_msgs::msg::Point a_p;
    // int index = 0;
    // for(const auto& armor : {tracker_target.odd_armor, tracker_target.even_armor}){
    //     double orient_yaw = armor.orient_yaw;
    //     a_p.x = armor.position.x;
    //     a_p.y = armor.position.y;
    //     a_p.z = armor.position.z;
    //     armor_marker_.id = index++;
    //     armor_marker_.pose.position = a_p;
    //     tf2::Quaternion q;
    //     q.setRPY(0, tracker_target.id == "outpost" ? -0.26 : 0.26, orient_yaw);
    //     armor_marker_.pose.orientation = tf2::toMsg(q);
    //     marker_array.markers.emplace_back(armor_marker_);
    // }
    marker_array.markers.emplace_back(position_marker_);
    marker_array.markers.emplace_back(linear_v_marker_);
    marker_array.markers.emplace_back(angular_v_marker_);
    marker_pub_->publish(marker_array);
}

rcl_interfaces::msg::SetParametersResult
ArmorTrackerNode::onSetParameters(std::vector<rclcpp::Parameter> parameters) 
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "";

    for (const auto &param : parameters) {
        // EnemyModel 参数
        // if (param.get_name() == "EnemyModel.q_xy_max") {
        //     tracker_->enemy_model->q_xy_max = param.as_double();
        // } ... 

        // OutpostModel 参数
        if (param.get_name() == "OutpostModel.q_theta") {
            tracker_->outpost_model->q_theta = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_omega") {
            tracker_->outpost_model->q_omega = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_xy") {
            tracker_->outpost_model->q_xy = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_z") {
            tracker_->outpost_model->q_z = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_radius") {
            tracker_->outpost_model->q_radius = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_orient_yaw") {
            tracker_->outpost_model->q_orient_yaw = param.as_double();
        } else if (param.get_name() == "OutpostModel.q_dz") {
            tracker_->outpost_model->q_dz = param.as_double();
        } else if (param.get_name() == "OutpostModel.r_yaw") {
            tracker_->outpost_model->r_yaw = param.as_double();
        } else if (param.get_name() == "OutpostModel.r_picth") {
            tracker_->outpost_model->r_picth = param.as_double();
        } else if (param.get_name() == "OutpostModel.r_distance") {
            tracker_->outpost_model->r_distance = param.as_double();
        } else if (param.get_name() == "OutpostModel.r_orient_yaw") {
            tracker_->outpost_model->r_orient_yaw = param.as_double();
       } else if (param.get_name() == "OutpostModel.yaw_diff_thres") {
            tracker_->outpost_model->yaw_diff_thres = param.as_double();            
        } else if (param.get_name() == "OutpostModel.min_dz_thres") {
            tracker_->outpost_model->min_dz_thres = param.as_double();        
        } else if (param.get_name() == "OutpostModel.max_dz_thres") {
            tracker_->outpost_model->max_dz_thres = param.as_double();
        } else if (param.get_name() == "OutpostModel.position_diff_thres") {
            tracker_->outpost_model->position_diff_thres = param.as_double();
        } else if (param.get_name() == "OutpostModel.max_match_distance") {
            tracker_->outpost_model->max_match_distance = param.as_double();
        } else if (param.get_name() == "OutpostModel.is_fit_v_yaw") {
            tracker_->outpost_model->is_fit_v_yaw = param.as_bool();
        }
    }
    
    return result;
}

}  // namespace rps::auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rps::auto_aim::ArmorTrackerNode)
