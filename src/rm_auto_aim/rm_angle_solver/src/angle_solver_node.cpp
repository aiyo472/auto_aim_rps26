
#include <cmath>
#include "rm_angle_solver/angle_solver_node.hpp"
namespace rps::angle_solver
{
RMAngleSolver::RMAngleSolver(const rclcpp::NodeOptions & options)
: Node("rm_angle_solver", options)
{   
    RCLCPP_INFO(this->get_logger(), "Starting AngleSolverNode!");

    angle_solver_ = std::make_unique<AngleSolver>();
    //设置默认值
    setparams();

    aiming_point_.header.frame_id = "odom_aim";
    aiming_point_.ns = "aiming_point";
    aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
    aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
    aiming_point_.color.g = 1.0;
    aiming_point_.color.a = 1.0;
    aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

    aimming_line_marker_.ns = "aimming_line";
    aimming_line_marker_.type = visualization_msgs::msg::Marker::ARROW;
    aimming_line_marker_.scale.x = 0.03;
    aimming_line_marker_.scale.y = 0.05;
    aimming_line_marker_.color.a = 1.0;
    aimming_line_marker_.color.r = 1.0;
    aimming_line_marker_.color.b = 1.0;
    aimming_line_marker_.color.g = 1.0;

    trajectory_marker_.ns = "trajectory";
    trajectory_marker_.type = visualization_msgs::msg::Marker::POINTS;
    trajectory_marker_.scale.x = 0.04;
    trajectory_marker_.scale.y = 0.04;
    trajectory_marker_.color.a = 1.0;
    trajectory_marker_.color.r = 1.0;
    trajectory_marker_.color.g = 0.0;
    trajectory_marker_.color.b = 0.0;
    trajectory_marker_.points.clear();

    marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("angle_solver/marker", 10);
   
    // latency_sub_ = this->create_subscription<std_msgs::msg::Float64>(
    //     "/latency", rclcpp::SensorDataQoS(),[this](const std_msgs::msg::Float64::SharedPtr msg ){
    //     // angle_solver_->img_to_send = msg->data / 1000.0;
    // });

    robot_status_sub_  = this->create_subscription<auto_aim_interfaces::msg::RecieveData>(
        "/recieve_pack", rclcpp::SensorDataQoS(),
        std::bind(&RMAngleSolver::robotStatusCallBack, this, std::placeholders::_1));

        
    target_pose_pub_ = this->create_publisher<auto_aim_interfaces::msg::TargetPose>(
        "/target_pose",rclcpp::SensorDataQoS());

    send_pack_pub_  = this->create_publisher<auto_aim_interfaces::msg::SendData>(
        "/send_pack", rclcpp::SensorDataQoS());

    rclcpp::QoS lock_enemy_qos(rclcpp::KeepLast(20));
    lock_enemy_qos.best_effort();
    sentry_lock_pub_ = this->create_publisher<rm_interfaces::msg::SentryLockEnemy>(
        "/sentry/lock_enemy", lock_enemy_qos);

    angle_solver_pub_  = this->create_publisher<auto_aim_interfaces::msg::Anglesolver>(
        "/angle_solver", rclcpp::SensorDataQoS());

    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::TrackerTarget>(
        "/tracker/target", rclcpp::SensorDataQoS(),
        std::bind(&RMAngleSolver::angleSolverCallBack, this, std::placeholders::_1)
        );

    if (program_mode_ == MODE::SENTRY_MODE) {
        shoot_priority_sub_ = this->create_subscription<rm_interfaces::msg::ShootPriority>(
            "/shoot_priority",
            rclcpp::SensorDataQoS(),
            [this](const rm_interfaces::msg::ShootPriority::SharedPtr msg) {
                angle_solver_->go_island_ = static_cast<bool>(msg->go_island);
            }
        );
    }

    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
        this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    
}


void RMAngleSolver::robotStatusCallBack(const auto_aim_interfaces::msg::RecieveData::SharedPtr msg){
    //TODO:给每个云台位姿一个时间戳
    //暂时每次用最新的云台数据，减少延时影响
    const double timestamp = static_cast<double>(msg->header.stamp.sec) 
                            + static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    angle_solver_->shoot_speed = msg->shoot_speed;
    //弹速过低使用默认弹速
    if( angle_solver_->shoot_speed < 15 && 
        (program_mode_ == MODE::SENTRY_MODE ||program_mode_ == MODE::INFANTRY_MODE))
    {
        angle_solver_->shoot_speed = default_small_shoot_speed_;
        RCLCPP_WARN(this->get_logger(), "Shoot speed is too low (%.2f m/s), using default value------小弹丸兵种",
                    angle_solver_->shoot_speed);
    } else if(  angle_solver_->shoot_speed < 8 && 
                program_mode_ == MODE::HERO_MODE)
    {
        angle_solver_->shoot_speed = default_big_shoot_speed_;
        RCLCPP_WARN(this->get_logger(), "Shoot speed is too low (%.2f m/s), using default value------英雄",
                    angle_solver_->shoot_speed);
    }
    angle_solver_->cur_gimbal_pose = GimbalPose(msg->yaw, msg->pitch, 0.0,timestamp);
    angle_solver_->shoot_frequency = msg->shoot_frequency;
    this->mode = msg->mode;

}

// TODO:火控精细化
void RMAngleSolver::angleSolverCallBack(const auto_aim_interfaces::msg::TrackerTarget::SharedPtr msg){
    if(this->mode != 0)
    {
        return;
    }
    // update_params();
    // RCLCPP_INFO(this->get_logger(), "进入angleSolverCallBack!");

    if(msg->enemy.tracking){
        // test_print();
        // std::cout<<"tracking armor!"<<std::endl;
        angle_solver_->armors_num = msg->armors_num;
        angle_solver_->armor_type = msg->id == "1" ? "LARGE" : "SMALL";
        angle_solver_->this_image_timestamp = static_cast<double>(msg->header.stamp.sec) 
                                            + static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
                                                    // angle_solver_->accelerator = sqrt(pow(msg->enemy.a_x,2)+pow(msg->enemy.a_y,2));
        // angle_solver_->accelerator = sqrt(pow(msg->enemy.a_x,2)+pow(msg->enemy.a_y,2));
        // //获取图片帧云台位姿
        // try {
        //     auto gimbal_tf =
        //     tf2_buffer_->lookupTransform(msg.header.frame_id, "gimbal_link", tf2::TimePointZero);//tf2::TimePointZero当前时刻云台位姿
        //     auto msg_q = gimbal_tf.transform.rotation;
        //     Eigen::Vector3d rpy;
        //     tf2::Quaternion tf_q;
        //     tf2::fromMsg(msg_q, tf_q);
        //     tf2::Matrix3x3(tf_q).getRPY(rpy[0], rpy[1], rpy[2]);
        //     angle_solver_->this_image_gimbal_pose = GimbalPose(rpy[2], rpy[1], rpy[0], angle_solver_->this_image_timestamp);
        //     // rpy_[1] = -rpy_[1];
        // } catch (tf2::TransformException &ex) {
        //     RCLCPP_ERROR(this->get_logger("armor_solver"), "{}", ex.what());
        //     throw ex;
        // }
        bool successs = this->solve(*msg); //返回攻击装甲板的xyz
        if(!successs)
        {
            RCLCPP_WARN(this->get_logger(), "solve failed!");
        }
        if(successs){
            if(program_mode_ == MODE::SENTRY_MODE){
                send_msg.attack_choice = 1;//锁敌
                sentry_lock_enemy_msg.lock_enemy_id = label_to_id_[msg->id];
                sentry_lock_pub_->publish(sentry_lock_enemy_msg);
            }
            if(program_mode_ == MODE::HERO_MODE)
            {
                send_msg.enemy_number = label_to_id_[msg->id];
            }
            send_msg.header.stamp = msg->header.stamp;
            send_msg.yaw = angle_solver_->target_gimbal_pose.yaw;  
            send_msg.pitch = angle_solver_->target_gimbal_pose.pitch;                                                                                                                                                            
            send_msg.enable_shoot = angle_solver_->enable_shoot;
            send_msg.aim_state = ProgramStatus::ATTACK;
            send_pack_pub_->publish(send_msg);
            sentry_lock_pub_->publish(sentry_lock_enemy_msg);
            
        }else{
            if(program_mode_ == MODE::SENTRY_MODE){
                sentry_lock_enemy_msg.lock_enemy_id = 0;
                sentry_lock_pub_->publish(sentry_lock_enemy_msg);
            }
            if(program_mode_ == MODE::HERO_MODE){
                send_msg.enemy_number = 0;//给英雄发0或66都是未识别到敌人
            }
            send_msg.header.stamp = msg->header.stamp;
            send_msg.yaw = 0.0;
            send_msg.pitch = 0.0;
            send_msg.enable_shoot = false;
            send_msg.aim_state = ProgramStatus::ALIVE;
            send_pack_pub_->publish(send_msg);
            sentry_lock_pub_->publish(sentry_lock_enemy_msg);
        }

        
        target_pose_msg.header = msg->header;
        target_pose_msg.pose.position.x = target_pose[0];
        target_pose_msg.pose.position.y = target_pose[1];
        target_pose_msg.pose.position.z = target_pose[2];
        target_pose_pub_->publish(target_pose_msg);
        angle_solver_msg.header.stamp = msg->header.stamp;
        angle_solver_msg.abs_angle = angle_solver_->abs_angle;
        angle_solver_msg.gimbal_yaw_error = angle_solver_->gimbal_yaw_error;
        angle_solver_msg.gimbal_pitch_error = angle_solver_->gimbal_pitch_error;
        angle_solver_msg.predict_time = angle_solver_->hit_time;
        angle_solver_msg.predict_gimbal_yaw = mpc_predict_gimbal_pose_.yaw;
        angle_solver_msg.predict_gimbal_pitch = mpc_predict_gimbal_pose_.pitch;
        angle_solver_msg.debug_armor_model_gimbal_yaw = angle_solver_->debug_armor_model_gimbal_yaw;
        angle_solver_msg.debug_armor_model_gimbal_pitch = angle_solver_->debug_armor_model_gimbal_pitch;
        // angle_solver_msg.debug_enemy_model_gimbal_yaw = angle_solver_->debug_enemy_model_gimbal_yaw;
        // angle_solver_msg.debug_enemy_model_gimbal_pitch = angle_solver_->debug_enemy_model_gimbal_pitch;
        angle_solver_msg.is_gimbal_rotate = angle_solver_->is_gimbal_rotate;
        angle_solver_msg.dt = dt_ * 1000.0;
        angle_solver_msg.target_armor_index = angle_solver_->target_armor_index;

        // angle_solver_msg.accelerator = angle_solver_->accelerator;
        angle_solver_pub_->publish(angle_solver_msg);
        if(debug_){
            publishMarkers(*msg,target_pose,send_msg);
        }

        
    }else{
        if(program_mode_ == MODE::SENTRY_MODE){
            send_msg.attack_choice = 2;//巡逻
            sentry_lock_enemy_msg.lock_enemy_id = 0;
            sentry_lock_pub_->publish(sentry_lock_enemy_msg);
        }
        if(program_mode_ == MODE::HERO_MODE)
        {
            send_msg.enemy_number = 0;//给英雄发0或66都是未识别到敌人
            send_msg.edgemode = false;
        }
        send_msg.header.stamp = msg->header.stamp;
        send_msg.yaw = 0;
        send_msg.pitch = 0;
        send_msg.enable_shoot = 0;
        //TODO:改一下结构体，AIM_STATE::ATTACK锁定，发AIM_STATE::ALIVE不跟随
        send_msg.aim_state = ProgramStatus::ALIVE;
        send_pack_pub_->publish(send_msg);
        sentry_lock_pub_->publish(sentry_lock_enemy_msg);
    }
}
//解算装甲板
bool RMAngleSolver::solve(const auto_aim_interfaces::msg::TrackerTarget& msg){
    enable_shoot_ = false;
    dt_ = (this->now() - msg.header.stamp).seconds();
    angle_solver_->img_to_send = dt_;
    // std::cout<<"dt:"<<dt_<<std::endl;
    if (angle_solver_->armors_num ==  OUTPOST_3 ) {  //前哨站
        angle_solver_->outpostModelSolver(msg);
    }
    else {
        std::cout<<"no_outpost,sorry,no solver here"<<std::endl;
    //     // EnemyModel/反陀螺模型分支
    //     if(enemy_msg.v_yaw > active_enemy_thres_){
    //         active_enemy_mode_ = true;
    //     }else if(enemy_msg.v_yaw < inactive_enemy_thres_){
    //         active_enemy_mode_ = false;
    //     }
    //         angle_solver_->enemyModelSolver(msg);
    }
    target_pose = Eigen::Vector3d(angle_solver_->hit_armor.x, angle_solver_->hit_armor.y, angle_solver_->hit_armor.z) ;
    Eigen::Vector3d enemy_center(msg.enemy.position.x, msg.enemy.position.y, msg.enemy.position.z);
    Eigen::Vector3d center_ypd;
    xyz_to_ypd(enemy_center, center_ypd);
    return true;
}


void RMAngleSolver::publishMarkers(const auto_aim_interfaces::msg::TrackerTarget & msg,
const Eigen::Vector3d target_pose,const auto_aim_interfaces::msg::SendData &send_msg){
    aimming_line_marker_.header = msg.header;
    aimming_line_marker_.header.frame_id = "odom_aim";
    if(msg.enemy.tracking){
        //可视化选择的装甲板
        aiming_point_.action = visualization_msgs::msg::Marker::ADD;
        aiming_point_.header.stamp = this->now();
        aiming_point_.pose.position.x = target_pose[0];
        aiming_point_.pose.position.y = target_pose[1];
        aiming_point_.pose.position.z = target_pose[2];	
        
        aimming_line_marker_.action = visualization_msgs::msg::Marker::ADD;
        aimming_line_marker_.points.clear();
        aimming_line_marker_.header.stamp = this->now();
        geometry_msgs::msg::Point aimming_line_start, aimming_line_end;
        aimming_line_marker_.points.emplace_back(aimming_line_start);
        double distance = target_pose.norm();
        aimming_line_end.y = distance * sin(D2R(send_msg.yaw ));
        aimming_line_end.x = distance * cos(D2R(send_msg.yaw ));
        aimming_line_end.z = distance * sin(D2R(send_msg.pitch));
        aimming_line_marker_.points.emplace_back(aimming_line_end);
        if (send_msg.enable_shoot) {
            aimming_line_marker_.color.r = 0;
            aimming_line_marker_.color.g = 1;
            aimming_line_marker_.color.b = 0;
        } else {
            aimming_line_marker_.color.r = 1;
            aimming_line_marker_.color.g = 1;
            aimming_line_marker_.color.b = 1;
        }

        trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
        trajectory_marker_.header.frame_id = "gimbal_link";
        trajectory_marker_.header.stamp = this->now();
        trajectory_marker_.points.clear();
        for (const auto &point :angle_solver_->trajectory_points) {
            geometry_msgs::msg::Point p;
            p.x = point.first;
            p.z = point.second;
            trajectory_marker_.points.emplace_back(p);
        }
        angle_solver_->trajectory_points.clear();
    }else{
        aiming_point_.action = visualization_msgs::msg::Marker::DELETE;
        trajectory_marker_.action = visualization_msgs::msg::Marker::DELETE;
        aimming_line_marker_.action = visualization_msgs::msg::Marker::DELETE;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    marker_array.markers.emplace_back(trajectory_marker_);
    marker_array.markers.emplace_back(aiming_point_);
    marker_array.markers.emplace_back(aimming_line_marker_);
    marker_pub_->publish(marker_array);
}

void RMAngleSolver::setparams(){
    program_mode_ = declare_parameter<int>("program_mode",1);
    debug_ = declare_parameter<bool>("debug",true);

    auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector");
    const std::string label_path = pkg_path + "/model/label.txt";
    std::ifstream label_file(label_path);
    std::string line;
    while (std::getline(label_file, line)) {
        class_names_.push_back(line);
    }
    for (size_t i = 0; i < class_names_.size(); ++i) 
    {
    label_to_id_[class_names_[i]] = i + 1; // 编号从 1 开始
    }

    default_small_shoot_speed_ = declare_parameter<double>("default_small_shoot_speed", 23.0);
    default_big_shoot_speed_ = declare_parameter<double>("default_big_shoot_speed", 10.0);

    
    // active_enemy_thres_ = declare_parameter<double>("active_enemy_thres", 1.5);
    // inactive_enemy_thres_ = declare_parameter<double>("inactive_enemy_thres", 0.3);


    angle_solver_->x_offset = declare_parameter<double>("x_offset", 0.);
    angle_solver_->y_offset = declare_parameter<double>("y_offset", 0.);
    angle_solver_->z_offset = declare_parameter<double>("z_offset", 0.);
    angle_solver_->yaw_offset = declare_parameter<double>("yaw_offset", 0.);
    angle_solver_->pitch_offset = declare_parameter<double>("pitch_offset", 0.);
    angle_solver_->max_iter = declare_parameter<int>("max_iter", 10.);
    angle_solver_->R_K_iter = declare_parameter<int>("R_K_iter", 60.);
    angle_solver_->send_to_fire = declare_parameter<double>("send_to_fire", 0.0);
    angle_solver_->track_center = declare_parameter<bool>("track_center", true);
    angle_solver_->switch_track_center_palstance_threshold = declare_parameter<double>("switch_track_center_palstance_threshold", 15.);
    angle_solver_->hero_switch_track_center_threshold = declare_parameter<double>("hero_switch_track_center_threshold", 5.);
    angle_solver_->switch_threshold = declare_parameter<double>("switch_threshold", 10.0);
    angle_solver_->force_aim_palstance_threshold = declare_parameter<double>("force_aim_palstance_threshold", 0.8);
    angle_solver_->max_tracking_error = declare_parameter<double>("max_tracking_error", 0.7);
    angle_solver_->lost_time_thres = declare_parameter<double>("lost_time_thres", 0.2);
    angle_solver_->aim_angle_tolerance = declare_parameter<double>("aim_angle_tolerance", 35.0);
    angle_solver_->outpost_aim_angle_tolerance = declare_parameter<double>("outpost_aim_angle_tolerance", 40.0);
    angle_solver_->aim_center_angle_tolerance = declare_parameter<double>("aim_center_angle_tolerance", 0.05);
    angle_solver_->shoot_locked_armor_threshold = declare_parameter<double>("shoot_locked_armor_threshold", 10.0);
    angle_solver_->shoot_locked_armor_distance_threshold = declare_parameter<double>("shoot_locked_armor_distance_threshold", 5.0);
    angle_solver_->A = declare_parameter<double>("A", 0.0);
    angle_solver_->B = declare_parameter<double>("B", 0.0);
    angle_solver_->shoot_frequency_thres = declare_parameter<double>("shoot_frequency_thres", 15.0);
    angle_solver_->big_bullet_type = declare_parameter<int>("big_bullet_type", 0);
    if (program_mode_ == MODE::HERO_MODE) {
        angle_solver_->bullet_type = angle_solver_->big_bullet_type ? "shine_big" : "big";
        angle_solver_->program_mode_ = MODE::HERO_MODE;
    } else {
        angle_solver_->bullet_type = "small";
    }
    //暂时不会使用lock
    angle_solver_->lock_id_ = -1;
    angle_solver_->lock_threshold = declare_parameter<double>("lock_threshold", 0.785);//pi/4
    angle_solver_->lock_vyaw_threshold = declare_parameter<double>("lock_vyaw_threshold", 1.0);
    angle_solver_->output_attack_only_ = declare_parameter<bool>("output_attack_only", true);

    angle_solver_->program_mode_ = program_mode_;


}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rps::angle_solver::RMAngleSolver)