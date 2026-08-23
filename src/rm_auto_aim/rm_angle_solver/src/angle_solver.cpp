#include "rm_angle_solver/angle_solver.hpp"
namespace rps::angle_solver
{ 

void AngleSolver::outpostModelSolver(const auto_aim_interfaces::msg::TrackerTarget &msg){
    const auto_aim_interfaces::msg::EnemyInfo enemy_msg = msg.enemy;
    // TargetArmor chosen_armor;
    this->calculateHitTime(enemy_msg, 2);
    this->hit_armor = this->getClosestArmor(enemy_msg, this->hit_time, this->switch_threshold);
    int aim_armor_index = this->hit_armor.index;
    if(this->program_mode_ != MODE::HERO_MODE){
        target_armor_index = this->hit_armor.index;
        this->target_gimbal_pose = 
            solve_angles_by_correct(Eigen::Vector3d{this->hit_armor.x, 
                                                    this->hit_armor.y, 
                                                    this->hit_armor.z},
                                    this->shoot_speed,
                                    this->bullet_type,
                                    this->yaw_offset,
                                    this->pitch_offset);

    }else{
        this->target_armor_index = this->hit_armor.index;
        double aim_z = this->hit_armor.z;
        if(abs(enemy_msg.v_yaw) > 2  && 
            program_mode_ == MODE::HERO_MODE &&
            this->output_attack_only_){
            double z_offsets[3] = {0, enemy_msg.dz, enemy_msg.dz2};
            int lowest_idx = 0;
            for (int i = 1; i < 3; i++) {
                if (z_offsets[i] < z_offsets[lowest_idx]) {
                    lowest_idx = i;
                }
            }
            aim_z = this->hit_armor.z + z_offsets[lowest_idx] - z_offsets[this->target_armor_index % 3];
            aim_armor_index = lowest_idx;
        }
        this->target_gimbal_pose = 
            solve_angles_by_correct(Eigen::Vector3d{this->hit_armor.x, 
                                                    this->hit_armor.y, 
                                                    aim_z},
                                    this->shoot_speed,
                                    this->bullet_type,
                                    this->yaw_offset,
                                    this->pitch_offset);
    }
    Eigen::Vector2d predict_center = this->predictCenter(enemy_msg,this->hit_time);
    Eigen::Vector2d vector_c = predict_center;
    Eigen::Vector2d vector_a(vector_c[0] - this->hit_armor.x, vector_c[1] - this->hit_armor.y);
    this->abs_angle = (acos((vector_c[0] * vector_a[0] + vector_c[1] * vector_a[1]) / 
                        (this->getHoriDistance(vector_c) * this->getHoriDistance(vector_a)))
                        )/M_PI*180;
    bool armor_angle_ok = this->abs_angle < this->outpost_aim_angle_tolerance ? true : false;
    bool robot_angle_ok = this->isGimbalAngleOk
            (this->hit_armor,this->target_gimbal_pose,this->cur_gimbal_pose,this->max_tracking_error);
    // std::cout<<"robot_angle_ok:"<<robot_angle_ok<<std::endl;
    this->is_gimbal_rotate = false;
    // std::cout<<"is_gimbal_rotate: "<<is_gimbal_rotate<<std::endl;
    // std::cout<<"-----------------------------------"<<std::endl;
    bool attack_lower_ok = ((this->target_armor_index ) % 3   == aim_armor_index);
    if(armor_angle_ok && 
        robot_angle_ok && 
        !this->is_gimbal_rotate && 
        (program_mode_ == MODE::HERO_MODE ? attack_lower_ok : true)){
        this->enable_shoot = true;
    }else{
        this->enable_shoot = false;
    }
}

void AngleSolver::calculateHitTime(const auto_aim_interfaces::msg::EnemyInfo &enemy_msg,const int &max_iter){
    auto_aim_interfaces::msg::EnemyInfo enemy_msg_pre = enemy_msg;
    for (int i = 0; i < max_iter; ++i){
        TargetArmor closest_armor = this->getClosestArmor(enemy_msg_pre, 0, 0);
        this->fire_to_hit = this->getDistance(Eigen::Vector3d(closest_armor.x, closest_armor.y, closest_armor.z)) / this->shoot_speed;
        this->hit_time = this->get_img_to_hit_latency(false);
        enemy_msg_pre.position.x = enemy_msg.position.x + enemy_msg_pre.velocity.x * this->hit_time;
        enemy_msg_pre.position.y = enemy_msg.position.y + enemy_msg_pre.velocity.y * this->hit_time;
        enemy_msg_pre.orient_yaw = enemy_msg.orient_yaw + enemy_msg_pre.v_yaw * this->hit_time;
    }
}

double AngleSolver::get_img_to_hit_latency(bool hit_center){
    return hit_center ? 
            img_to_send + send_to_fire + fire_to_center_hit :
            img_to_send + send_to_fire + fire_to_hit;
}

TargetArmors AngleSolver::predictArmors(const auto_aim_interfaces::msg::EnemyInfo &msg,
                                        const double& predict_time) const {
    TargetArmors target_armors(this->armors_num);
    Eigen::Vector2d predict_center = predictCenter(msg,predict_time);
    bool is_current_pair = true;
    double r = 0;
    for (size_t i = 0; i < static_cast<size_t>(this->armors_num); i++) {
      double tmp_yaw = msg.orient_yaw + msg.v_yaw * predict_time + i * (2 * M_PI / this->armors_num);
      // Only 4 armors has 2 radius and height
        if (this->armors_num == 4) {
            r = is_current_pair ? msg.radius_1 : msg.radius_2;
            target_armors[i].z = msg.position.z + (is_current_pair ? 0 : msg.dz);
            is_current_pair = !is_current_pair;
        }else{
            r = msg.radius_1;
            target_armors[i].z = msg.position.z;
            if (i == 1) 
            {
                target_armors[i].z += msg.dz;
            }
            else if (i == 2) 
            {
                target_armors[i].z += msg.dz2;
            }
        }
        target_armors[i].index = i;
        target_armors[i].x = predict_center[0] - r * cos(tmp_yaw);
        target_armors[i].y = predict_center[1] - r * sin(tmp_yaw);
        target_armors[i].yaw = tmp_yaw;
        target_armors[i].orientation_yaw =normalize_angle(tmp_yaw);
        target_armors[i].abs_yaw_on_shoot_coord = abs(normalize_angle( target_armors[i].orientation_yaw - atan2(predict_center[1], predict_center[0])));
    }

    return target_armors;
}


// 小陀螺跟随击打
TargetArmor AngleSolver::getClosestArmor(const auto_aim_interfaces::msg::EnemyInfo &msg, 
                                        const double& predict_time, 
                                        const double& switch_threshold) const {
    float palstance = msg.v_yaw;
    double switch_advanced_time = std::min(0.2, D2R(switch_threshold) / abs(palstance));
    Eigen::Vector2d predict_center = predictCenter(msg, predict_time + switch_advanced_time);
    // double switch_advanced_time = std::min(0.15, D2R(switch_threshold) / abs(palstance));
    // std::cout << "switch_advanced_time: " << switch_advanced_time << std::endl;

    TargetArmors target_armors = predictArmors(msg, predict_time + switch_advanced_time);
    int index = 0;
    for (int i = 0; i < this->armors_num; i++)
    {
        if (abs(normalize_angle( target_armors[i].orientation_yaw - atan2(predict_center.y(), predict_center.x()))) + D2R(switch_threshold) <
            abs(normalize_angle( target_armors[index].orientation_yaw - atan2(predict_center.y(), predict_center.x()))))
        {
            index = i;
        }
    }
    return predictArmors(msg, predict_time)[index];
}   

Eigen::Vector2d AngleSolver::predictCenter(const auto_aim_interfaces::msg::EnemyInfo &msg,const double& predict_time) const {
    Eigen::Vector2d predict_center;
    predict_center[0] = msg.position.x + msg.velocity.x * predict_time;
    predict_center[1] = msg.position.y + msg.velocity.y * predict_time;
    return predict_center;
}

double AngleSolver::getDistance(const Eigen::Vector3d& pose) const {
    return sqrt(pow(pose.x(), 2) + pow(pose.y(), 2) + pow(pose.z(), 2));
}
double AngleSolver::getHoriDistance(const Eigen::Vector2d& pose) const {
    return sqrt(pow(pose.x(), 2) + pow(pose.y(), 2));
}


bool AngleSolver::isGimbalAngleOk(const TargetArmor& pose_data, 
                                    GimbalPose &first_gimbal_pose, 
                                    GimbalPose &second_gimbal_pose,
                                    const double &error_rate) const {
    // std::cout<<"-------------------------------------------"<<std::endl;
    //求解目标装甲板的ypd
    Eigen::Vector3d xyz = {pose_data.x, pose_data.y, pose_data.z};
    Eigen::Vector3d ypd;
    xyz_to_ypd(xyz, ypd);
    const double abs_orientation_yaw = pose_data.abs_yaw_on_shoot_coord;
    auto aim_to_horiz_diff = [&](const Eigen::Vector3d& ypd){
        double yaw_diff = std::fabs(first_gimbal_pose.yaw - second_gimbal_pose.yaw);
        // std::cout<<"yaw_diff: "<<yaw_diff<<std::endl;
        double horiz_diff = std::fabs(ypd[2] * tan(D2R(yaw_diff)));
        // std::cout<<"horiz_diff: "<<horiz_diff<<std::endl;
        return horiz_diff;
    };

    auto aim_to_vert_diff = [&](const Eigen::Vector3d& ypd){
        double pitch_diff = std::fabs(first_gimbal_pose.pitch - second_gimbal_pose.pitch);
        // std::cout<<"pitch_diff: "<<pitch_diff<<std::endl;
        double vert_diff = std::fabs(ypd[2] * tan(D2R(pitch_diff)));
        // std::cout<<"vert_diff: "<<vert_diff<<std::endl;
        return vert_diff;
    };

    Eigen::Vector2d armor_size = this->armor_type == "LARGE" ? 
                                Eigen::Vector2d(LARGE_ENTIRE_ARMOR_WIDTH, LARGE_ENTIRE_ARMOR_HEIGHT) :
                                Eigen::Vector2d(SMALL_ENTIRE_ARMOR_WIDTH, SMALL_ENTIRE_ARMOR_HEIGHT);
    
    if(aim_to_horiz_diff(ypd) > armor_size[0] / 2. * cos(abs_orientation_yaw) * error_rate){
        // std::cout<<"aim_to_horiz_diff(ypd): "<<aim_to_horiz_diff(ypd) <<std::endl;
        // std::cout<<"armor_size[0] / 2. * cos(abs_orientation_yaw) * error_rate:"<<armor_size[0] / 2. * cos(abs_orientation_yaw) * error_rate<<std::endl;
        // RCLCPP_INFO(rclcpp::get_logger("rm_angle_solver"), "水平误差过大，击打失败！");
        return false;
    }

    if(aim_to_vert_diff(ypd) > armor_size[1] / 2. * sin(D2R(75.0 - this->cur_gimbal_pose.pitch)) * error_rate){
        // std::cout<<"aim_to_vert_diff(ypd) : "<<aim_to_vert_diff(ypd) <<std::endl;
        // std::cout<<"armor_size[1] / 2. * sin(D2R(75.0 - this->cur_gimbal_pose.pitch)) * error_rate: "<<armor_size[1] / 2. * sin(D2R(75.0 - this->cur_gimbal_pose.pitch)) * error_rate<<std::endl;
        // RCLCPP_INFO(rclcpp::get_logger("rm_angle_solver"), "竖直误差过大，击打失败！");
        return false;
    }

    return true;    
}





















}