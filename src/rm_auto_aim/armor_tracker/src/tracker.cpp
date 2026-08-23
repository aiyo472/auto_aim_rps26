#include "armor_tracker/tracker.hpp"

namespace rps::auto_aim {

Tracker::Tracker()
:match_state(MATCH_NONE),
changed_tracked_armor(false),
shoot_speed(23.0)
{
    // this->enemy_model = std::make_unique<EnemyModel>();
    this->outpost_model = std::make_unique<OutpostModel>();
    // this->accelerator_model = std::make_unique<AcceleratorModel>();
    this->small_pts_pnp_ = rps::auto_aim::Armor::buildObjectPoints<cv::Point3f>(SMALL_ARMOR_WIDTH, SMALL_ARMOR_HEIGHT);
    this->large_pts_pnp_ = rps::auto_aim::Armor::buildObjectPoints<cv::Point3f>(LARGE_ARMOR_WIDTH, LARGE_ARMOR_HEIGHT);
}

Tracker::~Tracker(){}

void Tracker::removeZeroPointArmors(auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg)
{
    auto it = armors_msg->armors.begin();
    while (it != armors_msg->armors.end())
    {
        auto & armor = *it;
        std::vector<cv::Point2f> image_points;
        for(size_t i = 0; i < armor.detected_points.size(); i++)
        {
            image_points.push_back(cv::Point2f(armor.detected_points[i].x, armor.detected_points[i].y));
        }
        
        bool all_points_zero = true;
        for (const auto& point : image_points) 
        {
            if (point.x != 0.0f || point.y != 0.0f) {
                all_points_zero = false;
                break;
            }
        }
        
        if (all_points_zero) 
        {
            RCLCPP_WARN(rclcpp::get_logger("Tracker"), "All points are zero, removing armor from list.");
            it = armors_msg->armors.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

// 查找优先级最高的敌人作为跟踪装甲板
bool Tracker::findTrackedArmor( const auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg,
                                const bool& tracked_state){
    
    // std::cout<<"start findTrackedArmor"<<std::endl;
    // std::cout<<"tracked_state:"<<tracked_state<<std::endl;
    if(armors_msg->armors.size() == 0){
        match_state = MATCH_NONE;
        // std::cout<<"no tracked_armor"<<std::endl;
        return false;
    }
    int priority = 0;
    double min_pose_diff = DBL_MAX;
    Armor tracked_armor = armors_msg->armors[0];
    // TODO：遍历所有装甲板，计算相应装甲板的击打位姿，按与当前位姿差距
    // 如果优先级为0,就按位姿从小到大进行排序；如果优先级不为零，就先按优先级排序
    // for (const auto &armor : armors_msg->armors) {
    //     Eigen::Vector3d xyz = { armor.pose.position.x, 
    //                             armor.pose.position.y, 
    //                             armor.pose.position.z};
    //     GimbalPose target_gimbal_pose = getAngle(xyz, shoot_speed);
    //     double pose_diff = (target_gimbal_pose - gimbal_pose).norm();

    //     if (armor.priority > priority || 
    //         (armor.priority == priority && pose_diff < min_pose_diff)) {
    //         priority = armor.priority;
    //         min_pose_diff = pose_diff;
    //         tracked_armor = armor;
    //     }
    // }
    for (const auto & armor : armors_msg->armors) {
        //计算装甲板对应云台的pitch和yaw
        Eigen::Vector3d xyz = {armor.pose.position.x, armor.pose.position.y, armor.pose.position.z};
        GimbalPose target_gimbal_pose = getAngle(xyz,shoot_speed);
        // double pose_diff = (target_gimbal_pose - gimbal_pose).norm();
        // std::cout<<"target_gimbal_pose.yaw:"<<target_gimbal_pose.yaw<<std::endl;
        // std::cout<<"gimbal_pose.yaw:"<<gimbal_pose.yaw<<std::endl;
        double pose_diff = (target_gimbal_pose - gimbal_pose).norm();
        if(armor.priority == 0 && pose_diff < min_pose_diff){
            min_pose_diff = pose_diff;
            tracked_armor = armor;
        }else if(armor.priority >=priority){

            // std::cout<<"id:"<<armor.number<<std::endl;
            // std::cout<<"pose_diff:"<<pose_diff<<std::endl;
            // std::cout<<"armor.priority"<<armor.priority<<std::endl;
            if(armor.priority == 0){
                if(pose_diff < min_pose_diff){
                    min_pose_diff = pose_diff;
                    tracked_armor = armor;
                    // std::cout<<"armor.id:"<<armor.number<<std::endl;
                    // std::cout<<"---------------------"<<std::endl;
                }

            }else if(armor.priority > priority){
                priority = armor.priority;
                tracked_armor = armor;
                // std::cout<<"dzhshizhutou"<<std::endl;
            }
        }
    }
    // std::cout<<"==================================="<<std::endl;
    //判断是否切换跟踪目标
    // std::cout<<"tracked_armor.number:"<<tracked_armor.number<<std::endl;
    if(tracked_armor.number != trackered_enemy_id){
        if(!tracked_state){//不在跟踪状态
            trackered_enemy_id = tracked_armor.number;
            trackered_armor_type = tracked_armor.type;
            // changed_tracked_armor = true;
        }else{//在跟踪状态
            lost_count += dt;
            if(lost_count > change_armor_thres){
                RCLCPP_INFO(rclcpp::get_logger("armor_tracker"),
                    "切换跟踪目标为%s! 丢失时间%.3fs超过阈值%.3fs",
                    tracked_armor.number.c_str(), lost_count, change_armor_thres);
                trackered_enemy_id = tracked_armor.number;
                trackered_armor_type = tracked_armor.type;
                changed_tracked_armor = true;
            }
        }
    }else{
        lost_count = 0;
        changed_tracked_armor = false;
    }

    enemy_armor_num = (trackered_enemy_id == "outpost") ? OUTPOST_3 : NORMAL_4;

    return true;
}

bool Tracker::updateTrackedArmor(const auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg){
    int count = 0;
    tracked_armors.clear();
    for(const auto & armor : armors_msg->armors){
        if(armor.number == trackered_enemy_id){
            count++;
            double orient_yaw = orientationToYaw(armor.pose.orientation); //TODO：处理yaw连续性
            // TODO：在更新跟踪装甲板的时候便算出装甲板的ypd
            Eigen::Vector3d xyz = {armor.pose.position.x, armor.pose.position.y, armor.pose.position.z};
            Eigen::Vector3d pyd;
            xyz_to_ypd(xyz,pyd);
            TrackedArmor a;
            a.meas = {xyz[0], xyz[1], xyz[2], orient_yaw, pyd[0], pyd[1], pyd[2]};
            a.area = armor.area;
            tracked_armors.push_back(a); // 根据跟踪装甲板的id，将装甲板加入跟踪列表
        }
    }
        // if(tracked_armors.size() > 1)
    // std::cout<<"updateTrackedArmor-------tracked_armors size:"<<tracked_armors.size()<<std::endl;
    // std::cout << "tracked_armors.size():" << tracked_armors.size() << std::endl;
    if(count == 0){
        match_state = MATCH_NONE;
    }else if(count == 1){
        match_state = MATCH_SINGLE;
    }else if(count == 2){
        match_state = MATCH_DOUBLE;
    }else{// 推进跟踪器，找到最匹配的两个装甲板 or 不跟踪，清空装甲板（选择后者，保证传入的装甲板最大值为2）
        match_state = MATCH_NONE;
        tracked_armors.clear();
        RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "同时识别到相同兵种的三个装甲板，请检查识别算法！");
        // 如果采用前者，tracked_armors中可能存在3个及以上装甲板，使用定长数组时要避免越界访问
    }
    return true;
}


/**
 * @details 先把装甲板丢进在整车跟踪器进行匹配，根据整车跟踪器匹配到的结果是奇是偶，
 *          选择更新单装甲板模型的奇偶跟踪器
 */
void Tracker::pushTrakcer(const bool& success){
    // std::cout<<"changed_tracked_armor: "<<changed_tracked_armor<<std::endl;
    if(changed_tracked_armor&&success){
        std::cout<<"changed_tracked_armor"<<std::endl;
        if(trackered_enemy_id == "outpost"){
            std::cout<<"outpost_model->init"<<std::endl;
            outpost_model->init(tracked_armors);
        }
        // else{
        //     enemy_model->init(tracked_armors, match_state);
        //     accelerator_model->reset();
        // }
    }else{
        if(trackered_enemy_id == "outpost"){
            if(outpost_model->tracker_state == LOST){
                if(success){
                    // std::cout<<"tracking lost"<<std::endl;
                    outpost_model->init(tracked_armors);
                }
            }else{
                outpost_model->update(tracked_armors, match_state, dt);
                updateTrackerState(outpost_model, outpost_model->matched);
            }
        }
        // else{
        //     if(enemy_model->tracker_state == LOST){
        //         if(success){
        //             enemy_model->init(tracked_armors, match_state);
        //             accelerator_model->reset();
        //         }
        //     }else{
        //         // std::cout<<"pushTrakcer----------tracked_armors size:"<<tracked_armors.size()<<std::endl;
        //         // std::cout<<"update enemy_model"<<std::endl;
        //         enemy_model->update(tracked_armors, match_state, dt);
        //         // std::cout<<"update enemy_model state"<<std::endl;
        //         updateTrackerState(enemy_model, enemy_model->matched);
        // 
        // 
        //         Eigen::VectorXd velocity_c(Z_N_ACCELERATOR);
        //         velocity_c << enemy_model->post_estimation(1), enemy_model->post_estimation(3);
        // 
        //         if(!isZeroVector(accelerator_model->kf.getState()))
        //         {
        //             accelerator_model->update(velocity_c, dt);
        //         }
        //         else
        //         {
        //             accelerator_model->init(velocity_c);
        //             std::cout << "init accelerator model with velocity_c" << std::endl;
        //         }
        //     }
        // }
    }
}

bool Tracker::isZeroVector(const Eigen::VectorXd& vector, double epsilon) {
    return vector.cwiseAbs().maxCoeff() <= epsilon;
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion & q){
    // Get armor yaw
    tf2::Quaternion tf_q;
    tf2::fromMsg(q, tf_q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
    // Make yaw change continuous (-pi~pi to -inf~inf)
    // yaw = last_yaw + angles::shortest_angular_distance(last_yaw, yaw);
    return yaw;
}


template <typename T>
void Tracker::updateTrackerState(T& model,bool matched){
    if(model->tracker_state == DETECTING){
        if(matched){
            model->detect_count++;
            if(model->detect_count > model->tracking_thres){
                model->tracker_state = TRACKING;
                model->detect_count = 0;
            }
        }else{
            model->detect_count = 0;
            model->tracker_state = LOST;
            // RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "识别失败，装甲板丢失！");
        }
    }else if(model->tracker_state == TRACKING){
        if(!matched){
            model->lost_count += dt;
            model->tracker_state = TEMP_LOST;
        }
    }else if(model->tracker_state == TEMP_LOST){
        if(!matched){
            model->lost_count += dt;
            if(model->lost_count > model->lost_thres){
                model->tracker_state = LOST;
                RCLCPP_INFO(rclcpp::get_logger("armor_tracker"),
                    "状态 TEMP_LOST -> LOST, 丢失时间%.3fs超过阈值%.3fs",
                    model->lost_count, model->lost_thres);
                model->lost_count = 0;
            }
        }else{
            model->tracker_state = TRACKING;
            model->lost_count = 0;
        }
    }else if(model->tracker_state == LOST && matched){
        model->tracker_state = DETECTING;
         RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "状态从 LOST 变更为 DETECTING");
    }
}


} // namespace rps::auto_aim