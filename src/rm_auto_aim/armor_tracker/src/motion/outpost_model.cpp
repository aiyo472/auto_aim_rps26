#include "armor_tracker/motion/outpost_model.hpp"

namespace rps::auto_aim {

void OutpostModel::init(const std::vector<TrackedArmor>& tracked_armors){
    if(tracked_armors.empty()) return;
    // 找正对的装甲板进行初始化
    int index = 0;
    double min_orient_yaw = DBL_MAX;
    for(size_t i = 0; i < tracked_armors.size(); i++){
        if(tracked_armors[i].meas.orient_yaw < min_orient_yaw){
            min_orient_yaw = tracked_armors[i].meas.orient_yaw;
            index = i;
        }
    }
    Eigen::VectorXd x(X_N_OUTPOST);
    // Eigen::VectorXd u(2);
    x <<    tracked_armors[index].meas.x 
                    + OUTPOST_R * cos(tracked_armors[index].meas.orient_yaw) , 
            0,
            tracked_armors[index].meas.y 
                    + OUTPOST_R * sin(tracked_armors[index].meas.orient_yaw) , 
            0,
            tracked_armors[index].meas.z, 
            0,
            tracked_armors[index].meas.orient_yaw, 
            0,          //初始角速度只对第一帧有影响，后面会被更新
            0,          //dz
            0;          //dz2

    // u <<    tracked_armors[index].meas.orient_yaw,
    //         0;//初始角速度为0,对两个方向的角速度收敛都比较快
    // this->omega_kf.init(u);
    Eigen::MatrixXd P0 = Eigen::MatrixXd::Zero(X_N_OUTPOST, X_N_OUTPOST);
        // state:[ xc,    v_xc, yc,   v_yc,  za,   v_za, yaw,   v_yaw, dz1, dz2]   
        // index:[  0,    1,    2,    3,     4,    5,    6,     7,     8,    9]
    P0.diagonal()<< 0.04, 0.01, 0.04, 0.01,  0.04, 0.01,  0.25,   6.25,   0.1,  0.1;

    this->ekf.init(x, P0);
    this->tracker_state = DETECTING;
    outpost_direction_ = Direction::UNKNOWN;
    RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "初始化前哨站跟踪器！");
}


void OutpostModel::update(  const std::vector<TrackedArmor>& tracked_armors, 
                            const MatchState& match_state, 
                            const double& dt){
    // if(tracked_armors.size() >1 ) 
    // std::cout<<"update tracked_armors size:"<<tracked_armors.size()<<std::endl;
    auto calculate_abs_yaw_on_shoot_coord_by_orient_yaw = 
        [&](ArmorPose meas, const Eigen::VectorXd &outpost_state)
            {
            return abs(R2D(normalize_angle
                    ( meas.orient_yaw - 
                      atan2(outpost_state[2], outpost_state[0]))));// y x
            };

    
    // 获取先验估计
    // Eigen::Vector2d x;
    // x = this->omega_kf.predict( Outpost_OmegaFuncA(dt),
    //                             this->update_OmegaQ());
    this->ekf.predict_forward(  OutpostPredict(dt),
                                this->update_Q(dt));
    Eigen::VectorXd outpost_state = this->ekf.getState();
    this->pri_estimation = outpost_state;
    this->matched = false;//重置状态为未匹配
    double angle = DBL_MAX;

    for(size_t i = 0; i < tracked_armors.size(); i++){
        angle = calculate_abs_yaw_on_shoot_coord_by_orient_yaw
                        (tracked_armors[i].meas, outpost_state);
        // std::cout<<"angle: "<<angle<<std::endl;
        if(angle < abs(35.0)){
            this->matched = true;
            break;
        }
        // else{
        //     this->matched = false;
        // }
    }

    if(this->matched){
        auto calculate_yaw_diff = [&](int idx, double observed_yaw) {
            const double predicted_yaw = outpost_state[6] + idx * 2 * M_PI / 3;
            return std::abs(normalize_angle(observed_yaw - predicted_yaw));
        };

        //用orientation_yaw计算相对于被初始化的跟踪装甲板(第一眼看到的那块），你是几号装甲板
        const double tracked_orient_yaw = tracked_armors[0].meas.orient_yaw;
        int best_idx = 0;
        double min_diff = DBL_MAX;
        for (int i = 0; i < 3; ++i) {
            // TODO：优化匹配方式
            double diff = calculate_yaw_diff(i, tracked_orient_yaw);
            if (diff < min_diff) {
                min_diff = diff;
                best_idx = i;
            }
        }
        // std::cout << "best_idx: " << best_idx << std::endl;
        //计算position_diff
        Eigen::Vector3d obs_position(   tracked_armors[0].meas.x, 
                                        tracked_armors[0].meas.y, 
                                        tracked_armors[0].meas.z);
        Eigen::Vector3d pri_position;
        double armor_yaw = 0.0;
        getPreArmorPositionFromState(   outpost_state,
                                        best_idx,
                                        pri_position,
                                        armor_yaw     );
        double position_diff = (obs_position - pri_position).norm();

        this->measurement.resize(7);
        this->measurement << tracked_armors[0].meas.x, 
                            tracked_armors[0].meas.y, 
                            tracked_armors[0].meas.z, 
                            tracked_armors[0].meas.orient_yaw, 
                            tracked_armors[0].meas.yaw, 
                            tracked_armors[0].meas.pitch, 
                            tracked_armors[0].meas.distance;

        Eigen::VectorXd obs_yaw(1);
        obs_yaw << tracked_armors[0].meas.orient_yaw;
        if( position_diff < position_diff_thres && 
            min_diff < yaw_diff_thres 
            // && 
            // dz1_ok && 
            // dz2_ok
            ){
            // 先更新omega_kf模型
            // Eigen::VectorXd omega_state = 
            //     this->omega_kf.update(  Outpost_OmegaFuncH(), 
            //                             obs_yaw, 
            //                             this->update_OmegaR());
            // 根据omega_kf模型的v_yaw判断旋转方向
            //omega_kf会导致角速度跳变弃用，现修改为根据orient_yaw判断旋转方向
            if(!this->is_fit_v_yaw){
                calDirection(tracked_armors[0].meas.orient_yaw);        
                // outpost_state[7] = omega_state(1) > 0 ? 
                //                             OUTPOST_V_YAW : -OUTPOST_V_YAW;
                if(outpost_direction_ == Direction::ANTI_CLOCKWISE)
                {
                    outpost_state[7] = OUTPOST_V_YAW;
                    this->ekf.setState(outpost_state);
                }
                else if(outpost_direction_ == Direction::CLOCKWISE)
                {
                    outpost_state[7] = -OUTPOST_V_YAW;
                    this->ekf.setState(outpost_state);
                }
                // std::cout<<"outpost_state[7]: "<<outpost_state[7]<<std::endl;
            }
            // Eigen::Vector3d xyz_p(  outpost_state[0], 
            //                         outpost_state[2], 
            //                         outpost_state[4]);
            // Eigen::Vector3d ypd_p;
            // xyz_to_ypd(xyz_p,ypd_p);//通过预测获得这一帧装甲板的yaw,pitch,distance
            Eigen::VectorXd z_ypd(Z_N_OUTPOST);//观测值（不是纯计算值，此处需经过处理）
            z_ypd << get_closest_angle(tracked_armors[0].meas.yaw, this->ekf.measure(OutpostMeasure(best_idx)).z_pri[0]),
                    get_closest_angle(tracked_armors[0].meas.pitch, this->ekf.measure(OutpostMeasure(best_idx)).z_pri[1]),
                    tracked_armors[0].meas.distance, 
                    get_closest_angle(tracked_armors[0].meas.orient_yaw, this->ekf.measure(OutpostMeasure(best_idx)).z_pri[3]);
            this->ekf.update_forward(   OutpostMeasure(best_idx), 
                                        z_ypd, 
                                        this->update_R(z_ypd, angle) );
            mismatch_count = 0;                            
        // }else if (min_diff > yaw_diff_thres ){
        }else{
            mismatch_count++;
            if(mismatch_count > 5){
            this->matched = false;
            // if(position_diff < max_match_distance){
                // Eigen::Matrix<double,2,1> u;
                // u << obs_yaw, x[1];
                // this->omega_kf.setState(u);
                // outpost_state[6] = tracked_armors[0].meas.orient_yaw;//orient_yaw
                // this->ekf.setState(outpost_state);
                // RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "切换装甲板！");
            // }else{//重置模型状态
                // std::cout<<"position_diff: "<<position_diff<<std::endl;
                Eigen::VectorXd x(X_N_OUTPOST);
                x = this->ekf.getState();
                x[7] = 0.0;
                this->ekf.setState(x);
                // this->tracker_state = DETECTING;
                direction_data_.clear();
                outpost_direction_ = Direction::UNKNOWN;
                
                RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "前哨站模型重置！");
            } else {
                this->matched = false;
                // RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "前哨站超出阈值，只预测不更新！");
            }
            // }
        }
    }
    // else{
    //     std::cout<<"outpost_state: "<<outpost_state<<std::endl;
    // }
    auto state=this->ekf.getState();
    state[8]=std::clamp(state[8],-0.25,0.25);
    state[9]=std::clamp(state[9],-0.25,0.25);
    this->ekf.setState(state);
    // 获取后验估计
    Eigen::VectorXd post_e(X_N_OUTPOST + 1);
    post_e << this->ekf.getState(), OUTPOST_R;
    // std::cout<<"post_e"<<post_e<<std::endl;
    this->post_estimation = post_e;
}

void OutpostModel::getPreArmorPositionFromState(const Eigen::VectorXd & x,
                                                const int best_idx,
                                                Eigen::Vector3d & position,
                                                double & armor_yaw)
{
    // Calculate predicted position of the current armor
    double xc = x(0), yc = x(2);
    double za = x(4);
    if(best_idx == 1)  za += x(8);
    if(best_idx == 2)  za += x(9);
    armor_yaw = normalize_angle(x(6) + best_idx * 2 * M_PI / 3);
    double xa = xc - OUTPOST_R * cos(armor_yaw);
    double ya = yc - OUTPOST_R * sin(armor_yaw);
    //give value to output
    position = {xa, ya, za};
}

Eigen::MatrixXd OutpostModel::update_Q(const double& dt){
    Eigen::Matrix<double,X_N_OUTPOST,X_N_OUTPOST> q;
    double t = dt;
    double q_x_x = pow(t, 4) / 4 * q_xy, q_x_vx = pow(t, 3) / 2 * q_xy, q_vx_vx = pow(t, 2) * q_xy;
    double q_y_y = pow(t, 4) / 4 * q_orient_yaw, q_y_vy = pow(t, 3) / 2 * q_orient_yaw, q_vy_vy = pow(t, 2) * q_orient_yaw;
    double q_z_z = pow(t, 4) / 4 * q_z, q_z_vz = pow(t, 3) / 2 * q_z, q_vz_vz = pow(t, 2) * q_z;
    double q_dz_dz = pow(t, 4) / 4 * q_dz;
    //TODO:测试za的噪声要不要单独分出来
    //      xc      v_xc    yc      v_yc    za     v_za     yaw     v_yaw   dz1     dz2
    q  <<   q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,      0,      0,
            q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,      0,      0,
            0,      0,      q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,
            0,      0,      q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,
            0,      0,      0,      0,      q_z_z,  q_z_vz, 0,      0,      0,      0,
            0,      0,      0,      0,      q_z_vz, q_vz_vz,0,      0,      0,      0,
            0,      0,      0,      0,      0,      0,      q_y_y,  q_y_vy, 0,      0,
            0,      0,      0,      0,      0,      0,      q_y_vy, q_vy_vy,0,      0,
            0,      0,      0,      0,      0,      0,      0,      0,      q_dz_dz,0,
            0,      0,      0,      0,      0,      0,      0,      0,      0,      q_dz_dz;
            
    // clang-format on
    return q;

}
Eigen::MatrixXd OutpostModel::update_R(const Eigen::VectorXd &z, double angle){
    Eigen::VectorXd r(Z_N_OUTPOST);
    // std::cout<<"r_distance * (pow(abs(D2R(angle)),2) + 1): "<<r_distance * (pow(abs(D2R(angle)),2) + 1)<<std::endl;
    r << r_yaw, 
        r_picth, 
        r_distance * pow(z[2],2) * (pow(abs(D2R(angle)),2) + 1),
        r_orient_yaw;
    return r.asDiagonal();
}

//俯视前哨站角度下的旋转方向，和符的旋转方向不一样
void OutpostModel::calDirection(double outpost_orient_angle) {
    // 只有方向未知或稳定时才继续判断
    if (outpost_direction_ != Direction::UNKNOWN &&
        outpost_direction_ != Direction::STABLE) {
        return;
    }
    // 保存当前帧的前哨站朝向角
    direction_data_.push_back(outpost_orient_angle);
    // 数据量未达到阈值，不进行方向判断
    if (static_cast<int>(direction_data_.size()) <
        OUTPOST_DIRECTION_DATA_THRESH) {
        return;
    }

    // 间隔n个数据进行比较
    constexpr std::size_t ANGLE_COMPARE_INTERVAL = 3;
    // 跨帧后，稳定阈值相应扩大
    constexpr double STABLE_ANGLE_THRESH = 5e-3;
    // 跨帧后，正常变化量也会增大，因此跳变阈值扩大
    constexpr double ANGLE_JUMP_THRESH = 4.0e-1;
    int stable = 0;
    int anti = 0;
    int clockwise = 0;
    int jump = 0;
    // 从第n个数据开始，比较当前角度与间隔一个数据之前的角度
    for (std::size_t i = ANGLE_COMPARE_INTERVAL;
         i < direction_data_.size();
         ++i) {
        double angle_diff =
            direction_data_[i] -
            direction_data_[i - ANGLE_COMPARE_INTERVAL];

        // 将角度差归一化到 [-π, π]
        if (angle_diff > M_PI) {
            angle_diff -= 2.0 * M_PI;
        } else if (angle_diff < -M_PI) {
            angle_diff += 2.0 * M_PI;
        }

        std::cout << "angle_diff: " << angle_diff;

        // 过滤角度锯齿回跳
        if (std::abs(angle_diff) > ANGLE_JUMP_THRESH) {
            ++jump;
            continue;
        }

        if (angle_diff > STABLE_ANGLE_THRESH) {
            // 俯视前哨站时，角度增加认为是逆时针
            ++anti;
        } else if (angle_diff < -STABLE_ANGLE_THRESH) {
            // 俯视前哨站时，角度减小认为是顺时针
            ++clockwise;
        } else {
            // 跨n帧后的角度变化仍然较小，认为是稳定状态
            ++stable;
        }
    }

    // 根据票数最多的状态确定旋转方向
    if (anti > clockwise && anti > stable) {
        outpost_direction_ = Direction::ANTI_CLOCKWISE;
    } else if (clockwise > anti && clockwise > stable) {
        outpost_direction_ = Direction::CLOCKWISE;
    } else  if( clockwise == anti){
        //几乎不会出现，说明观测误差极大或阈值设置错误
        direction_data_.clear();
        outpost_direction_ = Direction::UNKNOWN;
        std::cout<<"[WRONG]:wrong outpost rotate direction!!"<<std::endl;
        return;
    }else{
        outpost_direction_ = Direction::STABLE;
    }

    std::cout << "votes: anti=" << anti
              << ", clockwise=" << clockwise
              << ", stable=" << stable
              << ", jump=" << jump
              << std::endl;

    std::cout
        << "Outpost rotate direction: "
        << (outpost_direction_ == Direction::CLOCKWISE
                ? "CLOCKWISE"
                : outpost_direction_ == Direction::ANTI_CLOCKWISE
                      ? "ANTI_CLOCKWISE"
                      : "STABLE")
        << std::endl;

    // 完成本轮判断后清空历史数据
    direction_data_.clear();
}

Eigen::MatrixXd OutpostModel::update_OmegaQ(){
    Eigen::Matrix<double,2,2> q;
    q <<    q_theta, 0,
            0, q_omega;
    return q;
}
Eigen::MatrixXd OutpostModel::update_OmegaR(){
    Eigen::MatrixXd r(1, 1);
    r(0, 0) = r_orient_yaw;
    return r;
}


} // namespace rps::auto_aim