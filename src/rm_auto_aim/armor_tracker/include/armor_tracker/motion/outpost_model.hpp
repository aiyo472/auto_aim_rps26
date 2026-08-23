#ifndef ARMOR_PROCESSOR__OUTPOST_MODEL_HPP_
#define ARMOR_PROCESSOR__OUTPOST_MODEL_HPP_


#include <ceres/ceres.h>
#include <cfloat>
//ROS
#include <rclcpp/rclcpp.hpp>
#include "rm_utils/common.hpp"
#include "rm_utils/math.hpp"
#include "rm_utils/filter/kalman_filter.hpp"
#include "rm_utils/filter/extended_kalman_filter.hpp"

namespace rps::auto_aim {
    
// [ x, vx, y, vy, z, vz, yaw, v_yaw， dz1, dz2]   
// [ 0, 1,  2,  3, 4,  5,  6,    7  ,   8,   9] 

// [ yaw, pitch, distance, orient_yaw ]
// [   0,     1,        2,         3  ]

// [   yaw, v_yaw ]   [ orient_yaw ]
// [   0  ,   1   ]   [      0     ]


constexpr double OUTPOST_V_YAW = 0.8 * M_PI;
constexpr double OUTPOST_R = 0.2765; // 前哨站半径
// X_N_OUTPOST: state dimension, Z_N_OUTPOST: measurement dimension
constexpr int X_N_OUTPOST = 10, Z_N_OUTPOST = 4;

struct OutpostPredict
{
public:
    explicit OutpostPredict(const double& dt_): dt(dt_){}
    template<class T>
    void operator()(const T& x_pre, T& x_cur) const{
        x_cur[0] = x_pre[0] + dt * x_pre[1]; // x
        x_cur[1] = x_pre[1];                 //vx
        x_cur[2] = x_pre[2] + dt * x_pre[3]; // y
        x_cur[3] = x_pre[3];                 //vy
        x_cur[4] = x_pre[4] + dt * x_pre[5]; // z
        x_cur[5] = x_pre[5];                 //vz  
        x_cur[6] = x_pre[6] + dt * x_pre[7]; //yaw
        x_cur[7] = x_pre[7];                 //v_yaw
        x_cur[8] = x_pre[8];                 //dz1
        x_cur[9] = x_pre[9];                 //dz2
    }

    const int size = X_N_OUTPOST;
private:
    double dt;
};

struct OutpostMeasure
{
public:
    explicit OutpostMeasure(const int &i): I(i){}
    template<typename T>
    void operator()(const T& x, T& z) {
        T xyz_armor;
        if(I % 3==0)
        {
            xyz_armor = {
                x[0] - ceres::cos(x[6]) * OUTPOST_R,
                x[2] - ceres::sin(x[6]) * OUTPOST_R,
                x[4] 
            };
            // First_Outpost_Z = x[4].a;
        }
        else if(I % 3==1)
        {
            xyz_armor = {
                x[0] - ceres::cos(x[6]+ 2 * M_PI / 3 * I) * OUTPOST_R,
                x[2] - ceres::sin(x[6]+ 2 * M_PI / 3 * I) * OUTPOST_R,
                x[4] + x[8]
            };
        }
        else
        {
            xyz_armor = {
                x[0] - ceres::cos(x[6] + 2 * M_PI / 3 * I) * OUTPOST_R,
                x[2] - ceres::sin(x[6] + 2 * M_PI / 3 * I) * OUTPOST_R,
                x[4] + x[9]
            };
        }

        ceres_xyz_to_ypd(xyz_armor, z);
        z[3] = x[6] + 2 * M_PI / 3 * I;// orientation_yaw
        // std::cout << "x[4] " << x[4] << std::endl;
    }

    int input_size = X_N_OUTPOST; // 状态向量大小
    int output_size = Z_N_OUTPOST; // 观测向量大小
    int I;
private:
};

struct Outpost_OmegaFuncA{
    explicit Outpost_OmegaFuncA(const double& dt_): dt(dt_){}
    template<class T>
    void operator()(T& A) {
        A = T::Identity();
        A(0, 1) = dt;
    }

    double dt;
};

struct Outpost_OmegaFuncH{
    template<class T>
    void operator()(T& H) {
        H = T::Zero();
        H(0, 0) = 1;
    }
};

using OutpostKF = KalmanFilter<2, 1>;

enum class Direction { 
    UNKNOWN,             // 旋转方向未知
    STABLE,              // 旋转方向稳定       
    ANTI_CLOCKWISE,      // 逆时针旋转       
    CLOCKWISE            // 顺时针旋转
};  // 旋转方向

constexpr int OUTPOST_DIRECTION_DATA_THRESH = 30;

class OutpostModel {
public:
    OutpostModel() = default;
    ~OutpostModel() {}

    void init(const std::vector<TrackedArmor>& tracked_armors);
    void update(const std::vector<TrackedArmor>& tracked_armors, const MatchState& match_state, const double& dt);

    Eigen::MatrixXd update_Q(const double& dt);
    Eigen::MatrixXd update_R(const Eigen::VectorXd &z, double angle);

    Eigen::MatrixXd update_OmegaQ();
    Eigen::MatrixXd update_OmegaR();

    void calDirection(double outpost_orient_angle);

    void getPreArmorPositionFromState(const Eigen::VectorXd & x,
                                   const int best_idx,
                                   Eigen::Vector3d & position,
                                   double & yaw);

    ExtendedKalmanFilter ekf;
    OutpostKF omega_kf; //用来判断前哨站旋转方向

    Direction outpost_direction_;
    std::vector<double> direction_data_; 

    TrackerState tracker_state;

    Eigen::VectorXd measurement;
    Eigen::VectorXd pri_estimation;
    Eigen::VectorXd post_estimation;

    bool is_fit_v_yaw;//是否拟合转速，否则使用先验值

    bool matched;
    int detect_count;
    double lost_count;
    int tracking_thres;
    double lost_thres;
    int mismatch_count;

    double min_dz_thres;
    double max_dz_thres;

    double yaw_diff_thres;
    double position_diff_thres;
    double max_match_distance;

    double q_theta, q_omega;
    double q_xy, q_z, q_radius, q_orient_yaw,q_dz;
    double r_yaw, r_picth, r_distance, r_orient_yaw; // 观测噪声方差
};











}// namespace rps::auto_aim

#endif // ARMOR_PROCESSOR__OUTPOST_MODEL_HPP_