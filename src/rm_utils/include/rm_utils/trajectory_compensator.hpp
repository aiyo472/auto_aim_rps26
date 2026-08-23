#ifndef RM_UTILS_TRAJECTORY_COMPENSATOR_HPP_
#define RM_UTILS_TRAJECTORY_COMPENSATOR_HPP_

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <tuple>
#include <vector>
//project
#include "rm_utils/common.hpp"

namespace rps {

constexpr int max_iter = 10;
constexpr int R_K_iter = 60;
constexpr double k_small = 0.01903;
constexpr double k_big = 0.00556;
constexpr double k_shine_big = 0.00530;
constexpr double stop_error = 0.001;
constexpr double g = 9.781;
//大弹丸k = 0.00556，发光大弹丸k = 0.00530，小弹丸k = 0.01903

struct Trajectory {
    double pitch_angle;
    std::vector<std::pair<double, double>> points;
};
/**
 * @brief 计算弹道补偿角度和弹道轨迹
 * @param[in] pose 目标位置
 * @param[in] shoot_speed 弹丸初速度
 * @param[in] type 弹丸类型
 * @param[in] offsets 偏移量
 * @return Trajectory
 */
inline auto calculateTrajectory(const Eigen::Vector3d& pose, 
                        double shoot_speed, const std::string& type,
                        const Eigen::Vector3d& offsets = Eigen::Vector3d::Zero()) {
    //TODO:根据陀螺仪安装位置调整距离求解方式
    //使用最新的弹速而不是时间戳对其的弹速
    double k = [&]() -> double {
        if (type == "small") return k_small;
        if (type == "big") return k_big;
        if (type == "shine_big") return k_shine_big;
        throw std::runtime_error("Invalid type of ball: " + type);
    }();
    std::vector<std::pair<double, double>> trajectory_points;
    trajectory_points.reserve(static_cast<size_t>(R_K_iter) * static_cast<size_t>(max_iter));
    const double x_offset = 0.0;
    const double y_offset = 0.0;
    const double z_offset = 0.0;
    const double new_shoot_speed = shoot_speed;
    const double high = pose[2];
    double OffsetedHigh = high + z_offset;
    const double distance_x = std::hypot(pose[0], pose[1]);
    const double pitch = std::atan2(high, distance_x) * 180.0 / M_PI;
    auto pitch_new = pitch;
    //开始使用龙格库塔法求解弹道补偿
    for (int i = 0; i < max_iter; i++) {
        //TODO:可以考虑将迭代起点改为世界坐标系下的枪口位置
        //初始化
        trajectory_points.clear();
        double x = x_offset;
        double y = y_offset;
        const double pitch_rad = pitch_new * M_PI / 180.0;
        double p = std::tan(pitch_rad);
        const double v = new_shoot_speed;
        const double p2 = p * p;
        double u = v / std::sqrt(1.0 + p2);
        const double delta_x = distance_x / static_cast<double>(R_K_iter);
        for (int j = 0; j < R_K_iter; j++) {
            const double sqrt_1_p2 = std::sqrt(1.0 + p * p);
            const double u2 = u * u;
            const double half_dx = delta_x * 0.5;
            const double k1_u = -k * u * sqrt_1_p2;
            const double k1_p = -g / u2;
            const double k1_u_sum = u + k1_u * half_dx;
            const double k1_p_sum = p + k1_p * half_dx;

            const double sqrt_1_p2_k2 = std::sqrt(1.0 + k1_p_sum * k1_p_sum);
            const double k2_u = -k * k1_u_sum * sqrt_1_p2_k2;
            const double k2_p = -g / (k1_u_sum * k1_u_sum);
            const double k2_u_sum = u + k2_u * half_dx;
            const double k2_p_sum = p + k2_p * half_dx;

            const double sqrt_1_p2_k3 = std::sqrt(1.0 + k2_p_sum * k2_p_sum);
            const double k3_u = -k * k2_u_sum * sqrt_1_p2_k3;
            const double k3_p = -g / (k2_u_sum * k2_u_sum);
            const double k3_u_sum = u + k3_u * half_dx;
            const double k3_p_sum = p + k3_p * half_dx;

            const double sqrt_1_p2_k4 = std::sqrt(1.0 + k3_p_sum * k3_p_sum);
            const double k4_u = -k * k3_u_sum * sqrt_1_p2_k4;
            const double k4_p = -g / (k3_u_sum * k3_u_sum);

            const double sixth_dx = delta_x / 6.0;
            u += sixth_dx * (k1_u + 2.0 * k2_u + 2.0 * k3_u + k4_u);
            p += sixth_dx * (k1_p + 2.0 * k2_p + 2.0 * k3_p + k4_p);

            x += delta_x;
            y += p * delta_x;
            trajectory_points.emplace_back(x, y);
        }
        //评估迭代结果,若小于迭代精度需求则停止迭代
        const double error = high - y;
        if (std::abs(error) <= stop_error) {
            break;
        } else {
            OffsetedHigh += error;
            pitch_new = std::atan2(OffsetedHigh, distance_x) * 180.0 / M_PI;
        }
    }
    return Trajectory{pitch_new, trajectory_points};
}

inline double getFlyingTime(const Eigen::Vector3d& target, double velocity) noexcept {
    if(velocity <= 0) 
    {
        std::cout<<"【error】: 射速错误,飞行时间计算失败"<<std::endl;
        return 0.0;
    }
    const double distance = std::hypot(target[0], target[1]);
    const double angle = std::atan2(target[2], distance);
    return distance / (velocity * std::cos(angle));
}

//return: yaw 角度制
inline double solve_yaw_angle(const Eigen::Vector3d& pose) noexcept {
    double yaw = atan2(pose[1], pose[0]) * 180 / M_PI;
    return yaw;
}

//return: pitch 角度制
inline double solve_pitch_angle(const Eigen::Vector3d& pose, const double& shoot_speed,
                                const std::string& type) noexcept {
    return calculateTrajectory(pose, shoot_speed, type).pitch_angle;
}

inline GimbalPose solve_angles_by_correct(const Eigen::Vector3d& pose,
                                    double shoot_speed,
                                    const std::string& type,
                                    double yaw_offset,
                                    double pitch_offset) noexcept {
    const double yaw = solve_yaw_angle(pose) + yaw_offset;
    const double pitch = solve_pitch_angle(pose, shoot_speed, type) + pitch_offset;
    return GimbalPose(yaw, pitch);
}

inline GimbalPose solve_angles(const Eigen::Vector3d& pose,
                                double shoot_speed,
                                const std::string& type) noexcept {
    const double yaw = solve_yaw_angle(pose);
    const double pitch = solve_pitch_angle(pose, shoot_speed, type);
    return GimbalPose(yaw, pitch);
}

// // 返回 pair< t_fly (s), X1 >
// std::pair<double, Eigen::Vector3d>
// calBulletFlyTime(const Eigen::Vector3d &X0,
//                 const Eigen::Vector3d &V0,
//                 double t0,
//                 double V_bullet){
//     Eigen::Vector3d A = X0 + V0 * t0;       // A = X0 + V0 * t0
//     double V0sq = V0.squaredNorm();         // ||V0||^2
//     double Asq  = A.squaredNorm();          // ||A||^2
//     double AdV0 = A.dot(V0);                // A·V0

//     // 二次方程：alpha*s^2 + beta*s + gamma = 0
//     double alpha = V_bullet * V_bullet - V0sq;
//     double beta  = -2.0 * AdV0;
//     double gamma = -Asq;

//     double disc = beta * beta - 4.0 * alpha * gamma;
//     disc = std::max(0.0, disc);             // 容忍微小的数值误差
//     double sqrtD = std::sqrt(disc);

//     double s1 = (-beta + sqrtD) / (2.0 * alpha);
//     double s2 = (-beta - sqrtD) / (2.0 * alpha);

//     // 选取最小的非负根
//     double s;
//     if (s1 >= 0.0 && s2 >= 0.0) s = std::min(s1, s2);
//     else if (s1 >= 0.0) s = s1;
//     else s = s2; // 假设至少有一个非负解

//     Eigen::Vector3d X1 = X0 + V0 * (t0 + s);
//     return {s, X1};
// }


}  // namespace rps
#endif
