#ifndef RM_UTILS_MATH_HPP_
#define RM_UTILS_MATH_HPP_
#include <cmath>
#include <ceres/jet.h>
#include "common.hpp"
#include <opencv2/core.hpp>
#include <Eigen/Dense>

namespace rps{

// 角度转弧度 D2R
inline constexpr double D2R(double angle) noexcept { 
    return angle * M_PI / 180.0; 
}
// 弧度转角度 R2D
inline constexpr double R2D(double angle) noexcept { 
    return angle * 180.0 / M_PI; 
}

// // 弧度限制到 -pi ~ pi
// inline double normalize_angle(const double& angle)
// {
//     const double result = fmod(angle + M_PI, 2.0*M_PI);
//     if(result <= 0.0) return result + M_PI;
//     return result - M_PI;
// }

// 归一化到 -pi ~ pi
inline double normalize_angle(const double& angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

// 实数求余，符号为除数符号，以表示 0 ～ range 区间
inline double reduced(const double& x, const double& range) {
    double times = range / (2. * M_PI);
    return times * (normalize_angle(x / times - M_PI) + M_PI);
}
// 获取 tar 最近的 cur
inline double get_closest(const double& cur, const double& tar, const double& period) {
    double reduced_value = reduced(cur, period);
    double possibles[3] = { reduced_value - period, reduced_value, reduced_value + period };
    double closest = possibles[0];
    for (double possible: possibles) {
        if (std::fabs(tar - possible) < std::fabs(tar - closest)) {
            closest = possible;
        }
    }
    return closest;
}

// 获取 tar 最近的 cur。获取结果可能不在 -pi 到 pi 之间，在(tar−π, tar+π]区间内
inline double get_closest_angle(const double& cur, const double& tar) {
    const double delta = normalize_angle(cur - tar);
    return tar + delta; // tar + cur - tar
}
/**
 * @brief 获取 tar 最近的 cur。
 * @param[in] meas  观测值
 * @param[in] pri_e 先验估计值
 * @return Eigen::Vector3d
 */
inline Eigen::Vector3d get_closest_ypd(const Eigen::Vector3d &meas, const Eigen::Vector3d &pri_e){
    Eigen::Vector3d ypd;
    ypd[0] = get_closest_angle(meas[0], pri_e[0]);  // yaw
    ypd[1] = get_closest_angle(meas[1], pri_e[1]);  // pitch
    ypd[2] = meas[2];                                   // distance
    return ypd;
}
/**
 * @brief 将 xyz 通过ceres转换为 ypd
 * @param[in] xyz
 * @param[out] ypd
 */
template<typename T>
void ceres_xyz_to_ypd(const T& xyz, T& ypd) {
    ypd[0] = ceres::atan2(xyz[1], xyz[0]);                                          // yaw
    ypd[1] = ceres::atan2(xyz[2], ceres::sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1]));  // pitch
    ypd[2] = ceres::sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2]);      // distance
};

/**
 * @brief 将 xyz 转换为 ypd
 * @param[in] xyz
 * @param[out] ypd
 */
template<typename T>
void xyz_to_ypd(const T& xyz, T& ypd) {
    ypd[0] = std::atan2(xyz[1], xyz[0]);                                        // yaw
    ypd[1] = std::atan2(xyz[2], std::sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1]));  // pitch
    ypd[2] = std::sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2]);    // distance
};
/**
 * @brief 获取弹道补偿后的云台pitch和yaw
 * @param[in] target_position
 * @param[in] shoot_speed
 * @return GimbalPose
 */
GimbalPose getAngle(const Eigen::Vector3d &target_position,const double &shoot_speed);

/**
 * @brief 点到直线距离
 * @param[in] pt
 * @param[in] line
 * @return double
 */
inline double pointLineDistance(const cv::Point2f& pt, const cv::Vec4f& line) {
    cv::Vec2f line_dir(line[0], line[1]);
    cv::Point2f line_pt(line[2], line[3]);
    return cv::norm((pt - line_pt).cross(line_dir));
}

// 总是返回 0 ~ pi
inline double get_abs_angle(const Eigen::Vector2d& vec1, const Eigen::Vector2d& vec2) {
    if (vec1.norm() == 0. || vec2.norm() == 0.) {
        return 0.;
    }
    return std::acos(vec1.dot(vec2) / (vec1.norm() * vec2.norm()));
}
}
#endif