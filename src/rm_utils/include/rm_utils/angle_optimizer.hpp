#ifndef RM_UTILS_ANGLE_OPTIMIZER_HPP_
#define RM_UTILS_ANGLE_OPTIMIZER_HPP_

#include <vector>
#include <opencv2/core.hpp>
#include <Eigen/Dense>

#include "rm_utils/math.hpp"

namespace rps{
//角度优化器
const int FIND_ANGLE_ITERATIONS = 12;               // 三分法迭代次数 理想精度 < 1.
const double SIMPLE_TOP_TRACK_AREA_RATIO = 2.;      // 陀螺跟踪面积比例
const double DETECTOR_ERROR_PIXEL_BY_SLOPE = 2.;    // 基于斜率的识别像素误差估计

struct OptimizeObject{
    std::vector<cv::Point3f> obj_points;            //装甲板坐标系下，装甲板上点的坐标
    std::vector<cv::Point2f> detected_points;       //识别的图像坐标系下装甲板各个角点的坐标
    cv::Point3f pose;                               //装甲板在相机图像坐标系下的平移矩阵
    double yaw;                                     //相机/云台/odom_aim系到装甲板旋转角
    double pitch;
    double roll = 0.;
};

// 计算重投影点
std::vector<cv::Point2f> calReprojectionPoints(const OptimizeObject& obj,
                                                const Eigen::Matrix3d& imu_to_camera, //相机/云台坐标系到相机图像坐标系旋转矩阵
                                                const Eigen::Matrix3d& camera_matrix); //相机内参 
double calReprojectionError(const std::vector<cv::Point2f>& reprojected_points,     //归一化后的投影点
                            const std::vector<cv::Point2f>& detected_points);                       
double calReprojectionError(const std::vector<cv::Point2f>& reprojected_points,
                            const std::vector<cv::Point2f>& detected_points,
                            double inclined);

class SingleCost {
public:
    explicit SingleCost(const OptimizeObject& obj, const Eigen::Matrix3d& imu_to_camera, const Eigen::Matrix3d& camera_matrix)
        : obj_(obj), imu_to_camera_(imu_to_camera), camera_matrix_(camera_matrix) {}
    double operator()(const double& angle);

private:
    const OptimizeObject obj_;
    const Eigen::Matrix3d imu_to_camera_;
    const Eigen::Matrix3d camera_matrix_;
};


class DoubleCost {
public:
    explicit DoubleCost(const OptimizeObject& left_obj, const OptimizeObject& right_obj, 
                        const Eigen::Matrix3d& imu_to_camera, const Eigen::Matrix3d& camera_matrix)
        : left_obj_(left_obj), right_obj_(right_obj), imu_to_camera_(imu_to_camera), camera_matrix_(camera_matrix) {}
    double operator()(const double& angle);

    std::string type_; // left or right
private:
    const OptimizeObject left_obj_;
    const OptimizeObject right_obj_;

    const Eigen::Matrix3d imu_to_camera_;
    const Eigen::Matrix3d camera_matrix_;

};

/**
 * @brief 三分查找法，用于在给定区间 [left, right] 内通过迭代逼近寻找函数 cost_function 的最小值点
 * @param left 左边界
 * @param right 右边界
 * @param cost_function 目标函数，接受一个 ValueT 类型的参数并返回对应的代价值
 * @param iterations_num 迭代次数，决定了搜索的精度
 * @return std::pair<ValueT, ValueT> 返回最小值点及最小值点对应的误差
 */
class Trisection {
public:
    template<typename ValueT, class Func>
    std::pair<ValueT, ValueT>
    find(ValueT left, ValueT right, Func&& cost_function, const int& iterations_num) {
        ValueT phi = (std::sqrt(5.) - 1.) / 2.; // 黄金分割系数 ≈ 0.618         //三分法，用这个会提速（？）
        ValueT ml_cost = 0., mr_cost = 0.;
        int reserved = -1;
        for (int i = 0; i < iterations_num; ++i) {
            ValueT ml = left + (right - left) * (1. - phi);
            ValueT mr = left + (right - left) * phi;
            if (reserved != 0) {
                ml_cost = cost_function(ml);
            }
            if (reserved != 1) {
                mr_cost = cost_function(mr);
            }
            if (ml_cost < mr_cost) {
                right = mr;
                mr_cost = ml_cost;
                reserved = 1;
            } else {
                left = ml;
                ml_cost = mr_cost;
                reserved = 0;
            }
        }
        return std::make_pair((left + right) / ValueT(2), right - left);
    }
};


class AngleOptimizer{
public:
    AngleOptimizer(const Eigen::Matrix3d& camera_matrix);
    ~AngleOptimizer();

    std::vector<double> optimizeAngle(const std::vector<OptimizeObject>& objs, const Eigen::Matrix3d& imu_to_camera);
private:
    Trisection trisection_;
    Eigen::Matrix3d camera_matrix_;
};




} // namespace rps

#endif