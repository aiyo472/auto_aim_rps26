#ifndef ARMOR_DETECTOR__ARMOR_POSE_ESTIMATOR_HPP_
#define ARMOR_DETECTOR__ARMOR_POSE_ESTIMATOR_HPP_


// STD
#include <array>
#include <memory>
#include <vector>
// Eigen / Sophus
#include <Eigen/Core>
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>
// ROS2
#include <sensor_msgs/msg/camera_info.hpp>
// G2O
#include <g2o/core/auto_differentiation.h>
#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_vertex.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm.h>
#include <g2o/core/optimization_algorithm_factory.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>
// project headers
#include "armor_detector/armor.hpp"
#include "auto_aim_interfaces/msg/armor.hpp"
#include "rm_utils/common.hpp"
#include "rm_utils/pnp_solver.hpp"



namespace rps::auto_aim
{
G2O_USE_OPTIMIZATION_LIBRARY(dense);
//===============================
//   graph_optimizer
//===============================
// Vertex of graph optimization algorithm for the yaw angle
class VertexYaw : public g2o::BaseVertex<1, double> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    VertexYaw() = default;
    virtual void setToOriginImpl() override { _estimate = 0; }
    virtual void oplusImpl(const double *update) override;

    virtual bool read(std::istream &in) override { return true; }
    virtual bool write(std::ostream &out) const override { return true; }
    };

    // Edge of graph optimization algorithm for reporjection error calculation using
    // yaw angle and observation
    class EdgeProjection : public g2o::BaseBinaryEdge<2, Eigen::Vector2d, VertexYaw,
                                                    g2o::VertexPointXYZ> {
    public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    using InfoMatrixType = Eigen::Matrix<double, 2, 2>;

    EdgeProjection(const Sophus::SO3d &R_camera_imu, const Sophus::SO3d &R_pitch,
                    const Eigen::Vector3d &t, const Eigen::Matrix3d &K);
    virtual void computeError() override;

    virtual bool read(std::istream &in) override { return true; }
    virtual bool write(std::ostream &out) const override { return true; }

    private:
    Sophus::SO3d R_camera_imu_;
    Sophus::SO3d R_pitch_;
    Eigen::Vector3d t_;
    Eigen::Matrix3d K_;
};


//===============================
//          BaSolver
//===============================
// BA algorithm based Optimizer for the armor pose estimation (Particularly for
// the Yaw angle)
class BaSolver{
public:
    BaSolver(const std::array<double, 9> &camera_matrix,
            const std::vector<double> &dist_coeffs);

    std::vector<cv::Point3f> getPoints();

    // Solve the armor pose using the BA algorithm, return the optimized rotation
    Eigen::Matrix3d solveBa(const Armor &armor,
                            const Eigen::Vector3d &t_camera_armor,
                            const Eigen::Matrix3d &R_camera_armor,
                            const Eigen::Matrix3d &R_imu_camera);

    enum class EulerOrder { XYZ, XZY, YXZ, YZX, ZXY, ZYX };
    template <typename Vec3Like>
    Eigen::Matrix3d eulerToMatrix(const Vec3Like &euler, EulerOrder order = EulerOrder::XYZ) const;

    double computeReprojError(const Eigen::Matrix3d &camera2imu,
                                                    const Eigen::Vector3d &tvec,
                                                    const std::vector<cv::Point2f> &landmarks,
                                                    const std::vector<Eigen::Vector3d> &object_points,
                                                    double pitch,
                                                    double yaw) const noexcept;
    
    template <typename _Tp, int _rows, int _cols, int _options, int _maxRows, int _maxCols>
    cv::Mat eigenToCv(const Eigen::Matrix<_Tp, _rows, _cols, _options, _maxRows, _maxCols> &eigen_mat) ;
    

    bool solveBa(const Armor &armor,
            const Eigen::Matrix3d &R_imu_camera,
            const Eigen::Vector3d &t_camera_armor,
            cv::Mat &rmat) noexcept ;

private:
    Eigen::Matrix3d K_;  // Camera matrix
    g2o::SparseOptimizer optimizer_; // 优化器
    g2o::OptimizationAlgorithmProperty solver_property_;
    g2o::OptimizationAlgorithmLevenberg *lm_algorithm_;
};

//===============================
//     ArmorPoseEstimator
//===============================
class ArmorPoseEstimator{
public:
    explicit ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info);

    bool extractArmorPoses( const Armor &armor,
                            const Eigen::Matrix3d &R_imu_camera,
                            auto_aim_interfaces::msg::Armor &armor_msg);

    bool extractArmorPoses_inTracking(  const Eigen::Matrix3d &R_imu_camera,
                                        auto_aim_interfaces::msg::Armor &armor_msg); 

                    
    void enableBA(bool enable) { use_ba_ = enable; }

private:
    // Select the best PnP solution according to the armor's direction in image, only available for SOLVEPNP_IPPE
    void sortPnPResult( const Armor &armor, 
                        std::vector<cv::Mat> &rvecs,
                        std::vector<cv::Mat> &tvecs);

    // Convert a rotation matrix to RPY
    static Eigen::Vector3d rotationMatrixToRPY(const Eigen::Matrix3d &rvec);

    double calculateReprojectionError(const Armor &armor, const cv::Mat &rvec, const cv::Mat &tvec) const;

    bool use_ba_; // 是否使用BA优化
    Eigen::Matrix3d R_gimbal_camera_; // 云台到相机的旋转矩阵?
    // 装甲板三维空间的四个角点
    std::vector<cv::Point3f> small_pts_pnp_;
    std::vector<cv::Point3f> large_pts_pnp_;

    std::unique_ptr<BaSolver> ba_solver_;
    std::unique_ptr<PnPSolver> pnp_solver_;  


};

// ===================================
//            other
// ===================================

inline Eigen::MatrixXd cvToEigen(const cv::Mat &cv_mat) noexcept {
    Eigen::MatrixXd eigen_mat = Eigen::MatrixXd::Zero(cv_mat.rows, cv_mat.cols);
    cv::cv2eigen(cv_mat, eigen_mat);
    return eigen_mat;
}




}  // namespace rps::auto_aim




































#endif  // ARMOR_DETECTOR__ARMOR_POSE_ESTIMATOR_HPP_