#include "armor_detector/armor_pose_estimator.hpp"

// C++ standard library
#include <cmath>
#include <iostream>

// Third-party
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

// ROS2
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// G2O
#include <g2o/core/optimization_algorithm_factory.h>
#include <g2o/core/robust_kernel.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/types/slam3d/types_slam3d.h>


namespace rps::auto_aim{
    //===============================
    //   graph_optimizer
    //===============================
    void VertexYaw::oplusImpl(const double *update) {
    Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, update[0])) *
                        Sophus::SO3d::exp(Eigen::Vector3d(0, 0, _estimate));
    _estimate = R_yaw.log()(2);
    }

    EdgeProjection::EdgeProjection(const Sophus::SO3d &R_camera_imu,
                                const Sophus::SO3d &R_pitch,
                                const Eigen::Vector3d &t,
                                const Eigen::Matrix3d &K)
        : R_camera_imu_(R_camera_imu), R_pitch_(R_pitch), t_(t), K_(K) {}
//TODO:改成上交的函数
    void EdgeProjection::computeError() {
    // Get the rotation
    double yaw = static_cast<VertexYaw *>(_vertices[0])->estimate();
    Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, yaw));
    Sophus::SO3d R = R_camera_imu_ * R_yaw * R_pitch_;

    // Get the 3D point
    Eigen::Vector3d p_3d =
        static_cast<g2o::VertexPointXYZ *>(_vertices[1])->estimate();

    // Get the observed 2D point
    Eigen::Vector2d obs(_measurement);

    // Project the 3D point to the 2D point
    Eigen::Vector3d p_2d = R * p_3d + t_;
    p_2d = K_ * (p_2d / p_2d.z());

    // Calculate the error
    _error = obs - p_2d.head<2>();
    }
//===============================
//          BaSolver
//===============================
BaSolver::BaSolver(const std::array<double, 9> &camera_matrix,
                    const std::vector<double> &dist_coeffs){
                        
    K_ = Eigen::Matrix3d::Identity();
    K_(0, 0) = camera_matrix[0];
    K_(1, 1) = camera_matrix[4];
    K_(0, 2) = camera_matrix[2];
    K_(1, 2) = camera_matrix[5];

    // Optimization information
    optimizer_.setVerbose(false);
    // Optimization method

    optimizer_.setAlgorithm(
        g2o::OptimizationAlgorithmFactory::instance()->construct("lm_dense", solver_property_));

    // Initial step size
    lm_algorithm_ = dynamic_cast<g2o::OptimizationAlgorithmLevenberg *>(
        const_cast<g2o::OptimizationAlgorithm *>(optimizer_.algorithm()));
    lm_algorithm_->setUserLambdaInit(0.1);
}

Eigen::Matrix3d BaSolver::solveBa(const Armor &armor, const Eigen::Vector3d &t_camera_armor,
                                const Eigen::Matrix3d &R_camera_armor,
                                const Eigen::Matrix3d &R_imu_camera){
     // Reset optimizer
    optimizer_.clear();

    // Essential coordinate system transformation
    Eigen::Matrix3d R_imu_armor = R_imu_camera * R_camera_armor;
    Sophus::SO3d R_camera_imu = Sophus::SO3d(R_imu_camera.transpose());

    // Compute the initial yaw from rotation matrix
    double initial_armor_yaw;
    auto theta_by_sin = std::asin(-R_imu_armor(0, 1));
    auto theta_by_cos = std::acos(R_imu_armor(1, 1));
    if (std::abs(theta_by_sin) > 1e-5) {
        initial_armor_yaw = theta_by_sin > 0 ? theta_by_cos : -theta_by_cos;
    } else {
        initial_armor_yaw = R_imu_armor(1, 1) > 0 ? 0 : CV_PI;
    }

    // Get the pitch angle of the armor
    double armor_pitch =
        armor.number == "outpost" ? -FIFTTEN_DEGREE_RAD : FIFTTEN_DEGREE_RAD;
    Sophus::SO3d R_pitch = Sophus::SO3d::exp(Eigen::Vector3d(0, armor_pitch, 0));

    // Get the 3D points of the armor
    const auto armor_size =
        armor.type == ArmorType::SMALL
            ? Eigen::Vector2d(SMALL_ARMOR_WIDTH, SMALL_ARMOR_HEIGHT)
            : Eigen::Vector2d(LARGE_ARMOR_WIDTH, LARGE_ARMOR_HEIGHT);
    const auto object_points =
        armor.buildObjectPoints<Eigen::Vector3d>(armor_size(0), armor_size(1));

    // Fill the optimizer
    size_t id_counter = 0;

    VertexYaw *v_yaw = new VertexYaw();
    v_yaw->setId(id_counter++);
    v_yaw->setEstimate(initial_armor_yaw);
    optimizer_.addVertex(v_yaw);

    const auto &landmarks = armor.landmarks();
    for (size_t i = 0; i < Armor::N_LANDMARKS; i++) {
    g2o::VertexPointXYZ *v_point = new g2o::VertexPointXYZ();
    v_point->setId(id_counter++);
    v_point->setEstimate(Eigen::Vector3d(
        object_points[i].x(), object_points[i].y(), object_points[i].z()));
    v_point->setFixed(true);
    optimizer_.addVertex(v_point);

    EdgeProjection *edge =
        new EdgeProjection(R_camera_imu, R_pitch, t_camera_armor, K_);
    edge->setId(id_counter++);
    edge->setVertex(0, v_yaw);
    edge->setVertex(1, v_point);
    edge->setMeasurement(Eigen::Vector2d(landmarks[i].x, landmarks[i].y));
    edge->setInformation(EdgeProjection::InfoMatrixType::Identity());
    edge->setRobustKernel(new g2o::RobustKernelHuber());
    optimizer_.addEdge(edge);
    } 

    // Start optimizing
    optimizer_.initializeOptimization();
    optimizer_.optimize(20); //迭代20次

    // Get yaw angle after optimization
    double yaw_optimized = v_yaw->estimate();

    if (std::isnan(yaw_optimized)) {
        // RCLCPP_ERROR("armor_detector", "Yaw angle is nan after optimization");
        std::cerr<<"Yaw angle is nan after optimization"<<std::endl;
        return R_camera_armor;
    }

    Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, yaw_optimized));
    return (R_camera_imu * R_yaw * R_pitch).matrix();
}

// Convert euler angles to rotation matrix
template <typename Vec3Like>
Eigen::Matrix3d BaSolver::eulerToMatrix(const Vec3Like &euler, EulerOrder order) const{
    auto r = Eigen::AngleAxisd(euler[0], Eigen::Vector3d::UnitX());
    auto p = Eigen::AngleAxisd(euler[1], Eigen::Vector3d::UnitY());
    auto y = Eigen::AngleAxisd(euler[2], Eigen::Vector3d::UnitZ());
    switch (order) {
        case EulerOrder::XYZ:
        return (y * p * r).matrix();
        case EulerOrder::XZY:
        return (p * y * r).matrix();
        case EulerOrder::YXZ:
        return (y * r * p).matrix();
        case EulerOrder::YZX:
        return (r * y * p).matrix();
        case EulerOrder::ZXY:
        return (p * r * y).matrix();
        case EulerOrder::ZYX:
        return (r * p * y).matrix();
    }
}

double BaSolver::computeReprojError(const Eigen::Matrix3d &camera2imu,
                                    const Eigen::Vector3d &tvec,
                                    const std::vector<cv::Point2f> &landmarks,
                                    const std::vector<Eigen::Vector3d> &object_points,
                                    double pitch,
                                    double yaw) const noexcept {
  // Construct rotation: IMU → Armor with fixed pitch and candidate yaw
  std::array<double, 3> euler = {0, pitch, yaw};
  Eigen::Matrix3d imu2armor = eulerToMatrix(euler, EulerOrder::XYZ);

  // Camera → IMU → Armor
  Eigen::Matrix3d R = camera2imu * imu2armor;
  Eigen::Matrix3d K = K_;

  double total_error = 0.0;
  for (size_t i = 0; i < object_points.size(); i++) {
    // Project 3D object point to image
    Eigen::Vector3d p = R * object_points[i] + tvec;
    if (p.z() <= 0) return 1e9;  // Behind camera
    p = K * (p / p.z());

    double dx = p.x() - landmarks[i].x;
    double dy = p.y() - landmarks[i].y;
    total_error += dx * dx + dy * dy;
  }
  return total_error;
}

template <typename _Tp, int _rows, int _cols, int _options, int _maxRows, int _maxCols>
cv::Mat BaSolver::eigenToCv(const Eigen::Matrix<_Tp, _rows, _cols, _options, _maxRows, _maxCols> &eigen_mat) {
  cv::Mat cv_mat;
  cv::eigen2cv(eigen_mat, cv_mat);
  return cv_mat;
}

bool BaSolver::solveBa(const Armor &armor,
                                const Eigen::Matrix3d &R_imu_camera,
                                const Eigen::Vector3d &t_camera_armor,
                                cv::Mat &rmat) noexcept {

    auto landmarks = armor.landmarks();

    // Coordinate transforms
    Eigen::Matrix3d camera2imu = R_imu_camera.transpose();
    Eigen::Vector3d tvec(t_camera_armor);

    // Object points and pitch prior
    auto armor_size = armor.type == ArmorType::SMALL
                        ? Eigen::Vector2d(SMALL_ARMOR_WIDTH, SMALL_ARMOR_HEIGHT)
                        : Eigen::Vector2d(LARGE_ARMOR_WIDTH, LARGE_ARMOR_HEIGHT);
    auto object_points = Armor::buildObjectPoints<Eigen::Vector3d>(armor_size(0), armor_size(1));
    double pitch = armor.number == "outpost" ? -FIFTTEN_DEGREE_RAD : FIFTTEN_DEGREE_RAD;

    // --- Stage 1: Coarse search over 360° with 1° steps ---
    double best_yaw = 0.0;
    double min_error = 1e9;
    constexpr int COARSE_STEPS = 360;
    constexpr double COARSE_STEP_RAD = CV_PI / 180.0;  // 1 degree

    for (int i = 0; i < COARSE_STEPS; i++) {
        double yaw = -CV_PI + i * COARSE_STEP_RAD;
        double error = computeReprojError(camera2imu, tvec, landmarks, object_points, pitch, yaw);
        if (error < min_error) {
        min_error = error;
        best_yaw = yaw;
        }
    }

    // --- Stage 2: Fine search ±2° around best with 0.1° steps ---
    constexpr double FINE_RANGE_RAD = 2.0 * CV_PI / 180.0;
    constexpr double FINE_STEP_RAD = 0.1 * CV_PI / 180.0;
    double fine_start = best_yaw - FINE_RANGE_RAD;
    double fine_end = best_yaw + FINE_RANGE_RAD;

    for (double yaw = fine_start; yaw <= fine_end; yaw += FINE_STEP_RAD) {
        double error = computeReprojError(camera2imu, tvec, landmarks, object_points, pitch, yaw);
        if (error < min_error) {
        min_error = error;
        best_yaw = yaw;
        }
    }

    // Construct optimized rotation matrix
    std::array<double, 3> best_euler = {0, pitch, best_yaw};
    Eigen::Matrix3d imu2armor = eulerToMatrix(best_euler, EulerOrder::XYZ);
    Eigen::Matrix3d rmat_optimized = R_imu_camera.transpose().transpose() * imu2armor;
    // imu2camera^T^T = imu2camera, so: rmat_optimized = imu2camera * imu2armor
    // But we need camera2armor = (imu2camera)^T * imu2armor
    rmat_optimized = R_imu_camera.transpose() * imu2armor;

    // Convert Eigen to cv::Mat
    rmat = eigenToCv(rmat_optimized);
    
    return true;
}


//===============================
//     ArmorPoseEstimator
//===============================

ArmorPoseEstimator::ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info){
    pnp_solver_ = std::make_unique<PnPSolver>(camera_info->k, camera_info->d);
    ba_solver_ = std::make_unique<BaSolver>(camera_info->k, camera_info->d);

    R_gimbal_camera_ = Eigen::Matrix3d::Identity();
    R_gimbal_camera_ <<  0, 0, 1, 
                        -1, 0, 0,
                         0,-1, 0;  

    small_pts_pnp_ = Armor::buildObjectPoints<cv::Point3f>(SMALL_ARMOR_WIDTH, SMALL_ARMOR_HEIGHT);
    large_pts_pnp_ = Armor::buildObjectPoints<cv::Point3f>(LARGE_ARMOR_WIDTH, LARGE_ARMOR_HEIGHT);

}


bool ArmorPoseEstimator::extractArmorPoses( const Armor &armor,
                                            const Eigen::Matrix3d &R_imu_camera,
                                            auto_aim_interfaces::msg::Armor &armor_msg){
    std::vector<cv::Mat> rvecs, tvecs;
    // 可能是pnp出了问题？
    bool success = pnp_solver_->solvePnPGeneric(armor.landmarks(),
                                                armor.type == ArmorType::SMALL ? small_pts_pnp_ : large_pts_pnp_,
                                                rvecs, tvecs);//输入点>=400000000,返回两个解决方案
    if(success){
        sortPnPResult(armor, rvecs, tvecs);
        cv::Mat rmat;
        cv::Rodrigues(rvecs[0], rmat);
        Eigen::Matrix3d rvec = cvToEigen(rmat);
        Eigen::Vector3d tvec = cvToEigen(tvecs[0]);
        double armor_roll =rotationMatrixToRPY(R_gimbal_camera_ * rvec)[0] * 180 / M_PI;

        if (use_ba_ && armor_roll < 15) {
            // Use BA alogorithm to optimize the pose from PnP
            // solveBa() will modify the rotation_matrix
            // rvec = ba_solver_->solveBa(armor, tvec, rvec, R_imu_camera);
            //cod ba优化
            ba_solver_->solveBa(armor, R_imu_camera,tvec,rmat);
            // cv::Rodrigues(rmat, rvecs[0]);
            rvec = cvToEigen(rmat);
            // tvec = cvToEigen(tvecs[0]);
            // std::cout << "armor_roll = "<<armor_roll<<std::endl;
        } 
        // std::cout<<tvec<<std::endl;

        // tf2::Matrix3x3 tf2_matrix(  rmat.at<double>(0, 0), rmat.at<double>(0, 1), rmat.at<double>(0, 2),
        //                             rmat.at<double>(1, 0), rmat.at<double>(1, 1), rmat.at<double>(1, 2),
        //                             rmat.at<double>(2, 0), rmat.at<double>(2, 1), rmat.at<double>(2, 2));


        tf2::Matrix3x3 tf2_matrix(  rvec(0, 0), rvec(0, 1), rvec(0, 2),
                                    rvec(1, 0), rvec(1, 1), rvec(1, 2),
                                    rvec(2, 0), rvec(2, 1), rvec(2, 2));

        tf2::Quaternion tf2_quaternion;
        tf2_matrix.getRotation(tf2_quaternion);
        armor_msg.type = ARMOR_TYPE_STR[static_cast<int>(armor.type)];
        armor_msg.number = armor.number;
        armor_msg.pose.position.x = tvec(0);
        armor_msg.pose.position.y = tvec(1);
        armor_msg.pose.position.z = tvec(2);
        armor_msg.pose.orientation = tf2::toMsg(tf2_quaternion);


        double roll, pitch, yaw;
        tf2::Matrix3x3(tf2_quaternion).getRPY(roll, pitch, yaw);
        // std::cout << "roll: " << roll*180/M_PI << " pitch: " << pitch*180/M_PI << " yaw: " << yaw *180/M_PI<< std::endl;
        
        return true;
    }
    return false;
    
    
}   


void ArmorPoseEstimator::sortPnPResult(const Armor &armor,
                                    std::vector<cv::Mat> &rvecs,
                                    std::vector<cv::Mat> &tvecs)  {
    constexpr float PROJECT_ERR_THRES = 3.0;

    // 获取这两个解
    cv::Mat &rvec1 = rvecs.at(0);
    cv::Mat &tvec1 = tvecs.at(0);
    cv::Mat &rvec2 = rvecs.at(1);
    cv::Mat &tvec2 = tvecs.at(1);

     // 将旋转向量转换为旋转矩阵
    cv::Mat R1_cv, R2_cv;
    cv::Rodrigues(rvec1, R1_cv);
    cv::Rodrigues(rvec2, R2_cv);

     // 转换为Eigen矩阵
    Eigen::Matrix3d R1 = cvToEigen(R1_cv);
    Eigen::Matrix3d R2 = cvToEigen(R2_cv);

    // 计算云台系下装甲板的RPY角
    auto rpy1 = rotationMatrixToRPY(R_gimbal_camera_ * R1);
    auto rpy2 = rotationMatrixToRPY(R_gimbal_camera_ * R2);


    double error1 = calculateReprojectionError(armor , rvec1, tvec1);
    // std::cout << "error1 = "<<error1<<std::endl;
    // std::cout << "rpy1 = "<<rpy1[0]<<std::endl;
    double error2 = calculateReprojectionError(armor, rvec2, tvec2);
    // std::cout << "error2 = "<<error2<<std::endl;
    // std::cout << "rpy2 = "<<rpy2[0]<<std::endl;
    // 两个解的重投影误差差距较大或者roll角度较大时，不做选择
    // 为什么两个解重投影误差大的时候不作选择？
    if ((error2 / error1 > PROJECT_ERR_THRES) || (rpy1[0] > 10.0 * M_PI / 180.0) ||
      (rpy2[0] > 10.0 * M_PI / 180.0)) {
        return;
    } 

    // 计算灯条在图像中的倾斜角度
    double l_angle =
      std::atan2(armor.left_light.axis.y, armor.left_light.axis.x) * 180 / M_PI;
    double r_angle =
      std::atan2(armor.right_light.axis.y, armor.right_light.axis.x) * 180 / M_PI;
    double angle = (l_angle + r_angle) / 2;
    angle += 90.0;

    if (armor.number == "outpost") angle = -angle;
    // 根据倾斜角度选择解
    // 如果装甲板左倾（angle > 0），选择Yaw为负的解
    // 如果装甲板右倾（angle < 0），选择Yaw为正的解
    // TODO：根据小陀螺旋转方向选择解？
    if ((angle > 0 && rpy1[2] > 0 && rpy2[2] < 0) ||
        (angle < 0 && rpy1[2] < 0 && rpy2[2] > 0)) {
        std::swap(rvec1, rvec2);
        std::swap(tvec1, tvec2);
        // RCLCPP_DEBUG("armor_detector", "PnP Solution 2 Selected");
        // std::cerr<<"PnP Solution 2 Selected"<<std::endl;
    }
}


Eigen::Vector3d ArmorPoseEstimator::rotationMatrixToRPY(const Eigen::Matrix3d &rvec) {
  // Transform to camera frame
    Eigen::Quaterniond q(rvec);
    // Get armor yaw
    tf2::Quaternion tf_q(q.x(), q.y(), q.z(), q.w());
    Eigen::Vector3d rpy;
    tf2::Matrix3x3(tf_q).getRPY(rpy[0], rpy[1], rpy[2]);
    return rpy;
}

double ArmorPoseEstimator::calculateReprojectionError(const Armor &armor, const cv::Mat &rvec, const cv::Mat &tvec) const{
    auto reprojected_points = pnp_solver_->getReprojectedPoints(armor.type == ArmorType::SMALL ? small_pts_pnp_ : large_pts_pnp_, rvec, tvec);
    double error = 0.0;
    std::vector<cv::Point2f> image_points = armor.landmarks();
    for(int i = 0; i < reprojected_points.size(); i++){
        error += cv::norm(image_points[i] - reprojected_points[i]);
    }
    return error;
}

//=============================
//          other
//=============================



} // namespace rps::auto_aim
