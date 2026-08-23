#include "rm_utils/angle_optimizer.hpp"


namespace rps{
std::vector<cv::Point2f> calReprojectionPoints(const OptimizeObject& obj,
                                                const Eigen::Matrix3d& imu_to_camera, 
                                                const Eigen::Matrix3d& camera_matrix){
    Eigen::Matrix3d R_roll = Eigen::AngleAxisd(obj.roll, Eigen::Vector3d::UnitX()).matrix();
    Eigen::Matrix3d R_pitch = Eigen::AngleAxisd(obj.pitch, Eigen::Vector3d::UnitY()).matrix();
    Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(obj.yaw, Eigen::Vector3d::UnitZ()).matrix();
    Eigen::Matrix3d R_camera_imu = imu_to_camera.transpose();
    //旋转矩阵顺序yaw -- pitch -- roll（先绕x后绕y再绕z），与之前的____保持一致
    Eigen::Matrix3d R_camera_armor = R_camera_imu * R_yaw * R_pitch * R_roll;   

    Eigen::Vector3d T_camera_armor(obj.pose.x, obj.pose.y, obj.pose.z);

    std::vector<cv::Point2f> reprojected_points;
    for(size_t j = 0; j < obj.obj_points.size(); ++j){
        //现实坐标点转换到图像坐标系下，并归一化
        Eigen::Vector3d p_3d(obj.obj_points[j].x, obj.obj_points[j].y, obj.obj_points[j].z);
        Eigen::Vector3d p_2d = R_camera_armor * p_3d + T_camera_armor;      
        p_2d = camera_matrix * (p_2d / p_2d.z());                           
        reprojected_points.push_back(cv::Point2f(p_2d.x(), p_2d.y()));
    }

    return reprojected_points;
}

double calReprojectionError(const std::vector<cv::Point2f>& reprojected_points,
                            const std::vector<cv::Point2f>& detected_points) {
    double error = 0.0;
    for (size_t i = 0; i < reprojected_points.size(); ++i) {
        double dx = reprojected_points[i].x - detected_points[i].x;
        double dy = reprojected_points[i].y - detected_points[i].y;
        error += std::sqrt(dx * dx + dy * dy);
    }
    return error / reprojected_points.size();
}

double calReprojectionError(const std::vector<cv::Point2f>& reprojected_points,
                            const std::vector<cv::Point2f>& detected_points,
                            double inclined) {
    std::size_t size = reprojected_points.size();
    std::vector<Eigen::Vector2d> refs;
    std::vector<Eigen::Vector2d> pts;
    for (std::size_t i = 0u; i < size; ++i) {
        refs.emplace_back(reprojected_points[i].x, reprojected_points[i].y);
        pts.emplace_back(detected_points[i].x, detected_points[i].y);
    }
    double cost = 0.;
    for (std::size_t i = 0u; i < size; ++i) {
        std::size_t p = (i + 1u) % size;
        // i - p 构成线段。过程：先移动起点，再补长度，再旋转
        Eigen::Vector2d ref_d = refs[p] - refs[i]; // 标准
        Eigen::Vector2d pt_d = pts[p] - pts[i];
        // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
        double pixel_dis = (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm())
                            + std::fabs(ref_d.norm() - pt_d.norm()))
                            / ref_d.norm();// dis 是指方差平面内到原点的距离
        double angular_dis = ref_d.norm() * get_abs_angle(ref_d, pt_d) / ref_d.norm();//夹角    
        // 平方可能是为了配合 sin 和 cos
        // 弧度差代价（0 度左右占比应该大）
        double cost_i = pow(pixel_dis, 2) * std::sin(inclined)
                      + pow(angular_dis, 2) * std::cos(inclined) * DETECTOR_ERROR_PIXEL_BY_SLOPE;
        // 重投影像素误差越大，越相信斜率
        cost += std::sqrt(cost_i);
    }
    return cost;
}

double SingleCost::operator()(const double& angle){
    return calReprojectionError(
        calReprojectionPoints(obj_, imu_to_camera_, camera_matrix_), 
        obj_.detected_points, angle);
}

double DoubleCost::operator()(const double& angle){
    if(type_ == "left")
        return calReprojectionError(
        calReprojectionPoints(left_obj_, imu_to_camera_, camera_matrix_), 
        left_obj_.detected_points, angle) + 
        calReprojectionError(
        calReprojectionPoints(right_obj_, imu_to_camera_, camera_matrix_), 
        right_obj_.detected_points, angle + M_PI_2);
    else if(type_ == "right"){
        return calReprojectionError(
        calReprojectionPoints(left_obj_, imu_to_camera_, camera_matrix_), 
        left_obj_.detected_points, angle - M_PI_2) + 
        calReprojectionError(
        calReprojectionPoints(right_obj_, imu_to_camera_, camera_matrix_), 
        right_obj_.detected_points, angle);
    }else{
        return 0.0;
    }
}


AngleOptimizer::AngleOptimizer(const Eigen::Matrix3d& camera_matrix)
    : camera_matrix_(camera_matrix) {}

AngleOptimizer::~AngleOptimizer() {}

std::vector<double> AngleOptimizer::optimizeAngle
    (const std::vector<OptimizeObject>& objs, const Eigen::Matrix3d& imu_to_camera){
    // std::cout<<"[AngleOptimizer] Start optimize angle...---------------------------------------"<<std::endl;
    std::vector<double> angles;
    if(objs.size() == 1){
        SingleCost cost_func(objs[0], imu_to_camera, camera_matrix_);
        auto [best_angle, min_error] = trisection_.find(0., M_PI , cost_func, FIND_ANGLE_ITERATIONS);
        angles.push_back(best_angle);
        return angles;
    }
    else if(objs.size() == 2){
        DoubleCost cost_func(objs[0], objs[1], imu_to_camera, camera_matrix_);

        cost_func.type_ = "left";
        auto [left_best_angle, left_min_error] = trisection_.find(M_PI * 1 / 2, M_PI * 3 / 2, cost_func, FIND_ANGLE_ITERATIONS);
        angles.push_back(left_best_angle);
        cost_func.type_ = "right";
        auto [right_best_angle, right_min_error] = trisection_.find(M_PI * 1 / 2, M_PI * 3 / 2, cost_func, FIND_ANGLE_ITERATIONS);
        angles.push_back(right_best_angle);
        return angles;
    }else{
        // Unsupported number of objects
        return {};
    }
}


}//namespace rps