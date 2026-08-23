#include "rm_utils/pnp_solver.hpp"

namespace rps{
PnPSolver::PnPSolver(const std::array<double, 9> &camera_matrix,
                    const std::vector<double> &distortion_coefficients,
                    cv::SolvePnPMethod method)
: camera_matrix_(cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_matrix.data())).clone())
, dist_coeffs_(cv::Mat(1, 5, CV_64F, const_cast<double *>(distortion_coefficients.data())).clone())
, method_(method){

}

bool PnPSolver::solvePnPGeneric(const std::vector<cv::Point2f> &image_points,
                    const std::vector<cv::Point3f> &object_points,
                    std::vector<cv::Mat> &rvecs,
                    std::vector<cv::Mat> &tvecs) const{
    rvecs.clear();
    tvecs.clear();
    int solutions = cv::solvePnPGeneric(object_points, 
                                        image_points, 
                                        camera_matrix_, 
                                        dist_coeffs_, 
                                        rvecs, tvecs, 
                                        false, method_);
    return solutions > 0;
}

bool PnPSolver::solvePnP(const std::vector<cv::Point2f> &image_points,
                        const std::vector<cv::Point3f> &object_points,
                        cv::Mat & rvec,
                        cv::Mat & tvec) const{
    return cv::solvePnP(object_points, image_points, camera_matrix_, dist_coeffs_, rvec, tvec, false, method_);
}

std::vector<cv::Point2f> PnPSolver::getReprojectedPoints(const std::vector<cv::Point3f> &object_points,
                                                        const cv::Mat &rvec,
                                                        const cv::Mat &tvec) const{
    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(object_points, rvec, tvec, camera_matrix_, dist_coeffs_, reprojected_points);
    return reprojected_points;
}



}