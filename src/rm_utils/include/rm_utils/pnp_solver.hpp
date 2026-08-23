#ifndef RM_UTILS__PNP_SOLVER_HPP_
#define RM_UTILS__PNP_SOLVER_HPP_

// STD
#include <array>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

// project headers
#include "rm_utils/common.hpp"


namespace rps
{

class PnPSolver{
public:
    PnPSolver(const std::array<double, 9> &camera_matrix,
            const std::vector<double> &distortion_coefficients,
            cv::SolvePnPMethod method = cv::SOLVEPNP_IPPE );
    
    bool solvePnPGeneric(const std::vector<cv::Point2f> &image_points,
                        const std::vector<cv::Point3f> &object_points,
                        std::vector<cv::Mat> &rvecs,
                        std::vector<cv::Mat> &tvecs) const;

    bool solvePnP(const std::vector<cv::Point2f> &image_points,
                const std::vector<cv::Point3f> &object_points,
                cv::Mat & rvec,
                cv::Mat & tvec) const;

    std::vector<cv::Point2f> getReprojectedPoints(const std::vector<cv::Point3f> &object_points,
                                                const cv::Mat &rvec,
                                                const cv::Mat &tvec) const;

    cv::Mat getDistCoeffs() const {
        return dist_coeffs_;
    }

private:
    cv::Mat camera_matrix_; // 相机内参矩阵
    cv::Mat dist_coeffs_;// 畸变系数
    cv::SolvePnPMethod method_;
};

} // namespace rps
#endif // RM_UTILS__PNP_SOLVER_HPP_