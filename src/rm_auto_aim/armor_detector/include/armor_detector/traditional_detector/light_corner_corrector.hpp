#ifndef ARMOR_DETECTOR_LIGHT_CORNER_CORRECTOR_HPP_
#define ARMOR_DETECTOR_LIGHT_CORNER_CORRECTOR_HPP_

// C++ standard library
#include <string>

// Third-party
#include <opencv2/opencv.hpp>

// Project
#include "armor_detector/armor.hpp"

namespace rps::auto_aim {

struct SymmetryAxis {
    cv::Point2f centroid;
    cv::Point2f direction;
    float mean_val; // Mean brightness
};

// This class is used to improve the precision of the corner points of the light bar.
// First, the PCA algorithm is used to find the symmetry axis of the light bar,
// and then along the symmetry axis to find the corner points of the light bar based on the gradient of brightness.
class LightCornerCorrector {
public:
    explicit LightCornerCorrector(bool debug = false) noexcept : debug_(debug)

    {}

    // TODO: 根据灯条的外接轮廓，框出图像上灯条所在矩形区域（区域需要放大一定程度），对矩形区域进行图像处理，获得平滑的灯条，以减少灯条抖动

    // Correct the corners of the armor's lights
    void correctCorners(Armor &armor, const cv::Mat &gray_img);

    Light findLightBarycenter(Light light, const cv::Mat &gray_img,
                                double extend_dist = 32768.0, double radius_ratio = 0.15);


private:
    // Find the symmetry axis of the light
    SymmetryAxis findSymmetryAxis(const cv::Mat &gray_img, const Light &light);

    // Find the corner of the light
    cv::Point2f findCorner(const cv::Mat &gray_img,
                            const Light &light,
                            const SymmetryAxis &axis,
                            std::string order);

    cv::Point2f getBarycenter(const cv::Mat &gray, const cv::Point center, int radius);

    bool debug_;

};

}
#endif  // ARMOR_DETECTOR_LIGHT_CORNER_CORRECTOR_HPP_
