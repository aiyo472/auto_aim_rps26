// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef TRADITIONAL_DETECTOR__DETECTOR_HPP_
#define TRADITIONAL_DETECTOR__DETECTOR_HPP_

// C++ standard library
#include <algorithm>
#include <cmath>
#include <execution>
#include <memory>
#include <string>
#include <vector>

// Third-party
#include <opencv2/core.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>

// Project
#include "armor_detector/armor.hpp"
#include "armor_detector/traditional_detector/light_corner_corrector.hpp"
#include "armor_detector/traditional_detector/number_classifier.hpp"
#include "auto_aim_interfaces/msg/debug_armor.hpp"
#include "auto_aim_interfaces/msg/debug_armors.hpp"
#include "auto_aim_interfaces/msg/debug_light.hpp"
#include "auto_aim_interfaces/msg/debug_lights.hpp"

namespace rps::auto_aim {
    
class TraditionalDetector {
public:
    struct LightParams {
        // width / height
        double min_ratio;
        double max_ratio;
        // vertical angle
        double max_angle;
        double min_fill_ratio;//最小填充比例(未使用)
        int color_diff_thresh;
    };

    struct ArmorParams {
        double min_light_ratio;
        // light pairs distance
        double min_small_center_distance;
        double max_small_center_distance;
        double min_large_center_distance;
        double max_large_center_distance;
        double max_tilt_angle;
        double min_ratio_area; // 最小面积比值
        double max_angle_diff; // 最大灯条角度差(角度制)
        double max_light_center_offset; // 最大灯条中心偏移量
        // horizontal angle
        double max_angle;
    };

    TraditionalDetector(const int &bin_thres, const LightParams &l, const ArmorParams &a);

    std::vector <Armor> detect(const cv::Mat &input);

    cv::Mat preprocessImage(const cv::Mat &input);

    std::vector <Light> findLights(const cv::Mat &rgb_img, const cv::Mat &binary_img);

    std::vector <Armor> matchLights(const std::vector <Light> &lights);

    // For debug usage
    cv::Mat getAllNumbersImage();
    void drawResults(cv::Mat &img);

    int binary_thres;
    cv::Mat gray_img;
    ArmorColor detect_color;
    LightParams l;
    ArmorParams a;

    std::unique_ptr <NumberClassifier> classifier;
    std::unique_ptr <LightCornerCorrector> corner_corrector;

    // Debug msgs
    cv::Mat binary_img;
    auto_aim_interfaces::msg::DebugLights debug_lights;
    auto_aim_interfaces::msg::DebugArmors debug_armors;
    auto_aim_interfaces::msg::DebugArmor armor_data;
    auto_aim_interfaces::msg::DebugLight light_data;

    ArmorType isArmor(const Light &light_1, const Light &light_2);


private:
    bool isLight(const Light &possible_light);

    bool containLight(const int i, const int j, const std::vector <Light> &lights);

    // cv::Mat smoothLight(const cv::Mat & rgb_img, const cv::RotatedRect & r_rect);
    std::vector <Light> lights_;
    std::vector <Armor> armors_;
};

}  // namespace rps::auto_aim

#endif  // TRADITIONAL_DETECTOR__DETECTOR_HPP_
