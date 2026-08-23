// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__ARMOR_HPP_
#define ARMOR_DETECTOR__ARMOR_HPP_

// C++ standard library
#include <algorithm>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <vector>

// Third-party
#include <opencv2/core.hpp>

// Project
#include "armor_detector/neural_net_detector/common.h"
#include "rm_utils/common.hpp"


namespace rps::auto_aim {

// Number of armor types
constexpr int TypeGroupSize = 7;

enum DetectorType {
    TRADITION,
    TRADITION_WITH_NET,
    NET
};

struct Light : public cv::RotatedRect {
    Light() = default;

    explicit Light(cv::RotatedRect box) : cv::RotatedRect(box) {
        cv::Point2f p[4];
        box.points(p);
        //将4个点按y坐标从小到大重新排序
        //图像坐标系(原点位于左上角，x轴水平向右，y竖直向下)
        std::sort(p, p + 4, [](const cv::Point2f &a, const cv::Point2f &b) { return a.y < b.y; });
        top = (p[0] + p[1]) / 2;
        bottom = (p[2] + p[3]) / 2;
        center = (top + bottom) / 2;
        length = cv::norm(top - bottom);
        width = cv::norm(p[0] - p[1]);
        if (width < 2)width = 2;

        axis = top - bottom;
        axis = axis / cv::norm(axis);
        tilt_angle = std::atan2(std::abs(top.x - bottom.x), std::abs(top.y - bottom.y)) / CV_PI * 180;
    }

    explicit Light(const cv::Point2f &l_top, const cv::Point2f &l_bottom) :
            top(l_top),
            bottom(l_bottom) {
        center = (l_top + l_bottom) / 2;
        length = cv::norm(l_top - l_bottom);
        axis = (l_top - l_bottom) / cv::norm(l_top - l_bottom);
        tilt_angle = std::atan2(std::abs(l_top.x - l_bottom.x), std::abs(l_top.y - l_bottom.y)) / CV_PI * 180;
    }

    ArmorColor color = ArmorColor::WHITE;
    cv::Point2f top, bottom, center;
    double length;
    double width = 0.0;
    cv::Point2f axis;
    float tilt_angle = 0.0; // 灯条与竖直方向的夹角(角度制)
    float box_angle = 0.0; // 灯条外接矩形角度
    double min_rect_area = 0.0; // 灯条最小外接矩阵面积
    cv::Point2f rect_center;
    // std::vector<std::vector<cv::Point>> contours;
    std::vector <cv::Point> contour;
};

struct Armor {
    static constexpr const int N_LANDMARKS = 6;
    static constexpr const int N_LANDMARKS_2 = N_LANDMARKS * 2;

    Armor() = default;

    //传统构造函数
    Armor(const Light &l1, const Light &l2) {
        if (l1.center.x < l2.center.x) {
            left_light = l1, right_light = l2;
        } else {
            left_light = l2, right_light = l1;
        }
        center = (left_light.center + right_light.center) / 2;
        // 构造四边形的四个顶点
        std::vector <cv::Point2f> vertices;
        vertices.push_back(l1.top);     // 左灯条顶端点
        vertices.push_back(l1.bottom);  // 左灯条底端点
        vertices.push_back(l2.bottom);  // 右灯条底端点
        vertices.push_back(l2.top);     // 右灯条顶端点

        // 计算四边形面积
        area = cv::contourArea(vertices);
        detector_type = DetectorType::TRADITION;
    }

//网络构造函数
    Armor(detection detection_, ArmorColor color)
            : color(color) {
        auto l1 = Light(cv::Point2f(detection_.keypoints[0].first, detection_.keypoints[0].second),
                        cv::Point2f(detection_.keypoints[1].first, detection_.keypoints[1].second));

        auto l2 = Light(cv::Point2f(detection_.keypoints[3].first, detection_.keypoints[3].second),
                        cv::Point2f(detection_.keypoints[2].first, detection_.keypoints[2].second));
        if (l1.center.x < l2.center.x) {
            left_light = l1, right_light = l2;
        } else {
            left_light = l2, right_light = l1;
        }
        center = (left_light.center + right_light.center) / 2;
        // 构造四边形的四个顶点
        std::vector <cv::Point2f> vertices;
        vertices.push_back(l1.top);     // 左灯条顶端点
        vertices.push_back(l1.bottom);  // 左灯条底端点
        vertices.push_back(l2.bottom);  // 右灯条底端点
        vertices.push_back(l2.top);     // 右灯条顶端点

        // 计算四边形面积
        area = cv::contourArea(vertices);

        type = (static_cast<int>(detection_.classid % TypeGroupSize) == 1 ||
                (static_cast<int>(detection_.classid % TypeGroupSize) == 6)) ? ArmorType::LARGE : ArmorType::SMALL;
        number = net_class_names_.at(detection_.classid % TypeGroupSize);
        confidence = detection_.confidence;
        std::stringstream result_ss;
        result_ss << number << ": " << std::fixed << std::setprecision(1)
                    << confidence * 100.0 << "%";
        classfication_result = result_ss.str();
    }

    // 在物体坐标系中构建点，从左下角开始顺时针顺序进行
    // image points和object points的顺序一致就行，无固定顺序
    template<typename PointType>
    static inline std::vector <PointType> buildObjectPoints(const float &w,
                                                            const float &h)

    noexcept  {
        if (N_LANDMARKS == 4) {
            return {PointType(0, w / 2, -h / 2),//左下
                    PointType(0, w / 2, h / 2),//左上
                    PointType(0, -w / 2, h / 2),//右上
                    PointType(0, -w / 2, -h / 2)};//右下
        } else {
            return {PointType(0, w / 2, -h / 2),//左下
                    PointType(0, w / 2, 0),//左中
                    PointType(0, w / 2, h / 2),//左上
                    PointType(0, -w / 2, h / 2),//右上
                    PointType(0, -w / 2, 0),//右中
                    PointType(0, -w / 2, -h / 2)};//右下
        }
    }

    // left_bottom, left_top, right_top, right_bottom
    //       0          1          2          3
    std::vector <cv::Point2f> landmarks() const {
        if (N_LANDMARKS == 4) {
            return {left_light.bottom, left_light.top, right_light.top, right_light.bottom};
        } else {
            return {left_light.bottom,
                    left_light.center,
                    left_light.top,
                    right_light.top,
                    right_light.center,
                    right_light.bottom};
        }
    }

    // Light pairs part
    Light left_light, right_light;
    cv::Point2f center;

    ArmorType type;
    ArmorColor color;
    DetectorType detector_type;

    // Number part
    cv::Mat number_img;
    std::string number;
    ArmorsNum armors_num;
    float confidence;
    float yaw;
    float area;// armor area
    int priority;
    std::string classfication_result;
    std::map<int, std::string> net_class_names_ = {
            {0, "guard"},
            {1, "1"},
            {2, "2"},
            {3, "3"},
            {4, "4"},
            {5, "outpost"},
            {6, "base"}
    };
};

}  // namespace rps::auto_aim

#endif  // ARMOR_DETECTOR__ARMOR_HPP_
