#ifndef COMMON_H
#define COMMON_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

#define MAX_OBJECTS 50
#define NUM_CLASSES 21
#define NUM_POINT 4

static constexpr float MIN_IOU = 0.9;
static constexpr float MIN_CONFIDENCE_DIFF = 0.15;

// 结构体完整定义（供多文件使用）
struct detection {
    int classid;
    float confidence;
    float x1;
    float y1;
    float x2;
    float y2;
    std::vector<std::pair<float, float>> keypoints;

    cv::Rect_<float> rect() const {
        if (keypoints.size() < 4) {
            return cv::Rect_<float>();
        }
        float xmin = std::min({keypoints[0].first, keypoints[1].first, keypoints[2].first, keypoints[3].first});
        float ymin = std::min({keypoints[0].second, keypoints[1].second, keypoints[2].second, keypoints[3].second});
        float xmax = std::max({keypoints[0].first, keypoints[1].first, keypoints[2].first, keypoints[3].first});
        float ymax = std::max({keypoints[0].second, keypoints[1].second, keypoints[2].second, keypoints[3].second});
        return cv::Rect_<float>(xmin, ymin, xmax - xmin, ymax - ymin);
    }

    float area() const {
        cv::Rect_<float> r = rect();
        return r.width * r.height;
    }
};

// 全局变量声明
extern std::vector<std::string> aimname;

// draw 函数声明
void draw(std::vector<cv::Mat> frames, std::vector<detection> result, std::string fps);

#endif  // COMMON_H
