// Copyright (c) 2026 RPSvision WangXi
#include "armor_detector/neural_net_detector/common.h"

// 全局变量定义
std::vector<std::string> aimname = {
    "gb", "1b", "2b", "3b", "4b", "ob", "Bb", 
    "gr", "1r", "2r", "3r", "4r", "or", "Br", 
    "gn", "1n", "2n", "3n", "4n", "on", "Bn"
};

void draw(std::vector<cv::Mat> frames, std::vector<detection> result, std::string fps) {
    for (int j = 0; j < int(result.size()); ++j) {
        std::string text = aimname[result[j].classid] + " | " + std::to_string(result[j].confidence);
        cv::putText(frames[0], text, cv::Point(result[j].x1, result[j].y1 - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
        std::vector<cv::Point> pts;
        for (size_t t = 0; t < result[j].keypoints.size(); t++) {
            float x = result[j].keypoints[t].first;
            float y = result[j].keypoints[t].second;
            pts.push_back(cv::Point(static_cast<int>(std::round(x)), static_cast<int>(std::round(y))));
        }
        cv::polylines(frames[0], pts, true, cv::Scalar(0, 255, 0), 1, cv::LINE_AA, 0);
    }
    cv::putText(frames[0], fps, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 1, {0, 255, 0});
}
