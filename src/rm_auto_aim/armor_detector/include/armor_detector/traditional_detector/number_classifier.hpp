// Copyright 2022 Chen Jun

#ifndef ARMOR_DETECTOR__NUMBER_CLASSIFIER_HPP_
#define ARMOR_DETECTOR__NUMBER_CLASSIFIER_HPP_

// C++ standard library
#include <string>
#include <vector>

// Third-party
#include <opencv2/opencv.hpp>

// Project
#include "armor_detector/armor.hpp"

namespace rps::auto_aim {
enum MODE {
    SENTRY_MODE,
    INFANTRY_MODE,
    HERO_MODE
};

class NumberClassifier {
public:
    NumberClassifier(
            const std::string &model_path, const std::string &label_path, const double threshold,
            const std::vector <std::string> &ignore_classes = {});

    void extractNumbers(const cv::Mat &src, Armor &armor);

    void classify(Armor &armor);

    void eraseArmor(std::vector <Armor> &armors);

    bool typeNotMatch(Armor &armor);

    double threshold;

    // int outpost_blood;
    // int enemies_blood_0;
    // int enemies_blood_1;
    // int enemies_blood_2;
    // int enemies_blood_3;
    // int enemies_blood_4;
    // int enemies_blood_5;
    int game_progress;
    int game_type;
    int enemy_invincible[7] = {0,0,0,0,0,0,0};
    uint8_t enemy_status;

    int shoot_mode;//默认0为保持自瞄模式，1为打符模式，2为打前哨站
    bool only_outpost = false;// 仅保留前哨站目标

    std::string writePath, name;
    int count, number;
    int program_mode;
    
private:
    cv::dnn::Net net_;
    std::vector <std::string> class_names_;
    std::vector <std::string> ignore_classes_;
};
}  // namespace rps::auto_aim

#endif  // ARMOR_DETECTOR__NUMBER_CLASSIFIER_HPP_
