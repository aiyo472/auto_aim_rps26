// Copyright (c) 2022 ChenJun
// Licensed under the MIT License.

#include "armor_detector/traditional_detector/detector.hpp"

namespace rps::auto_aim {
    TraditionalDetector::TraditionalDetector(
            const int &bin_thres, const LightParams &l, const ArmorParams &a)
            : binary_thres(bin_thres), l(l), a(a) {
        // std::cout<< "TraditionalDetector::TraditionalDetector()" << std::endl;
    }

    std::vector <Armor> TraditionalDetector::detect(const cv::Mat &input) {
        binary_img = preprocessImage(input);
        lights_ = findLights(input, binary_img);
        armors_ = matchLights(lights_);
        // if(!armors_.empty())
        // {
            // std::cout<<"识别装甲板"<<armors_.size()<<std::endl;
        // }

        if (!armors_.empty() && classifier != nullptr) {
            // Parallel processing
            for (auto &armor: armors_) {
                if (armor.type == ArmorType::BOTH) {
                    // std::cout<<"BOTH"<<std::endl;
                    // std::cout<<"BOTH"<<std::endl;
                    armor.type = ArmorType::SMALL;
                    classifier->extractNumbers(input, armor);
                    classifier->classify(armor);
                    if (!classifier->typeNotMatch(armor)) {
                        // std::cout<<"SMALL"<<std::endl;
                        // std::cout<<armor.type<<std::endl;
                        continue;
                    }
                    armor.type = ArmorType::LARGE;
                    // std::cout<<"LARGE"<<std::endl;
                    std::cout << armor.type << std::endl;
                    classifier->extractNumbers(input, armor);
                    classifier->classify(armor);
                } else {
                    // std::cout<<"正常"<<std::endl;
                    classifier->extractNumbers(input, armor);
                    classifier->classify(armor);
                }
            }
            classifier->eraseArmor(armors_);
            // std::cout<<"识别装甲板"<<armors_.size()<<std::endl;

            if (corner_corrector != nullptr) {
                for (auto armor : armors_) {
                    // std::cout<<"11111111111111111111111"<<std::endl;
                    // corner_corrector->correctCorners(armor, gray_img);
                    // std::cout<<"纠正前"<<armor.left_light.top<<std::endl;
                    armor.left_light = corner_corrector->findLightBarycenter(armor.left_light, gray_img);
                    armor.right_light = corner_corrector->findLightBarycenter(armor.right_light, gray_img);
                    cv::circle(input, armor.left_light.top, 3, cv::Scalar(0, 255, 0), -1);
                    cv::circle(input, armor.left_light.bottom, 3, cv::Scalar(0, 255, 255), -1);
                    cv::line(input, armor.left_light.top, armor.left_light.bottom, cv::Scalar(255, 0, 255), 1);
                    // std::cout<<"纠正后"<<armor.left_light.top<<std::endl;
                    // armor.left_light.center = std::accumulate(armor.left_light.contour.begin(),
                    //                                           armor.left_light.contour.end(),
                    //                                           cv::Point2f(0, 0),
                    //                                           [n = static_cast<float>(armor.left_light.contour.size())](const cv::Point2f &a, const cv::Point &b) {
                    //                                             return a + cv::Point2f(b.x, b.y) / n;
                    //                                           });
                    // armor.right_light.center = std::accumulate(armor.right_light.contour.begin(),
                    //                                           armor.right_light.contour.end(),
                    //                                           cv::Point2f(0, 0),
                    //                                           [n = static_cast<float>(armor.right_light.contour.size())](const cv::Point2f &a, const cv::Point &b) {
                    //                                             return a + cv::Point2f(b.x, b.y) / n;
                    //                                           });
                }
            }

        }
        return armors_;
    }

    cv::Mat TraditionalDetector::preprocessImage(const cv::Mat &rgb_img) {
        //TODO：对灯条进行高斯模糊处理
        cv::cvtColor(rgb_img, gray_img, cv::COLOR_RGB2GRAY);

        cv::Mat binary_img;
        // cv::GaussianBlur(gray_img,gray_img,cv::Size(3,3),0,0);
        cv::threshold(gray_img, binary_img, binary_thres, 255, cv::THRESH_BINARY);

        return binary_img;
    }

    std::vector <Light> TraditionalDetector::findLights(const cv::Mat &rgb_img, const cv::Mat &binary_img) {
        using std::vector;
        vector <vector<cv::Point>> contours;
        vector <cv::Vec4i> hierarchy;
        cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        vector <Light> lights;
        this->debug_lights.data.clear();

        for (const auto &contour: contours) {
            if (contour.size() < 8) continue;

            auto r_rect = cv::minAreaRect(contour);
            auto light = Light(r_rect);
            // light.contour = contour;//用作后面装甲板修正中心点
            if (isLight(light)) {
                int sum_r = 0, sum_b = 0;
                for (const auto &point: contour) {
                    sum_r += rgb_img.at<cv::Vec3b>(point.y, point.x)[0];
                    sum_b += rgb_img.at<cv::Vec3b>(point.y, point.x)[2];
                }
                if (std::abs(sum_r - sum_b) / static_cast<int>(contour.size()) >
                    l.color_diff_thresh) {
                    light.color = sum_r > sum_b ? ArmorColor::RED : ArmorColor::BLUE;
                }
                light.min_rect_area = r_rect.size.width * r_rect.size.height;
                light.contour = contour;
                lights.emplace_back(light);
            }
        }
        std::sort(lights.begin(), lights.end(), [](const Light &l1, const Light &l2) {
            return l1.center.x < l2.center.x;
        });


        return lights;
    }

    bool TraditionalDetector::isLight(const Light &light) {
        // The ratio of light (short side / long side)
        // 1.灯条宽长比
        float ratio = light.width / light.length;
        bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;
        // 2.灯条倾斜角度
        bool angle_ok = light.tilt_angle < l.max_angle;

        bool is_light = ratio_ok && angle_ok;

        // Fill in debug information
        light_data.center_x = light.center.x;
        light_data.ratio = ratio;
        light_data.angle = light.tilt_angle;
        light_data.is_light = is_light;
        this->debug_lights.data.emplace_back(light_data);

        return is_light;
    }

    std::vector <Armor> TraditionalDetector::matchLights(const std::vector <Light> &lights) {
        std::vector <Armor> armors;
        this->debug_armors.data.clear();
        // std::cout<<"detect_color: "<<detect_color<<std::endl;
        // Loop all the pairing of lights
        for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
            if (light_1->color != detect_color) continue;
            double max_inter_width = light_1->length * a.max_large_center_distance;//另一个灯条中心的最远距离
            for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
                if (light_2->color != detect_color) continue;
                if (containLight(light_1 - lights.begin(), light_2 - lights.begin(), lights)) {
                    continue;
                }
                if ((light_2->center.x - light_1->center.x) > max_inter_width)
                    break;//灯条按x从小到大排布（即从左往右排布），如果某个灯条超出最大匹配距离，那么后面灯条就不用考虑
                auto type = isArmor(*light_1, *light_2);

                if (type != ArmorType::INVALID) {
                    // 不是装甲板不会添加到armors中
                    // std::cout<<"type: "<<type<<std::endl;
                    auto armor = Armor(*light_1, *light_2);
                    armor.type = type;
                    armors.emplace_back(armor);
                }
                else{
                    // std::cout<<"不是装甲板"<<std::endl;
                }
            }
        }

        return armors;
    }

// Check if there is another light in the boundingRect formed by the 2 lights
    bool TraditionalDetector::containLight(const int i, const int j, const std::vector <Light> &lights) {
        const Light &light_1 = lights.at(i), light_2 = lights.at(j);
        auto points = std::vector < cv::Point2f > {light_1.top, light_1.bottom, light_2.top, light_2.bottom};
        auto bounding_rect = cv::boundingRect(points);
        double avg_length = (light_1.length + light_2.length) / 2.0;
        double avg_width = (light_1.width + light_2.width) / 2.0;
        // Only check lights in between
        for (int k = i + 1; k < j; k++) {
            const Light &test_light = lights.at(k);

            // 防止数字干扰
            if (test_light.width > 2 * avg_width) {
                continue;
            }
            // 防止红点准星或弹丸干扰
            if (test_light.length < 0.5 * avg_length) {
                continue;
            }

            if (bounding_rect.contains(test_light.top) || bounding_rect.contains(test_light.bottom) ||
                bounding_rect.contains(test_light.center)) {
                return true;
            }
        }
        return false;
    }

    ArmorType TraditionalDetector::isArmor(const Light &light_1, const Light &light_2) {
        // Ratio of the length of 2 lights (short side / long side)
        // 1.灯条长度比（短边/长边）
        float light_length_ratio = light_1.length < light_2.length ? light_1.length / light_2.length
                                                                   : light_2.length / light_1.length;
        bool light_ratio_ok = light_length_ratio > a.min_light_ratio;

        // Distance between the center of 2 lights (unit : light length)
        // 2.装甲板宽长比小于一定阈值  // 灯条中心间距离（单位：灯条长度）
        float avg_light_length = (light_1.length + light_2.length) / 2;
        float width_length_radio = cv::norm(light_1.center - light_2.center) / avg_light_length;
        bool width_length_radio_ok = (a.min_small_center_distance <= width_length_radio &&
                                      width_length_radio < a.max_small_center_distance) ||
                                     (a.min_large_center_distance <= width_length_radio &&
                                      width_length_radio < a.max_large_center_distance);

        // Angle of light center connection
        // 3.灯条中心连线与水平线的夹角
        cv::Point2f diff = light_1.center - light_2.center;
        float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
        bool angle_ok = angle < a.max_angle;

        // 4.两个灯条最小外接矩形面积的比值，小比大
        double rect_area_ratio =
                light_1.min_rect_area < light_2.min_rect_area ? light_1.min_rect_area / light_2.min_rect_area
                                                              : light_2.min_rect_area / light_1.min_rect_area;
        bool rect_area_ratio_ok = rect_area_ratio > a.min_ratio_area;
        // 5.两个灯条的角度差绝对值
        double angle_diff = std::abs(light_1.tilt_angle - light_2.tilt_angle);
        // std::cout<<"angle_diff:"<<angle_diff<<std::endl;
        // std::cout<<"a.max_angle_diff: "<<a.max_angle_diff<<std::endl;
        // std::cout<<"-----------------------------------------------"<<std::endl;
        bool angle_diff_ok = angle_diff < a.max_angle_diff;
        // 6.两个灯条中心偏移量
        double avg_angle = (light_1.tilt_angle + light_2.tilt_angle) / 2;
        double avg_angle_rad = avg_angle * CV_PI / 180;
        double dx = abs((light_1.top.x + light_1.bottom.x) / 2 - (light_2.top.x + light_2.bottom.x) / 2);
        double dy = abs((light_1.top.y + light_1.bottom.y) / 2 - (light_2.top.y + light_2.bottom.y) / 2);
        double offset = abs(sin(avg_angle_rad) * dx - cos(avg_angle_rad) * dy);
        double avg_len = (light_1.length + light_2.length) / 2;
        double light_center_offset = offset / avg_len;// 归一化偏移量
        bool light_center_offset_ok = light_center_offset < a.max_light_center_offset;

        bool is_armor = light_ratio_ok && width_length_radio_ok && angle_ok && rect_area_ratio_ok && angle_diff_ok &&
                        light_center_offset_ok;
        // if(is_armor){
        //     // std::cout<<"符合装甲板条件"<<std::endl;
        // }

        // Judge armor type
        // 判断装甲板类型：1.在小装甲板范围内&不在大装甲板范围内，认为是小装甲板
        //              2.不在小装甲板范围内&在大装甲板范围内，认为是打装甲板
        //              3.在小装甲板范围内&&在大装甲板范围内，弄成一大一小两个装甲板，分别丢进数字识别器
        ArmorType type;
        if (is_armor) {
            // std::cout<<"center_distance: "<<center_distance<<std::endl;
            // std::cout<<"max_small_center_distance: "<<a.max_small_center_distance<<std::endl;
            // std::cout<<"min_large_center_distance: "<<a.min_large_center_distance<<std::endl;
            if (width_length_radio > a.max_small_center_distance) {
                type = ArmorType::LARGE;
                // std::cout<<"LARGE"<<std::endl;
            } else if (width_length_radio < a.min_large_center_distance) {
                type = ArmorType::SMALL;
                // std::cout<<"SMALL"<<std::endl;
            } else {
                type = ArmorType::BOTH;
            }
        } else {
            type = ArmorType::INVALID;
        }
        // std::cout<<"light_ratio_ok: "<<light_ratio_ok<<std::endl;
        // std::cout<<"center_distance_ok: "<<center_distance_ok<<std::endl;
        // std::cout<<"angle_ok: "<<angle_ok<<std::endl;
        // std::cout<<"rect_area_ratio_ok: "<<rect_area_ratio_ok<<std::endl;
        // std::cout<<"angle_diff_ok: "<<angle_diff_ok<<std::endl;


        // Fill in debug information
        // armor_data.type = ARMOR_TYPE_STR[static_cast<int>(type)];//会报错
        armor_data.center_x = (light_1.center.x + light_2.center.x) / 2;
        armor_data.light_ratio = light_length_ratio;
        armor_data.light_ratio_ok = light_ratio_ok;
        armor_data.width_length_radio = width_length_radio;
        armor_data.width_length_radio_ok = width_length_radio_ok;
        armor_data.angle = angle;
        armor_data.angle_ok = angle_ok;
        armor_data.light_angle_1 = light_1.tilt_angle;
        armor_data.light_angle_2 = light_2.tilt_angle;
        armor_data.angle_diff = angle_diff;
        armor_data.rect_area_ratio = rect_area_ratio;
        armor_data.angle_diff = angle_diff;
        armor_data.angle_diff_ok = angle_diff_ok;
        armor_data.light_center_offset = light_center_offset;
        armor_data.is_armor = is_armor;
        this->debug_armors.data.emplace_back(armor_data);

        return type;
    }

//拼拼图
    cv::Mat TraditionalDetector::getAllNumbersImage() {
        if (armors_.empty()) {
            return cv::Mat(cv::Size(20, 28), CV_8UC1);
        } else {
            std::vector <cv::Mat> number_imgs;
            number_imgs.reserve(armors_.size());
            for (auto &armor: armors_) {
                number_imgs.emplace_back(armor.number_img);
            }
            cv::Mat all_num_img;
            cv::vconcat(number_imgs, all_num_img);
            return all_num_img;
        }
    }


    void TraditionalDetector::drawResults(cv::Mat &img) {
        // Draw surviving armors in green
        for (const auto &armor: armors_) {
            cv::line(img, armor.left_light.top, armor.right_light.bottom, cv::Scalar(0, 255, 0), 2);
            cv::line(img, armor.left_light.bottom, armor.right_light.top, cv::Scalar(0, 255, 0), 2);
        }
        // Draw Lights
        for (const auto &light: lights_) {
            auto line_color = light.color == ArmorColor::RED ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
            cv::line(img, light.top, light.bottom, line_color, 1);
            cv::circle(img, light.top, 3, cv::Scalar(255, 255, 255), 1);
            cv::circle(img, light.bottom, 3, cv::Scalar(255, 255, 255), 1);
        }
        // Show numbers and confidence
        for (const auto &armor: armors_) {
            cv::putText(
                    img, armor.classfication_result, cv::Point(armor.left_light.top.x, armor.left_light.top.y - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4,
                    cv::Scalar(0, 255, 255), 1);
        }
    }

}  // namespace rps::auto_aim
