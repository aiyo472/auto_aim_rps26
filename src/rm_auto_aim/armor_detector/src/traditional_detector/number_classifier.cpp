// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#include "armor_detector/traditional_detector/number_classifier.hpp"

// C++ standard library
#include <fstream>

namespace rps::auto_aim {
    NumberClassifier::NumberClassifier(
            const std::string &model_path, const std::string &label_path, const double thre,
            const std::vector <std::string> &ignore_classes)
            : threshold(thre), ignore_classes_(ignore_classes) {
                // std::cout << model_path << std::endl;
        // std::cout<<"mamshengde"<<std::endl;
        net_ = cv::dnn::readNetFromONNX(model_path);
        
        std::ifstream label_file(label_path);
        std::string line;
        count = 0;
        writePath = "/rm_vision/number_img/";
        number = 422;
        while (std::getline(label_file, line)) {
            class_names_.push_back(line);
        }
    }

    void NumberClassifier::extractNumbers(const cv::Mat &src, Armor &armor) {
        count += 1;
        // Light length in image
        const int light_length = 12;
        // Image size after warp
        const int warp_height = 28;
        const int small_armor_width = 32;
        const int large_armor_width = 54;
        // Number ROI size
        const cv::Size roi_size(20, 28);

        // Warp perspective transform
        cv::Point2f lights_vertices[4] = {
                armor.left_light.bottom, armor.left_light.top, armor.right_light.top,
                armor.right_light.bottom};

        const int top_light_y = (warp_height - light_length) / 2 - 1;
        const int bottom_light_y = top_light_y + light_length;
        const int warp_width = armor.type == ArmorType::SMALL ? small_armor_width : large_armor_width;
        cv::Point2f target_vertices[4] = {
                cv::Point(0, bottom_light_y),
                cv::Point(0, top_light_y),
                cv::Point(warp_width - 1, top_light_y),
                cv::Point(warp_width - 1, bottom_light_y),
        };
        cv::Mat number_image;
        auto rotation_matrix = cv::getPerspectiveTransform(lights_vertices, target_vertices);
        cv::warpPerspective(src, number_image, rotation_matrix, cv::Size(warp_width, warp_height));

        // Get ROI
        number_image =
                number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));


        // Binarize
        cv::cvtColor(number_image, number_image, cv::COLOR_RGB2GRAY);
        cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

        armor.number_img = number_image;

    }

//     void NumberClassifier::classify(Armor &armor) {
//         // count++;

//         cv::Mat image = armor.number_img.clone();

//         // Normalize
//         image = image / 255.0;

//         // Create blob from image
//         cv::Mat blob;
//         // TODO：cv::dnn::blobFromImages(target_imagses);
//         cv::dnn::blobFromImage(image, blob);

//         // Set the input blob for the neural network
//         net_.setInput(blob);
//         // Forward pass the image blob through the model
//         cv::Mat outputs = net_.forward();


//         // Do softmax
//         float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
//         cv::Mat softmax_prob;
//         cv::exp(outputs - max_prob, softmax_prob);
//         float sum = static_cast<float>(cv::sum(softmax_prob)[0]);
//         softmax_prob /= sum;

//         double confidence;
//         cv::Point class_id_point;
//         minMaxLoc(softmax_prob.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
//         int label_id = class_id_point.x;

//         armor.confidence = confidence;
//         armor.number = class_names_[label_id];
//         if(label_id < 0 || label_id >= class_names_.size())
//         {
//             std::cout << "Error: Invalid label ID" << std::endl;
//         }

//         std::stringstream result_ss;
//         result_ss << armor.number << ": " << std::fixed << std::setprecision(1)
//                   << armor.confidence * 100.0 << "%";
//         armor.classfication_result = result_ss.str();


// //   for (auto & armor : armors) {
// //     if(count==40){
// //     number+=1;
// //     name = writePath + std::to_string(number)+".jpg";
// //     cv::imwrite(name, armor.number_raw);
// //     count = 0;
// //     }
// // }

//     }
    void NumberClassifier::classify(Armor &armor) {
        count++;

        if (armor.number_img.empty()) {
            armor.confidence = 0.0;
            armor.number = "negative";
            return;
        }

        cv::Mat image = armor.number_img.clone();
        cv::resize(image, image, cv::Size(28, 28));
        // Normalize
        image = image / 255.0;

        // Create blob from image
        cv::Mat blob;
        // TODO：cv::dnn::blobFromImages(target_imagses);
        // cv::dnn::blobFromImage(image, blob);
        cv::dnn::blobFromImage(
            image,          // 输入单通道灰度图
            blob,           // 输出blob
            1.0f,           // 缩放系数
            cv::Size(28,28),// 模型输入尺寸
            cv::Scalar(),   // 无均值减法
            false,          // 不交换RB通道
            false,          // 保持单通道
            CV_32F          // 浮点型
        );
        // Set the input blob for the neural network
        net_.setInput(blob);
        // Forward pass the image blob through the model
        cv::Mat outputs = net_.forward();

        // Do softmax
        // float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
        // cv::Mat softmax_prob;
        // cv::exp(outputs - max_prob, softmax_prob);
        // float sum = static_cast<float>(cv::sum(softmax_prob)[0]);
        // softmax_prob /= sum;

        double confidence;
        cv::Point class_id_point;
        minMaxLoc(outputs.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
        int label_id = class_id_point.x;

        armor.confidence = confidence;
        armor.number = class_names_[label_id];
        if(label_id < 0 || label_id >= class_names_.size())
        {
            std::cout << "Error: Invalid label ID" << std::endl;
        }

        std::stringstream result_ss;
        result_ss << armor.number << ": " << std::fixed << std::setprecision(1)
                  << armor.confidence * 100.0 << "%";
        armor.classfication_result = result_ss.str();
        // if (!fs::exists(writePath)) {
        //     fs::create_directories(writePath);
        //     std::cout << "创建保存路径成功: " << writePath << std::endl;
        // }

        // for (auto & armor : armors) {
        // if(count==10){
        // number+=1;
        // std::string save_dir = writePath + "/" + armor.number + "/";
        // if (!fs::exists(save_dir)) {
        //     fs::create_directories(save_dir);
        //     std::cout << "创建保存路径成功: " << save_dir << std::endl;
        // }
        // name = save_dir + std::to_string(number)+".jpg";
        // cv::imwrite(name, armor.number_img);
        // count = 0;
        // }
        // }

    }
//7.26new--for xx
//     void NumberClassifier::classify(Armor &armor)
//   {
//     // for (auto & armor : armors) {
//       cv::Mat image = armor.number_img.clone();  // 20x28, CV_8UC1
//         // std::cout << "image.size(): " << image.size() << std::endl; 
//       // 保持宽高比例：左右补黑边，20x28 -> 28x28
//       if (image.size() != cv::Size(20, 28)) {
//         cv::resize(image, image, cv::Size(20, 28), 0, 0, cv::INTER_NEAREST);
//       }

//     //   cv::copyMakeBorder(
//     //     image, image,
//     //     0, 0,  // top, bottom
//     //     4, 4,  // left, right
//     //     cv::BORDER_CONSTANT,
//     //     cv::Scalar(0));

//       // 与 Python 训练一致：0 -> -1，255 -> 1
//       cv::Mat input;
//       image.convertTo(input, CV_32F, 2.0 / 255.0, -1.0);

//       cv::Mat blob = cv::dnn::blobFromImage(
//         input,
//         1.0,
//         cv::Size(28, 28),
//         cv::Scalar(),
//         false,  // swapRB
//         false,  // crop
//         CV_32F);

//       net_.setInput(blob);
//       cv::Mat logits = net_.forward().reshape(1, 1);

//       // Softmax
//       double max_logit;
//       cv::minMaxLoc(logits, nullptr, &max_logit);

//       cv::Mat probabilities;
//       cv::exp(logits - max_logit, probabilities);
//       probabilities /= cv::sum(probabilities)[0];

//       double confidence;
//       cv::Point class_point;
//       cv::minMaxLoc(
//         probabilities, nullptr, &confidence, nullptr, &class_point);

//       const int label_id = class_point.x;

//       if (
//         label_id < 0 ||
//         label_id >= static_cast<int>(class_names_.size()))
//       {
//         armor.number = "negative";
//         armor.confidence = 0.0;
//       } else {
//         armor.number = class_names_[label_id];
//         armor.confidence = confidence;
//       }

//       std::stringstream result_ss;
//       result_ss << armor.number << ": "
//                 << std::fixed << std::setprecision(1)
//                 << armor.confidence * 100.0 << "%";
//       armor.classfication_result = result_ss.str();
//     // }
//   }

    void NumberClassifier::eraseArmor(std::vector <Armor> &armors) {
/**
   * enemies_blood 0:敌人死了 1:敌人存活 2：敌人复活无敌状态
  */
        armors.erase(
            std::remove_if(
                    armors.begin(), armors.end(),
                    [this](const Armor &armor) {
                        auto type_str = [](ArmorType t) {
                            return t == ArmorType::LARGE ? "LARGE" :
                                   t == ArmorType::SMALL ? "SMALL" : "BOTH";
                        };

                        // 0. 仅保留前哨站目标过滤
                        if (only_outpost && armor.number != "outpost") {
                            // std::cout << "[EraseArmor] rm " << armor.number
                            //           << " | conf=" << armor.confidence
                            //           << " | type=" << type_str(armor.type)
                            //           << " | 原因=仅保留前哨站" << std::endl;
                            return true;
                        }

                        // 1. 哨兵模式-比赛中无敌状态过滤
                        if (program_mode == MODE::SENTRY_MODE) {
                            if (game_progress == 4) { // 比赛中
                                // 根据电控/雷达发来的enemy_status按位提取无敌状态
                                // bit0:1号, bit1:2号, bit2:3号, bit3:4号, bit4:guard, bit5:outpost, bit6:base
                                for (int i = 0; i < 7; i++) {
                                    enemy_invincible[i] = (enemy_status >> i) & 0x01;
                                }

                                const char* names[] = {"1", "2", "3", "4", "guard", "outpost", "base"};
                                // enemy_status 高位置位时额外校验 bit7
                                for (int i = 0; i < 5; i++) {
                                    if (((enemy_status >> i) & 0x01) && ((enemy_status >> 7) & 0x01) && armor.number == names[i]) {
                                        std::cout << "[EraseArmor] rm " << armor.number
                                                //   << " | conf=" << armor.confidence
                                                //   << " | type=" << type_str(armor.type)
                                                  << " | 原因=敌方无敌(enemy_status)" << std::endl;
                                        return true;
                                    }
                                }
                                // outpost & base 不需要 bit7
                                if (((enemy_status >> 5) & 0x01) && armor.number == "outpost") {
                                    std::cout << "[EraseArmor] rm " << armor.number
                                            //   << " | conf=" << armor.confidence
                                            //   << " | type=" << type_str(armor.type)
                                              << " | 原因=前哨站无敌(enemy_status)" << std::endl;
                                    return true;
                                }
                                if (((enemy_status >> 6) & 0x01) && armor.number == "base") {
                                    std::cout << "[EraseArmor] rm " << armor.number
                                            //   << " | conf=" << armor.confidence
                                            //   << " | type=" << type_str(armor.type)
                                              << " | 原因=基地无敌(enemy_status)" << std::endl;
                                    return true;
                                }
                                // 根据决策发来的无敌状态判断是否移除
                                for (int i = 0; i < 7; i++) {
                                    if (enemy_invincible[i] && armor.number == names[i]) {
                                        std::cout << "[EraseArmor] rm " << armor.number
                                                //   << " | conf=" << armor.confidence
                                                //   << " | type=" << type_str(armor.type)
                                                  << " | 原因=敌方无敌(决策)" << std::endl;
                                        return true;
                                    }
                                }
                            }
                        }

                        // 2. 忽略指定类别过滤
                        for (const auto &ignore_class: ignore_classes_) {
                            if (armor.number == ignore_class) {
                                // std::cout << "[EraseArmor] rm " << armor.number
                                //           << " | conf=" << armor.confidence
                                //           << " | type=" << type_str(armor.type)
                                //           << " | 原因=忽略类别(" << ignore_class << ")" << std::endl;
                                return true;
                            }
                        }

                        // 3. 置信度阈值过滤
                        if (armor.confidence < threshold) {
                            // std::cout << "[EraseArmor] rm " << armor.number
                            //           << " | conf=" << armor.confidence
                            //           << " | type=" << type_str(armor.type)
                            //           << " | 原因=置信度不足(conf=" << armor.confidence << " < thr=" << threshold << ")" << std::endl;
                            return true;
                        }

                        // 4. 装甲板类型与编号不匹配过滤
                        bool mismatch_armor_type = false;
                        std::string mismatch_reason;
                        if (armor.type == ArmorType::LARGE) {
                            if (armor.number == "outpost" || armor.number == "2" || armor.number == "3" ||
                                armor.number == "4" || armor.number == "guard" || armor.number == "base") {
                                mismatch_armor_type = true;
                                mismatch_reason = "大型装甲板匹配了小型装甲板编号(" + armor.number + ")";
                            }
                        } else if (armor.type == ArmorType::SMALL) {
                            if (armor.number == "1" ) {
                                mismatch_armor_type = true;
                                mismatch_reason = "小型装甲板匹配了大型装甲板编号(" + armor.number + ")";
                            }
                        }

                        if (mismatch_armor_type) {
                            // std::cout << "[EraseArmor] rm " << armor.number
                            //           << " | conf=" << armor.confidence
                            //           << " | type=" << type_str(armor.type)
                            //           << " | 原因=" << mismatch_reason << std::endl;
                            return true;
                        }

                        // 所有过滤条件都不满足，保留装甲板
                        return false;
                    }),
            armors.end());

}


    bool NumberClassifier::typeNotMatch(Armor &armor) {
        bool mismatch_armor_type = false;
        if (armor.type == ArmorType::LARGE) {
            mismatch_armor_type =
                    armor.number == "outpost" || armor.number == "2" || armor.number == "3" || armor.number == "4" ||
                    armor.number == "guard" || armor.number == "base";
        } else if (armor.type == ArmorType::SMALL) {
            mismatch_armor_type = armor.number == "1" ;
        }
        return mismatch_armor_type;
    }
}  // namespace rps::auto_aim
