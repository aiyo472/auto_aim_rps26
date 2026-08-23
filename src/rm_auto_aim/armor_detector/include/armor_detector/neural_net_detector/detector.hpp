#ifndef NEURAL_NET_DETECTOP__DETECTOR_HPP_
#define NEURAL_NET_DETECTOP__DETECTOR_HPP_ 

// C++ standard library
#include <memory>
#include <string>
#include <vector>

// Third-party
#include <opencv2/opencv.hpp>

// Project
#include "armor_detector/armor.hpp"
#include "armor_detector/neural_net_detector/common.h"
#include "armor_detector/neural_net_detector/cpuinfer.h"
#include "armor_detector/neural_net_detector/infer.h"
#include "armor_detector/traditional_detector/detector.hpp"
#ifdef USE_OPENVINO
 // OpenVINO 推理类
#else
    // TensorRT 推理类
#endif



namespace rps::auto_aim {
    class NeuralNetDetector { 
    public:
        struct ArmorParams {
            double min_light_ratio;//两个灯条长度比值的最小值
            double max_angle; //灯条中心连线与水平线的最大
            double max_angle_diff; // 最大灯条角度差(角度制)
            double max_light_center_offset; // 最大灯条中心偏移量
            double min_width_length_radio; // 装甲板最小宽长比
        }; 
        #ifdef USE_OPENVINO
        NeuralNetDetector(const std::string &model_xml_path,  // .xml 路径（OpenVINO用）
                    const std::string &model_bin_path,  // .bin 路径（OpenVINO用）
                    const double &confidence_threshold, 
                    const double &nms_threshold,
                    const ArmorParams &net_armor_params,
                    const ArmorParams &traditional_armor_params);
        #else
        NeuralNetDetector(const std::string &model_path,     // .trt 路径（TensorRT用）
                    const double &confidence_threshold, 
                    const double &nms_threshold,
                    const ArmorParams &net_armor_params,
                    const ArmorParams &traditional_armor_params);
        #endif           
        bool is_initialized = false; 
        bool init();
        std::vector<Armor> detect(const cv::Mat &input,bool use_tradition_correct_);
        void tradition_correct(const detection &detection,Armor &armor,const cv::Mat & input);//用传统矫正网络角点
        std::unique_ptr<TraditionalDetector> a_traditional_detector_;
        std::unique_ptr<TraditionalDetector> initTraditionalDetector();
        cv::Mat resize_roi(const detection &detection,const cv::Mat & input,cv::Rect &rect);//裁剪roi
        std::vector<Light> find_nearest_lights(std::vector<Light> &lights,std::vector<std::pair<float, float>> keypoints,cv::Rect &rect);
        std::vector<Light> transform_light_to_image_coordinate(std::vector<Light> &lights,cv::Rect &rect);

        bool isArmorValid(const Armor &armor,bool is_tradition);
        
        void drawResults(cv::Mat &img);
        std::string detectorTypeToString(DetectorType type);

        #ifdef USE_OPENVINO
        ModelContext ctx;
        #else
        Infer::TRTinfer infer;
        #endif
        ArmorParams net_armor_params;
        ArmorParams traditional_armor_params;
        ArmorColor detect_color;

        //debug_msg
        auto_aim_interfaces::msg::DebugLights debug_lights;
        auto_aim_interfaces::msg::DebugArmors debug_armors;
        auto_aim_interfaces::msg::DebugArmor armor_data;
        auto_aim_interfaces::msg::DebugLight light_data;

    private:
        void resetArmorFourPoints(const cv::Mat& src, Armor& armor, double radius);
        bool isFourPointsInImage(const cv::Mat& src, 
                                const std::vector<std::pair<float, float>>& points);//判断装甲板四点是否在图片中
        #ifdef USE_OPENVINO
        std::string model_xml_;
        std::string model_bin_;
        #else
        std::string model_path_;
        #endif
        double confidence_threshold_;
        double nms_threshold_;
        std::vector<Armor> armors_;
        std::vector<Light> traditional_lights_;

    };

}

#endif // NEURAL_NET_DETECTOP__DETECTOR_HPP_