#ifndef CPUINFER_H
#define CPUINFER_H
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include "common.h"
#ifdef USE_OPENVINO
#include <openvino/openvino.hpp>
using namespace cv;

// 模型上下文结构体，用于管理模型资源
struct ModelContext {
    ov::Core core;
    ov::preprocess::PrePostProcessor *ppp;
    std::shared_ptr<ov::Model> model;
    ov::CompiledModel compiled_model;
    ov::Shape input_shape;
    int input_h;
    int input_w;
    bool initialized = false;
};

/**
 * @brief 初始化模型
 * @param ctx 模型上下文引用
 * @param xml_path 模型XML文件路径
 * @param bin_path 模型BIN文件路径
 * @param device_name 推理设备名称（如"CPU"、"GPU"）
 * @return 初始化成功返回true，失败返回false
 */
bool initialize_model(ModelContext& ctx,
                     const std::string& xml_path,
                     const std::string& bin_path,
                     const std::string& device_name = "CPU");

/**
 * @brief YOLOv8-Pose推理函数
 * @param ctx 模型上下文
 * @param image 输入图像
 * @param score_threshold 置信度阈值
 * @param nms_threshold NMS阈值
 * @return 检测结果结构体向量
 */
std::vector<detection> detect_pose(ModelContext& ctx,
                                  const cv::Mat& image,
                                  float score_threshold = 0.25f,
                                  float nms_threshold = 0.5f);

/**
 * @brief 可视化检测结果
 * @param image 输入图像（会被修改）
 * @param detections 检测结果
 */
void visualize_results(cv::Mat& image, const std::vector<detection>& detections);

#endif
#endif // CPUINFER_H
