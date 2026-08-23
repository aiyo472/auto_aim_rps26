#ifndef __INFERENCE_H
#define __INFERENCE_H
#include <vector>
#ifndef USE_OPENVINO
#include <opencv2/opencv.hpp>
#include <fstream>
#include <iostream>
#include <sstream>
#include <numeric>
#include <chrono>
#include <vector>
#include <thread>
#include "NvInfer.h"
#include "cuda_runtime_api.h"
#include "cuda_runtime.h"
#include "preprocess.h"
#include "postprocess.h"
#include "common.h"
using namespace nvinfer1;

class TRTLogger : public nvinfer1::ILogger {
    public:
       explicit TRTLogger(nvinfer1::ILogger::Severity severity = nvinfer1::ILogger::Severity::kWARNING) : severity_(severity){}
       void log(nvinfer1::ILogger::Severity severity, const char *msg) noexcept override
       {
          if (severity <= severity_)
          {
              std::cerr << msg << std::endl;
          }
       }
       nvinfer1::ILogger::Severity severity_;
};

namespace Infer {

     class TRTinfer {
         private:
           const char *input_name = "images";
           const char *output_name = "output0";
           int max_objects = MAX_OBJECTS;
           int num_classes = NUM_CLASSES;
           int batch_size = 1;
           int num_point = NUM_POINT;
           bool _is_inited = false;

           TRTLogger glogger;
           IRuntime *runtime;
           ICudaEngine *engine;
           IExecutionContext *context;
           void *buffers[2];
           int input_index = -1;
           int output_index = -1;
           int input_size = 0;
           int output_size = 0;
           Dims input_dims;
           Dims output_dims;
           uint8_t *img_host = nullptr;
           uint8_t *img_device = nullptr;
           float *output;
           float *parray;
           float *host_parray;

         private:
           void nms(std::vector<detection> &res, std::vector<detection> &input_boxes, const float nms_threshold);
           void decode(std::vector<detection>& res, cv::Mat& frame, float* pdata, const float confidence_threshold);
           void postprocess(std::vector<std::vector<detection>>& batch_res, std::vector<cv::Mat>& frames, const float confidence_threshold, const float nms_threshold);

         public:
           std::vector<detection> parseDetections(const std::vector<float>& host_parray, int max_objects, cv::Mat& frame);
           std::vector<detection> inference(cv::Mat img, float confidence_threshold, float nms_threshold);
           void initmodule(const std::string engine_path);
           void unInitModule();
           void quickSortByConfidence(std::vector<detection>& detections, int left, int right);
           int partition(std::vector<detection>& detections, int left, int right);
           void calmean(std::vector<detection> &res);
        };
}
#endif
#endif // __INFERENCE_H
