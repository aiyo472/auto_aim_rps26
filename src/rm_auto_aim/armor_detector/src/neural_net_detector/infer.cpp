// Copyright (c) 2026 RPSvision WangXi
#include "armor_detector/neural_net_detector/infer.h"

// C++ standard library
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>

// Third-party
#include <cuda_runtime.h>
#include <cuda_runtime_api.h>

// Project
#include "armor_detector/neural_net_detector/postprocess.h"
#include "armor_detector/neural_net_detector/preprocess.h"
#define CHECK(status)                                          \
    do                                                         \
    {                                                          \
        auto ret = (status);                                   \
        if (ret != 0)                                          \
        {                                                      \
            std::cerr << "Cuda failure: " << ret << std::endl; \
            abort();                                           \
        }                                                      \
    } while (0)

namespace Infer {

    int TRTinfer::partition(std::vector<detection>& detections, int left, int right) {
        float pivot = detections[right].confidence;
        int i = left - 1;
        for (int j = left; j < right; j++) {
            if (detections[j].confidence >= pivot) {
                i++;
                std::swap(detections[i], detections[j]);
            }
        }
        std::swap(detections[i + 1], detections[right]);
        return i + 1;
    }

    void TRTinfer::quickSortByConfidence(std::vector<detection>& detections, int left, int right) {
        if (left < right) {
            int pivotIndex = partition(detections, left, right);
            quickSortByConfidence(detections, left, pivotIndex - 1);
            quickSortByConfidence(detections, pivotIndex + 1, right);
        }
    }

    void TRTinfer::calmean(std::vector<detection> &res) {
        if (res.empty()) return;
        for (auto &obj : res) {
            if (obj.keypoints.size() >= num_point) {
                std::vector<std::pair<float, float>> mean_points(num_point);
                float r = obj.keypoints.size() / num_point;
                for (int i = 0; i < obj.keypoints.size(); ++i) {
                    mean_points[i % num_point].first += obj.keypoints[i].first;
                    mean_points[i % num_point].second += obj.keypoints[i].second;
                }
                for (int j = 0; j < num_point; j++) {
                    mean_points[j].first /= r;
                    mean_points[j].second /= r;
                }
                obj.keypoints = mean_points;
            }
        }
    }

    void TRTinfer::decode(std::vector<detection> &res, cv::Mat &frame, float *pdata, const float confidence_threshold) {
        int padh = 0, padw = 0;
        float r = std::min(this->input_dims.d[3] / (frame.cols * 1.0), this->input_dims.d[2] / (frame.rows * 1.0));
        int unpad_w = r * frame.cols;
        int unpad_h = r * frame.rows;
        float ratioh = (float)frame.rows / unpad_h, ratiow = (float)frame.cols / unpad_w;
        padw = this->input_dims.d[3] - unpad_w;
        padh = this->input_dims.d[2] - unpad_h;
        padw /= 2;
        padh /= 2;
        int out1 = output_dims.d[1];
        int dim2 = num_classes + 4 + num_point * 2;
        for (int i = 0; i < out1; i++) {
            float max = 0;
            int id = 0;
            for (int j = 0; j < num_classes + 4; j++) {
                if (j > 3 && pdata[i * dim2 + j] > max) {
                    id = j - 4;
                    max = pdata[i * dim2 + j];
                }
            }
            if (max > confidence_threshold) {
                const float x = pdata[i * dim2];
                const float y = pdata[i * dim2 + 1];
                const float w = pdata[i * dim2 + 2];
                const float h = pdata[i * dim2 + 3];
                const int cls = id;
                float xmin = (x - w / 2 - padw) * ratiow;
                float ymin = (y - h / 2 - padh) * ratioh;
                float xmax = (x + w / 2 - padw) * ratiow;
                float ymax = (y + h / 2 - padh) * ratioh;
                std::vector<std::pair<float, float>> keypoints;
                for (int k = 0; k < num_point * 2; k += 2) {
                    float x1 = (pdata[i * dim2 + num_classes + 4 + k] - padw) * ratiow;
                    float y1 = (pdata[i * dim2 + num_classes + 4 + k + 1] - padh) * ratioh;
                    keypoints.emplace_back(x1, y1);
                }
                res.emplace_back(detection{cls, max, xmin, ymin, xmax, ymax, keypoints});
            }
        }
        if (!res.empty()) {
            quickSortByConfidence(res, 0, res.size() - 1);
        }
    }

    void TRTinfer::nms(std::vector<detection> &res, std::vector<detection> &input_boxes, const float nms_threshold) {
        std::vector<float> vArea(input_boxes.size());
        for (int i = 0; i < int(input_boxes.size()); ++i) {
            vArea[i] = (input_boxes.at(i).x2 - input_boxes.at(i).x1 + 1) * (input_boxes.at(i).y2 - input_boxes.at(i).y1 + 1);
        }
        std::vector<bool> isSuppressed(input_boxes.size(), false);
        std::vector<int> pick;
        for (int i = 0; i < int(input_boxes.size()); ++i) {
            detection &a = input_boxes[i];
            cv::Rect_<float> rect1 = a.rect();
            float area_a = a.area();
            int save = true;

            for (int j = 0; j < pick.size(); j++) {
                detection &b = input_boxes[pick[j]];
                cv::Rect_<float> rect2 = b.rect();
                float area_b = b.area();

                float xx1 = (std::max)(a.x1, b.x1);
                float yy1 = (std::max)(a.y1, b.y1);
                float xx2 = (std::min)(a.x2, b.x2);
                float yy2 = (std::min)(a.y2, b.y2);
                float w = (std::max)(float(0), xx2 - xx1 + 1);
                float h = (std::max)(float(0), yy2 - yy1 + 1);
                if (w == 0.0f || h == 0.0f) {
                    continue;
                }

                float inter = w * h;
                float rect_iou = inter / (vArea[i] + vArea[pick[j]] - inter);
                if (num_point != 0) {
                    float inter_xmin = std::max(rect1.x, rect2.x);
                    float inter_ymin = std::max(rect1.y, rect2.y);
                    float inter_xmax = std::min(rect1.x + rect1.width, rect2.x + rect2.width);
                    float inter_ymax = std::min(rect1.y + rect1.height, rect2.y + rect2.height);

                    float inter_width = std::max(0.0f, inter_xmax - inter_xmin);
                    float inter_height = std::max(0.0f, inter_ymax - inter_ymin);
                    float inter_area = inter_width * inter_height;
                    float union_area = area_a + area_b - inter_area;
                    float point_iou = inter_area / union_area;

                    if (rect_iou >= nms_threshold) {
                        save = false;
                        if (point_iou >= MIN_IOU && a.classid == b.classid && abs(a.confidence - b.confidence) <= MIN_CONFIDENCE_DIFF) {
                            for (int t = 0; t < num_point; t++) {
                                b.keypoints.emplace_back(a.keypoints[t]);
                            }
                        }
                    }
                } else {
                    if (rect_iou >= nms_threshold) {
                        save = false;
                    }
                }
            }
            if (save) pick.emplace_back(i);
        }
        res.clear();
        for (int i = 0; i < int(pick.size()); ++i) {
            res.emplace_back(input_boxes[pick[i]]);
        }
        if (num_point != 0) {
            calmean(res);
        }
    }

    void TRTinfer::postprocess(std::vector<std::vector<detection>> &batch_res, std::vector<cv::Mat> &frames, const float confidence_threshold, const float nms_threshold) {
        for (int b = 0; b < int(frames.size()); ++b) {
            std::vector<detection> objects;
            auto &res = batch_res[b];
            this->decode(objects, frames[b], &this->output[b * this->output_size], confidence_threshold);
            this->nms(res, objects, nms_threshold);
        }
    }

    void TRTinfer::unInitModule() {
        this->_is_inited = false;
        delete this->context;
        delete this->runtime;
        delete this->engine;
        cudaFree(img_device);
        cudaFreeHost(img_host);
        cudaFree(this->buffers[this->input_index]);
        cudaFree(this->buffers[this->output_index]);
        cudaFree(this->parray);
    }

    void TRTinfer::initmodule(const std::string engine_path) {
        cudaSetDevice(0);
        assert(batch_size > 0 && num_classes > 0);
        char *trtstream{nullptr};

        size_t size{0};
        std::ifstream file(engine_path, std::ios::binary);
        if (file.good()) {
            file.seekg(0, file.end);
            size = file.tellg();
            file.seekg(0, file.beg);
            trtstream = new char[size];
            assert(trtstream);
            file.read(trtstream, size);
            file.close();
        } else {
            printf("engine bad file\n");
            this->glogger.log(ILogger::Severity::kERROR, "engine bad");
            return;
        }

        this->runtime = createInferRuntime(this->glogger);
        assert(runtime != nullptr);
        this->engine = this->runtime->deserializeCudaEngine(trtstream, size);
        assert(engine != nullptr);
        this->context = this->engine->createExecutionContext();
        assert(context != nullptr);

        delete trtstream;
        this->input_dims = this->engine->getTensorShape(input_name);
        this->input_dims.d[0] = this->batch_size;
        this->output_dims = this->engine->getTensorShape(output_name);
        this->context->setInputShape(input_name, input_dims);
        this->output_size = output_dims.d[1] * output_dims.d[2];
        this->input_size = this->input_dims.d[0] * this->input_dims.d[1] * this->input_dims.d[2] * this->input_dims.d[3] * sizeof(float);
        int tensornum = engine->getNbIOTensors();
        assert(tensornum == 2);
        for (int i = 0; i < tensornum; i++) {
            if (strcmp(this->engine->getIOTensorName(i), input_name) == 0) {
                this->input_index = i;
            } else if (strcmp(this->engine->getIOTensorName(i), output_name) == 0) {
                this->output_index = i;
            }
        }
        if (this->input_index == -1 || this->output_index == -1) {
            this->glogger.log(ILogger::Severity::kERROR, "input/output name fail");
            printf("input/output name bad\n");
            delete context;
            delete engine;
            return;
        }

        CHECK(cudaMalloc(&buffers[input_index], this->input_size * sizeof(float)));
        CHECK(cudaMalloc(&buffers[output_index], batch_size * this->output_size * sizeof(float)));
        CHECK(cudaMallocHost((void **)&this->img_host, 1500 * 1500 * 3 * sizeof(float)));
        CHECK(cudaMalloc((void **)&this->img_device, 1500 * 1500 * 3 * sizeof(float)));
        CHECK(cudaMalloc(&this->parray, max_objects * sizeof(float) * (num_classes + 4 + num_point * 2)));
        this->host_parray = (float *)malloc(max_objects * output_dims.d[2] * sizeof(float));
        this->output = (float *)malloc(batch_size * this->output_size * sizeof(float));
        this->_is_inited = true;
        std::cout << output_size << std::endl;
    }

    std::vector<detection> TRTinfer::parseDetections(const std::vector<float>& host_parray, int max_objects, cv::Mat& frame) {
        std::vector<detection> detections;
        int num_detections = static_cast<int>(host_parray[0]);
        num_detections = std::min(num_detections, max_objects);
        int padh = 0, padw = 0;
        float r = std::min(this->input_dims.d[3] / (frame.cols * 1.0), this->input_dims.d[2] / (frame.rows * 1.0));
        int unpad_w = r * frame.cols;
        int unpad_h = r * frame.rows;
        float ratioh = (float)frame.rows / unpad_h, ratiow = (float)frame.cols / unpad_w;
        padw = this->input_dims.d[3] - unpad_w;
        padh = this->input_dims.d[2] - unpad_h;
        padw /= 2;
        padh /= 2;

        int elem_size = 6 + num_point * 2;
        for (int i = 0; i < num_detections; ++i) {
            const float* det_data = host_parray.data() + 1 + i * elem_size;

            detection det;
            det.classid = static_cast<int>(det_data[5]);
            det.confidence = det_data[4];
            det.x1 = (det_data[0] - padw) * ratiow;
            det.y1 = (det_data[1] - padh) * ratioh;
            det.x2 = (det_data[2] - padw) * ratiow;
            det.y2 = (det_data[3] - padh) * ratioh;

            det.keypoints.clear();
            for (int j = 0; j < num_point; ++j) {
                float kp_x = (det_data[6 + j * 2] - padw) * ratiow;
                float kp_y = (det_data[6 + j * 2 + 1] - padh) * ratioh;
                det.keypoints.emplace_back(kp_x, kp_y);
            }
            detections.push_back(det);
        }
        return detections;
    }

    std::vector<detection> TRTinfer::inference(cv::Mat img, float confidence_threshold, float nms_threshold) {
        if (!this->_is_inited) {
            this->glogger.log(ILogger::Severity::kERROR, "Module not inited !");
            return {};
        }
        std::vector<std::vector<detection>> res(1);
        cudaStream_t stream = nullptr;
        CHECK(cudaStreamCreate(&stream));

        float *buffer_idx = (float *)buffers[this->input_index];
        if (img.empty()) {
            std::cout << "Empty image" << std::endl;
        }
        std::vector<cv::Mat> frames;
        frames.emplace_back(img);
        size_t image_size = img.cols * img.rows * 3;
        memcpy(img_host, img.data, image_size);
        CHECK(cudaMemcpyAsync(img_device, img_host, image_size, cudaMemcpyHostToDevice, stream));
        preprocess_kernel_img(img_device, img.cols, img.rows, buffer_idx,
                              this->input_dims.d[3], this->input_dims.d[2], stream);

        this->context->setOptimizationProfileAsync(0, stream);
        this->context->setTensorAddress(input_name, this->buffers[this->input_index]);
        this->context->setTensorAddress(output_name, this->buffers[this->output_index]);
        bool a = this->context->enqueueV3(stream);
        if (!a) {
            this->glogger.log(ILogger::Severity::kERROR, "DoInference failed");
            CHECK(cudaStreamDestroy(stream));
            return {};
        }
        float *buffer_idx2 = (float *)buffers[this->output_index];

        CHECK(cudaStreamSynchronize(stream));
        cuda_decode(buffer_idx2, output_dims.d[1], confidence_threshold, this->parray, max_objects, stream);

        std::vector<float> host_parray(max_objects * 15);
        CHECK(cudaMemcpyAsync(host_parray.data(), parray,
                              host_parray.size() * sizeof(float),
                              cudaMemcpyDeviceToHost, stream));

        std::vector<detection> objects = parseDetections(host_parray, max_objects, img);

        CHECK(cudaStreamSynchronize(stream));
        cudaStreamDestroy(stream);

        if (!objects.empty()) {
            quickSortByConfidence(objects, 0, objects.size() - 1);
        }
        this->nms(res[0], objects, nms_threshold);
        return res[0];
    }

}  // namespace Infer
