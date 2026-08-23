#ifndef __PREPROCESS_H
#define __PREPROCESS_H
#include <opencv2/opencv.hpp>
#include <eigen3/Eigen/Core>
#include <fstream>
#include <iostream>
#include <sstream>
#include <numeric>
#include <chrono>
#include <vector>
#include <dirent.h>
#include <thread>
#include "NvInfer.h"
#include "cuda_runtime_api.h"
#include "cuda_runtime.h"
struct AffineMatrix{
    float value[6];
};

void preprocess_kernel_img(uint8_t* src, int src_width, int src_height,
                           float* dst, int dst_width, int dst_height,
                           cudaStream_t stream);
#endif