#ifndef __POSTPROCESS_H
#define __POSTPROCESS_H
#include <opencv2/opencv.hpp>
#include <fstream>
#include <iostream>
#include "NvInfer.h"
#include "cuda_runtime_api.h"
#include "cuda_runtime.h"
#include "common.h"

void cuda_decode(float* predict, int num_bboxes, float confidence_threshold, float* parray, int max_objects,
                cudaStream_t stream);
void cuda_nms(float* parray, float nms_threshold, int max_objects, cudaStream_t stream);
void cuda_qsort(float* parray, int max_objects, cudaStream_t stream);

#endif
