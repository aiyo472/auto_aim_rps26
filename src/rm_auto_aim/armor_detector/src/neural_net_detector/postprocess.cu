//
// Copyright (c) 2026 RPSvision WangXi
//
#include "armor_detector/neural_net_detector/postprocess.h"

// Project
#include "armor_detector/neural_net_detector/common.h"

const int num_points = NUM_POINT;
const int numclass = NUM_CLASSES;
const int signalResultNum = numclass + num_points * 2 + 4;

static __global__ void decode_kernel(float* predict, int num_bboxes, float confidence_threshold, float* parray,
                                     int max_objects) {
    if (threadIdx.x == 0 && blockIdx.x == 0) {
        parray[0] = 0;
    }
    int position = (blockDim.x * blockIdx.x + threadIdx.x);
    if (position >= num_bboxes)
        return;
    float* pitem = predict + position * signalResultNum;
    float* confidence = pitem + 4;
    float* keypoints = pitem + 4 + numclass;

    float class_confidence = confidence[0];
    int label = 0;
    for (int i = 1; i < numclass; i++)
    {
        if (class_confidence < confidence[i])
        {   
            class_confidence = confidence[i];
            label = i;
        }
    }
    for (int i = 0; i < num_points * 2; i += 2)
    {
        keypoints[i] = pitem[4 + numclass + i]; 
        keypoints[i + 1] = pitem[4 + numclass + i + 1];
    }
    if (class_confidence < confidence_threshold)
        return;
    int index = atomicAdd(&parray[0], 1);
    if (index >= max_objects)
        return;
    
    float w2 = pitem[2] / 2;
    float h2 = pitem[3] / 2;
    float left = pitem[0] - w2;
    float top = pitem[1] - h2;
    float right = pitem[0] + w2;
    float bottom = pitem[1] + h2;
    float* pout_item = parray + 1 + index * (num_points * 2 + 6);
    *pout_item++ = left;
    *pout_item++ = top;
    *pout_item++ = right;
    *pout_item++ = bottom;
    *pout_item++ = class_confidence;
    *pout_item++ = label;
    for (int i = 0; i < num_points; i++) {
        *pout_item++ = keypoints[i * 2];
        *pout_item++ = keypoints[i * 2 + 1];
    }
}

static __global__ void qsort(float* parray) {
    int position = (blockDim.x * blockIdx.x + threadIdx.x);
    if (position >= parray[0])
        return;
    int num = num_points * 2 + 6;
    __syncthreads();
    float* pcurrent = parray + 1 + position * num;
    for (int j = position + 1; j < int(parray[0]); ++j) {
        float* pnext = parray + 1 + j * num;
        if ((pnext[4]) > pcurrent[4]) {
            float* temp = pcurrent;
            pcurrent = pnext;
            pnext = temp;
        }
    }
}

static __device__ float box_iou(float aleft, float atop, float aright, float abottom, float bleft, float btop,
                                float bright, float bbottom) {
    float cleft = max(aleft, bleft);
    float ctop = max(atop, btop);
    float cright = min(aright, bright);
    float cbottom = min(abottom, bbottom);
    float c_area = max(cright - cleft, 0.0f) * max(cbottom - ctop, 0.0f);
    if (c_area == 0.0f)
        return 0.0f;

    float a_area = max(0.0f, aright - aleft) * max(0.0f, abottom - atop);
    float b_area = max(0.0f, bright - bleft) * max(0.0f, bbottom - btop);
    return c_area / (a_area + b_area - c_area);
}

static __global__ void nms_kernel(float* bboxes, int max_objects, float threshold) {
    int position = (blockDim.x * blockIdx.x + threadIdx.x);
    int count = bboxes[0];
    if (position >= count)
        return;

    int bbox_element = num_points * 2 + 6;
    float* pcurrent = bboxes + 1 + position * bbox_element;
    for (int i = 0; i < count; ++i) {
        float* pitem = bboxes + 1 + i * bbox_element;
        if (i == position || pcurrent[5] != pitem[5])
            continue;
        if (pitem[4] >= pcurrent[4]) {
            if (pitem[4] == pcurrent[4] && i < position)
                continue;
            float iou =
                    box_iou(pcurrent[0], pcurrent[1], pcurrent[2], pcurrent[3], pitem[0], pitem[1], pitem[2], pitem[3]);
            if (iou > threshold) {
                pcurrent[6] = 0;
                return;
            }
        }
    }
}

void cuda_decode(float* predict, int num_bboxes, float confidence_threshold, float* parray, int max_objects,
                 cudaStream_t stream) {
    int block = 256;
    int grid = ceil(num_bboxes / (float)block);

    if (num_bboxes <= 0 || max_objects <= 0) {
        std::cerr << "Error: num_bboxes=" << num_bboxes << ", max_objects=" << max_objects << std::endl;
        return;
    }

    decode_kernel<<<grid, block, 0, stream>>>((float*)predict, num_bboxes, confidence_threshold, parray, max_objects);
    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) {
        std::cout << ("Decode kernel error: " + std::string(cudaGetErrorString(err))).c_str();
    }
}

void cuda_qsort(float* parray, int max_objects, cudaStream_t stream) {
    int block = 64;
    int grid = ceil(max_objects / (float)block);
    qsort<<<grid, block, 0, stream>>>(parray);
    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) {
        std::cout << ("Qsort kernel error: " + std::string(cudaGetErrorString(err))).c_str();
    }
}

void cuda_nms(float* parray, float nms_threshold, int max_objects, cudaStream_t stream) {
    int block = max_objects < 256 ? max_objects : 256;
    int grid = ceil(max_objects / (float)block);
    nms_kernel<<<grid, block, 0, stream>>>(parray, max_objects, nms_threshold);
    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) {
        std::cout << ("Decode kernel error: " + std::string(cudaGetErrorString(err))).c_str();
    }
}
