#pragma once
// C++ standard library
#include <atomic>
#include <chrono>

// Third-party
#include <MvCameraControl.h>
#include <opencv2/opencv.hpp>


// 该海康驱动为CS016(BayerRG8->RGB8)相机的驱动分装，部分函数的参数设置存在局限性，换相机请自行更改相关代码
namespace Camera
{
    class HikCamera {
    private:
        unsigned int mIndex=0;
        int fail_count_ = 0;
        int nRet = MV_OK;
        MV_IMAGE_BASIC_INFO img_info_;
        std::vector<uint8_t> buffer_pool_;     // 预分配缓冲区（3倍空间对应RGB8）
    public:
        void* mHandle;
        int mCount;
        float mFPS;
        std::chrono::steady_clock::time_point mLastTime;
        cv::Mat mRawImage;
        MV_CC_PIXEL_CONVERT_PARAM convert_param_;
        std::atomic<bool> flag = false;


    public:
        HikCamera(float exposure_time,float gain,bool flip_x,bool flip_y,float gamma);
        void open();
        void open_active();

        void close();


        /**
         * @param channel 0 Red 1 Green 2 Blue
         * @param ratio
         */
        void setWhiteBalance(int channel, float ratio); 

        /**
         * @param value 像素尺寸:像素的大小（以位为单位） 8:8bit  12:12bit
         * @note 灰度级数 = 2^value（像素尺寸）
         * @brief 选择8bit+BayerRG8模式，可使该相机跑到250fps左右，相机一般默认12bit+BayerRG8(165fps)
         */
        void setADCBitDepth(int value = 12);

        /**
         * @param value 0~16
         */
        void setGain(int value);

        /**
         * @details 单位us
         * @param exposure_time
         */
        void setExposureTime(int exposure_time);

        /**
         * @param value 0.0-4.0(?)
         * @brief 采用常见gamma曲线，若想自定义gamma曲线，请自行修改代码
         */
        void setGamma(float value);

        /**
         * @brief 是否翻转图像
         */
        void setFlip(bool flip_x,bool flip_y);

        /**
         * @param value 0：快速 1：均衡 2：最优 3：最优+(linux可能不支持)
         * @brief  海康Bayer转BGR的插值函数的选择
         */
        void setBayerBayerCvtQuality(int value);

        /**
         * @brief 设置帧率
         */
        void setFPS(float fps);

        float getFPS();
        cv::Mat convertToBGR(const cv::Mat image);
        cv::Mat convertToBGR();
        cv::Mat getImage();
        cv::Mat getImage_active();

        void declareParameters();

        void resetGrabbing();
        static  void* WorkThread(void* pUser);

        int exposure_time_,gain_;
        bool flip_x_,flip_y_;
        float gamma_;

        int frame_rate_;
        int game_state;
        bool enable_recorder;
    };

}

