#include "armor_detector/hikcamera.hpp"

// C++ standard library
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>

// Third-party
#include <rclcpp/rclcpp.hpp>

namespace Camera
{
    void imageCallback(unsigned char *data, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser)
    {
        // std::cout<<pFrameInfo->nHostTimeStamp<<std::endl;
        if (!data || !pUser || !pFrameInfo) {
            RCLCPP_ERROR(rclcpp::get_logger("armor_detector"),"取图信息有误！");
            return;  // 无效输入直接返回
        }
        // std::cout<<"2222222222222222222222"<<std::endl;
        auto target =static_cast<HikCamera*>(pUser);
        std::chrono::steady_clock::time_point now= std::chrono::steady_clock::now();
        long duration = std::chrono::duration_cast<std::chrono::milliseconds>(now-target->mLastTime).count();
        if (duration>1000)
        {
            target->mFPS =(target->mCount);
            target->mLastTime = now;
            target->mCount = 0;
        }
        target->mCount = target->mCount + 1;
        if(pFrameInfo)
        {
            // std::cout<<"3333333333333333333333333333333"<<std::endl;
            // opencv 
            target->mRawImage = cv::Mat(pFrameInfo->nHeight,pFrameInfo->nWidth,CV_8UC1,data);
            // std::cout<<"44444444444444444444444444444444444444"<<std::endl;
            
            // hik chazhi
            // target->convert_param_.pSrcData = data;
            // target->convert_param_.nSrcDataLen = pFrameInfo->nFrameLen;
            // target->convert_param_.enSrcPixelType = pFrameInfo->enPixelType;
            // // target->mRawImage = cv::Mat(pFrameInfo->nHeight,pFrameInfo->nWidth,CV_8UC1,data);
            // MV_CC_ConvertPixelType(target->mHandle, &(target->convert_param_));
            // target->mRawImage = cv::Mat(pFrameInfo->nHeight,pFrameInfo->nWidth,CV_8UC3,target->convert_param_.pDstBuffer);

            target->flag = true;
        }else{
            RCLCPP_ERROR(rclcpp::get_logger("armor_detector"),"图像回调信息有误！");
            return;  // 无效输入直接返回
        }
        // std::cout<<"imageCallback"<<std::endl;
    }
}
Camera::HikCamera::HikCamera(float exposure_time,float gain,bool flip_x,bool flip_y,float gamma):
exposure_time_(exposure_time),
gain_(gain),
flip_x_(flip_x),
flip_y_(flip_y)
{
}


void Camera::HikCamera::open()
{
    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof (MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    // printf("Found camera count = %d\n", device_list.nDeviceNum);
    RCLCPP_INFO(rclcpp::get_logger("armor_detector"), "Found camera count = %d", device_list.nDeviceNum);

    while (device_list.nDeviceNum == 0 ) {
        // std::cout << "\033[31m" << "No camera found!" << "\033[0m" << std::endl;
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "No camera found!");
        printf("Enum state: [0x%x]\n", nRet);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    nRet = MV_CC_CreateHandle(&mHandle,device_list.pDeviceInfo[mIndex]);
    if (MV_OK != nRet){
        // printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);   
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_CreateHandle fail! nRet [%x]", nRet);
    }

    nRet = MV_CC_OpenDevice(mHandle);
    if (MV_OK != nRet){
        // printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);   
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_OpenDevice fail! nRet [%x]", nRet);
    }

    // 设置触发模式（此处可能不需要设置,设置可能会有反效果？）
    nRet = MV_CC_SetEnumValue(mHandle,"TriggerMode",0);
    if (MV_OK != nRet){
        // printf("Cam[%d]: MV_CC_SetTriggerMode fail! nRet \n", nRet);
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_SetTriggerMode fail! nRet [%x]", nRet);
    }

    nRet = MV_CC_RegisterImageCallBackEx(mHandle,imageCallback, this);
    if (MV_OK != nRet){
        // printf("MV_CC_RegisterImageCallBackEx fail! nRet [%x]\n", nRet);   
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_RegisterImageCallBackEx fail! nRet [%x]", nRet);
    }


    // Get camera infomation
    MV_CC_GetImageInfo(mHandle, &img_info_);
    // Init convert param
    convert_param_.nWidth = img_info_.nWidthValue;
    convert_param_.nHeight = img_info_.nHeightValue;
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;

    // 预分配缓冲区（3倍空间对应RGB8）
    buffer_pool_.resize(img_info_.nHeightMax * img_info_.nWidthMax * 3);
    convert_param_.pDstBuffer = buffer_pool_.data();  // 直接指向预分配内存
    convert_param_.nDstBufferSize = buffer_pool_.size();

    // 参数设置(!部分相机参数必须要在取流之前配置)
    declareParameters();

    // 开始取流
    nRet = MV_CC_StartGrabbing(mHandle);
    if(MV_OK != nRet){
        // printf("MV_CC_StartGrabbing fail! nRet [%x]\n", nRet);
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_StartGrabbing fail! nRet [%x]", nRet);
    }

}

void Camera::HikCamera::open_active()
{
    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof (MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    printf("Found camera count = %d\n", device_list.nDeviceNum);

    while (device_list.nDeviceNum == 0 ) {
        std::cout << "\033[31m" << "No camera found!" << "\033[0m" << std::endl;
        printf("Enum state: [0x%x]\n", nRet);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    nRet = MV_CC_CreateHandle(&mHandle,device_list.pDeviceInfo[mIndex]);
    if (MV_OK != nRet){
        printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);   
    }

    nRet = MV_CC_OpenDevice(mHandle);
    if (MV_OK != nRet){
        printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);   
    }

    // 设置触发模式
    // nRet = MV_CC_SetEnumValue(mHandle,"TriggerMode",0);
    // if (MV_OK != nRet){
    //     printf("Cam[%d]: MV_CC_SetTriggerMode fail! nRet \n", nRet);
    // }

    // Get camera infomation
    MV_CC_GetImageInfo(mHandle, &img_info_);
    // Init convert param
    convert_param_.nWidth = img_info_.nWidthValue;
    convert_param_.nHeight = img_info_.nHeightValue;
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;

    // 预分配缓冲区（3倍空间对应RGB8）
    buffer_pool_.resize(img_info_.nHeightMax * img_info_.nWidthMax * 3);
    convert_param_.pDstBuffer = buffer_pool_.data();  // 直接指向预分配内存
    convert_param_.nDstBufferSize = buffer_pool_.size();

    // 参数设置(!部分相机参数必须要在取流之前配置)
    declareParameters();

    // 开始取流
    nRet = MV_CC_StartGrabbing(mHandle);
    if(MV_OK != nRet){
        printf("MV_CC_StartGrabbing fail! nRet [%x]\n", nRet);
    }

}


// void Camera::HikCamera::open_active()
// {
//     MV_CC_DEVICE_INFO_LIST device_list;
//     memset(&device_list, 0, sizeof (MV_CC_DEVICE_INFO_LIST));
//     nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
//     printf("Found camera count = %d\n", device_list.nDeviceNum);

//     while (device_list.nDeviceNum == 0 ) {
//         std::cout << "\033[31m" << "No camera found!" << "\033[0m" << std::endl;
//         printf("Enum state: [0x%x]\n", nRet);
//         std::this_thread::sleep_for(std::chrono::seconds(1));
//         nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
//     }

//     nRet = MV_CC_CreateHandle(&mHandle,device_list.pDeviceInfo[mIndex]);
//     if (MV_OK != nRet){
//         printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);   
//     }

//     nRet = MV_CC_OpenDevice(mHandle);
//     if (MV_OK != nRet){
//         printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);   
//     }

//     // 设置触发模式
//     // nRet = MV_CC_SetEnumValue(mHandle,"TriggerMode",0);
//     // if (MV_OK != nRet){
//     //     printf("Cam[%d]: MV_CC_SetTriggerMode fail! nRet \n", nRet);
//     // }



//     // 参数设置(!部分相机参数必须要在取流之前配置)
//     declareParameters();
//     // ch:获取数据包大小 | en:Get payload size
//     MVCC_INTVALUE stParam;
//     memset(&stParam, 0, sizeof(MVCC_INTVALUE));
//     nRet = MV_CC_GetIntValue(mHandle, "PayloadSize", &stParam);
//     if (MV_OK != nRet)
//     {
//         printf("Get PayloadSize fail! nRet [0x%x]\n", nRet);
//     }
//     // g_nPayloadSize = stParam.nCurValue;
//     // 开始取流
//     nRet = MV_CC_StartGrabbing(mHandle);
//     if(MV_OK != nRet){
//         printf("MV_CC_StartGrabbing fail! nRet [%x]\n", nRet);
//     }

//     // pthread_t nThreadID;
//     // nRet = pthread_create(&nThreadID, NULL ,WorkThread , mHandle);
//     // if (nRet != 0)
//     // {
//     //     printf("thread create failed.ret = %d\n",nRet);
//     // }


// }

cv::Mat Camera::HikCamera::getImage_active()
{   
    cv::Mat result;
    int nRet = MV_OK;
    MV_FRAME_OUT out_frame = {0};
    memset(&out_frame, 0, sizeof(MV_FRAME_OUT));
    nRet = MV_CC_GetImageBuffer(mHandle, &out_frame, 1000);
    // std::cout<<"GetImageBuffer: "<<nRet<<std::endl;
    if (MV_OK == nRet) {
        convert_param_.pSrcData = out_frame.pBufAddr;
        convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
        convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;
        result = convertToBGR();

        MV_CC_FreeImageBuffer(mHandle, &out_frame);
        fail_count_ = 0;
        // if (recorder_ != nullptr) {
        // recorder_->addFrame(image_msg_.data);
        // }
    }else{
        // printf("Get buffer failed! nRet: [%x]", nRet);
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "Get buffer failed! nRet: [%x]", nRet);
        MV_CC_StopGrabbing(mHandle);
        MV_CC_StartGrabbing(mHandle);
        fail_count_++;
    }

    if (fail_count_ > 165) {
        // 红色输出错误信息
        std::cout << "\033[31m" << "Camera failed!" << "\033[0m" << std::endl;
        
        // 终止程序，相当于rclcpp::shutdown()
        exit(EXIT_FAILURE);
    }
    return result;
}

// void* Camera::HikCamera::WorkThread(void* pUser)
// {
//     int nRet = MV_OK;
//     MV_FRAME_OUT out_frame = {0};
//     memset(&out_frame, 0, sizeof(MV_FRAME_OUT));
//     while(1)
//     {
//         nRet = MV_CC_GetImageBuffer(pUser, &out_frame, 1000);
//         if (nRet == MV_OK)
//         {
//             printf("Get One Frame: Width[%d], Height[%d], nFrameNum[%d]\n",
//                 out_frame.stFrameInfo.nWidth, out_frame.stFrameInfo.nHeight, out_frame.stFrameInfo.nFrameNum);
//             MV_CC_PIXEL_CONVERT_PARAM convert_param;
//             MV_CC_ConvertPixelType(pUser, &convert_param);
//             if(convert_param.nDstLen)
//                 mRawImage = cv::Mat(convert_param.nHeight,convert_param.nWidth,CV_8UC3,convert_param.pDstBuffer);
//         }
//         else
//         {
//             printf("Get buffer failed! nRet: [%x]", nRet);
//             MV_CC_StopGrabbing(pUser);
//             MV_CC_StartGrabbing(pUser);
//         }
//         if(NULL != out_frame.pBufAddr)
//         {
//             nRet = MV_CC_FreeImageBuffer(pUser, &out_frame);
//             if(nRet != MV_OK)
//             {
//                 printf("Free Image Buffer fail! nRet [0x%x]\n", nRet);
//             }
//         }

//     }
//     return 0;
// }

void Camera::HikCamera::declareParameters()
{
    setADCBitDepth(12);
    setGain(gain_);
    setExposureTime(exposure_time_);
    setGamma(gamma_);
    setFlip(flip_x_,flip_y_);

    setBayerBayerCvtQuality(1);
    setFPS(165);
    std::cout << "CONFIG IS OK " << std::endl;
}

void Camera::HikCamera::close()
{
    MV_CC_StopGrabbing(mHandle);
    MV_CC_CloseDevice(mHandle);
    MV_CC_DestroyHandle(mHandle);
}

//fmt

void Camera::HikCamera::setWhiteBalance(int channel, float ratio)
{
    switch (channel)
    {
        case 0:
            MV_CC_SetEnumValue(mHandle,"BalanceRatioSelector",0);
            MV_CC_SetFloatValue(mHandle,"BalanceRatio",ratio);
            break;
        case 1:
            MV_CC_SetEnumValue(mHandle,"BalanceRatioSelector",1);
            MV_CC_SetFloatValue(mHandle,"BalanceRatio",ratio);
            break;
        case 2:
            MV_CC_SetEnumValue(mHandle,"BalanceRatioSelector",2);
            MV_CC_SetFloatValue(mHandle,"BalanceRatio",ratio);
            break;
        default:
            break;
    }
}

void Camera::HikCamera::setBayerBayerCvtQuality(int value)
{
    MV_CC_SetBayerCvtQuality(mHandle, value);
}

void Camera::HikCamera::setADCBitDepth(int value)
{
    MV_CC_SetEnumValue(mHandle,"PixelFormat",0x01080009);
    if(value == 8){
        MV_CC_SetEnumValue(mHandle,"ADCBitDepth",0);          //  8bit   250fps
    }else if(value == 12){
        MV_CC_SetEnumValue(mHandle,"ADCBitDepth",3);          // 12bit  165fps
    }else{
        std::cout << "\033[33m" << "Set ADCBitDepth Error.It will use Default parameters(most is 12bit)" << "\033[0m" << std::endl;
    }

}

void Camera::HikCamera::setGain(int value)
{
    MV_CC_SetFloatValue(mHandle, "Gain", value);
}

void Camera::HikCamera::setExposureTime(int exposure_time)
{
    MV_CC_SetFloatValue(mHandle,"ExposureTime",exposure_time);
}

void Camera::HikCamera::setGamma(float value)
{
    // Gamma
    /// \~chinese Gamma信息结构体           \~english Gamma info structure
    // typedef struct _MV_CC_GAMMA_PARAM_T_
    // {
    //   MV_CC_GAMMA_TYPE    enGammaType;                                ///< [IN]  \~chinese Gamma类型              \~english Gamma type
    //   float               fGammaValue;                                ///< [IN]  \~chinese Gamma值[0.1,4.0]       \~english Gamma value[0.1,4.0]
    //   unsigned char*      pGammaCurveBuf;                             ///< [IN]  \~chinese Gamma曲线缓存          \~english Gamma curve buffer
    //   unsigned int        nGammaCurveBufLen;                          ///< [IN]  \~chinese Gamma曲线长度          \~english Gamma curve buffer size
    //   unsigned int        nRes[8];                                    ///<       \~chinese 预留                   \~english Reserved
    // }MV_CC_GAMMA_PARAM;

    // typedef enum _MV_CC_GAMMA_TYPE_
    // {
    // 	MV_CC_GAMMA_TYPE_NONE               = 0,                        ///< \~chinese 不启用                       \~english Disable
    // 	MV_CC_GAMMA_TYPE_VALUE              = 1,                        ///< \~chinese Gamma值                      \~english Gamma value
    // 	MV_CC_GAMMA_TYPE_USER_CURVE         = 2,                        ///< \~chinese Gamma曲线                    \~english Gamma curve
    // 	///< \~chinese 长度：256*sizeof(unsigned char)      \~english 8bit,length:256*sizeof(unsigned char)
    // 	MV_CC_GAMMA_TYPE_LRGB2SRGB          = 3,                        ///< \~chinese linear RGB to sRGB           \~english linear RGB to sRGB
    // 	MV_CC_GAMMA_TYPE_SRGB2LRGB          = 4,                        ///< \~chinese sRGB to linear RGB(仅色彩插值时支持，色彩校正时无效) \~english sRGB to linear RGB
    // }MV_CC_GAMMA_TYPE;

    MV_CC_GAMMA_PARAM gamma_param;
    gamma_param.enGammaType = MV_CC_GAMMA_TYPE_VALUE;
    gamma_param.fGammaValue = value;
    MV_CC_SetBayerGammaParam(mHandle, &gamma_param);
}

void Camera::HikCamera::setFlip(bool flip_x,bool flip_y)
{
    MV_CC_SetBoolValue(mHandle, "ReverseY", flip_y);
    MV_CC_SetBoolValue(mHandle, "ReverseX", flip_x);

}

void Camera::HikCamera::setFPS(float fps)
{ 
    MV_CC_SetBoolValue(mHandle, "AcquisitionFrameRateEnable", true);
    MV_CC_SetFloatValue(mHandle, "AcquisitionFrameRate", fps);
}

float Camera::HikCamera::getFPS()
{
    return mFPS;
}

cv::Mat Camera::HikCamera::convertToBGR(const cv::Mat image)
{
    // opencv chazhi
    cv::Mat result;
    if(!image.empty()){        
        cv::cvtColor(image,result,cv::COLOR_BayerBG2RGB);
        flag = false;
    }

    // hik chazhi
    // cv::Mat result;
    // // std::cout<<"111111111111"<<std::endl;
    // if(!image.empty()){
        
    //     // cv::cvtColor(image,result,cv::COLOR_BayerBG2RGB);
    //     // std::cout<<"convertToBGR"<<std::endl;
    //     // convert_param_.pSrcData = image.data();
    //     // MV_CC_ConvertPixelType(mHandle, &convert_param_);
    //     // result = cv::Mat(convert_param_.nHeight,convert_param_.nWidth,CV_8UC3,convert_param_.pDstBuffer);
    //     result = image;
    //     flag = false;
    // }
    return result;
}

cv::Mat Camera::HikCamera::getImage()
{
    return convertToBGR(mRawImage);
}

cv::Mat Camera::HikCamera::convertToBGR()
{
    cv::Mat result;
    MV_CC_ConvertPixelType(mHandle, &convert_param_);
    if(convert_param_.nDstLen)
        result = cv::Mat(convert_param_.nHeight,convert_param_.nWidth,CV_8UC3,convert_param_.pDstBuffer);

    return result;
}

// cv::Mat Camera::HikCamera::getImage_active()
// {   
//     cv::Mat result;
//     MV_FRAME_OUT out_frame;
//     nRet = MV_CC_GetImageBuffer(mHandle, &out_frame, 1000);
//     if (MV_OK == nRet) {

//         convert_param_.pSrcData = out_frame.pBufAddr;
//         convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
//         convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;
//         result = convertToBGR();

//         MV_CC_FreeImageBuffer(mHandle, &out_frame);
//         fail_count_ = 0;
//         // if (recorder_ != nullptr) {
//         // recorder_->addFrame(image_msg_.data);
//         // }
//     }else{
//         printf("Get buffer failed! nRet: [%x]", nRet);
//         MV_CC_StopGrabbing(mHandle);
//         MV_CC_StartGrabbing(mHandle);
//         fail_count_++;
//     }

//     if (fail_count_ > 165) {
//         // 红色输出错误信息
//         std::cout << "\033[31m" << "Camera failed!" << "\033[0m" << std::endl;
        
//         // 终止程序，相当于rclcpp::shutdown()
//         exit(EXIT_FAILURE);
//     }
//     return result;
// }

void Camera::HikCamera::resetGrabbing(){
    // nRet = MV_CC_StopGrabbing(mHandle);
    // if(MV_OK != nRet){
    //     // printf("MV_CC_StopGrabbing fail! nRet [%x]\n", nRet);
    //     RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_StopGrabbing fail! nRet [%x]", nRet);
    // }
    nRet = MV_CC_StartGrabbing(mHandle);
    if(MV_OK != nRet){
        // printf("MV_CC_StartGrabbing fail! nRet [%x]\n", nRet);
        RCLCPP_ERROR(rclcpp::get_logger("armor_detector"), "MV_CC_StartGrabbing fail! nRet [%x]", nRet);
    }
}