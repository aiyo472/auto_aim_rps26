cmake_minimum_required(VERSION 3.10)
project(armor_detector)

## 使用 C++17 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## 定义编译选项：默认 TensorRT，-DUSE_OPENVINO=ON 切换为 OpenVINO
option(USE_OPENVINO "Use OpenVINO backend instead of TensorRT" OFF)
if(USE_OPENVINO)
    add_definitions(-DUSE_OPENVINO)  # 显式定义宏
endif()

## 公共配置
option(CUDA_USE_STATIC_CUDA_RUNTIME OFF)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake_modules)
set(EXTERNAL_INCLUDE_DIRS ${G2O_INCLUDE_DIR})
set(EXTERNAL_LIBS ${G2O_LIBRARIES})

set(COMMON_SOURCES 
    src/neural_net_detector/detector.cpp
    src/neural_net_detector/common.cpp
    src/armor_pose_estimator.cpp
    src/detector_node.cpp
    src/hikcamera.cpp
    
)
set(COMMON_HEADERS
    include/armor_detector/neural_net_detector/detector.hpp
    include/armor_detector/neural_net_detector/common.h
    include/armor_detector/armor.hpp
)
## 查找基础依赖（ROS2 相关）
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

## 查找公共依赖（OpenCV、G2O 等）
find_package(OpenCV REQUIRED)
find_package(G2O REQUIRED)
find_package(fmt REQUIRED)
find_package(Sophus REQUIRED)
find_package(Eigen3 REQUIRED)

## 根据后端选择依赖和配置
if(USE_OPENVINO)
    # -------------------------- OpenVINO 后端 --------------------------
    message(STATUS "Using OpenVINO backend")
    find_package(OpenVINO REQUIRED)  # 查找 OpenVINO
    
    # OpenVINO 源文件（不含 CUDA 相关）
    set(BACKEND_SOURCES
        src/neural_net_detector/cpuinfer.cpp  # OpenVINO 推理实现
    )
    set(BACKEND_HEADERS
        include/armor_detector/neural_net_detector/cpuinfer.h  # OpenVINO 头文件
    )

else()
    # -------------------------- TensorRT 后端 --------------------------
    message(STATUS "Using TensorRT backend")
    find_package(CUDA REQUIRED)  # 查找 CUDA
    # TensorRT 路径配置（根据实际安装调整）
    # set(TensorRT_INCLUDE_DIRS /usr/include/x86_64-linux-gnu)
    # set(TensorRT_LIBRARY_DIRS /usr/lib/x86_64-linux-gnu)
    # link_directories(${TensorRT_LIBRARY_DIRS})
    
    # CUDA 编译参数（仅 TensorRT 模式需要）
    set(CMAKE_CUDA_ARCHITECTURES "87")
    set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
    set(CUDA_GEN_CODE "-gencode=arch=compute_87,code=sm_87")
    set(CUDA_NVCC_FLAGS "${CUDA_NVCC_FLAGS}  -std=c++17 -O3 -Xcompiler -fPIC -g -w ${CUDA_GEN_CODE}")
    enable_language(CUDA)  # 启用 CUDA 编译
    
    # TensorRT 源文件（含 CUDA 代码）
    set(BACKEND_SOURCES
        src/neural_net_detector/preprocess.cu  # CUDA 预处理
        src/neural_net_detector/postprocess.cu # CUDA 后处理
        src/neural_net_detector/infer.cpp      # TensorRT 推理实现
    )
    set(BACKEND_HEADERS
        include/armor_detector/neural_net_detector/preprocess.h
        include/armor_detector/neural_net_detector/postprocess.h
        include/armor_detector/neural_net_detector/infer.h  # TensorRT 头文件
    )
endif()

###########
## Build ##
###########
ament_auto_add_library(${PROJECT_NAME} SHARED
  # DIRECTORY src  # 公共源文件（如节点实现、工具类等）
  ${COMMON_SOURCES}  # 公共源文件
  ${BACKEND_SOURCES}  # 后端特定源文件
  ${BACKEND_HEADERS}  # 后端特定头文件
  ${COMMON_HEADERS}
  DIRECTORY src/traditional_detector
)

target_include_directories(${PROJECT_NAME} PUBLIC 
  include
  # src/rm_auto_aim/armor_detector/include/armor_detector
  ${OpenCV_INCLUDE_DIRS}
  ${G2O_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  hikSDK/include
)

# 后端特定头文件
if(USE_OPENVINO)
  target_include_directories(${PROJECT_NAME} PUBLIC 
    ${OpenVINO_INCLUDE_DIRS}
    src/rm_auto_aim/armor_detector/include/armor_detector
  )
else()
  target_include_directories(${PROJECT_NAME} PUBLIC 
    ${CUDA_INCLUDE_DIRS}
    ${TensorRT_INCLUDE_DIRS}
  )
endif()

## 链接库（公共 + 后端特定）
target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
  g2o_core
  g2o_stuff
  g2o_solver_csparse
  g2o_types_sba
  g2o_types_slam3d
  g2o_solver_dense
  fmt::fmt
  # 海康相机库（公共）
  FormatConversion
  MediaProcess
  MvCameraControl
  MVRender
  MvUsb3vTL
)

# 后端特定链接库
if(USE_OPENVINO)
  target_link_libraries(${PROJECT_NAME}
    ${OpenVINO_LIBRARIES}
    openvino::runtime
  )
else()
  target_link_libraries(${PROJECT_NAME}
    ${CUDA_LIBRARIES}
    nvinfer
    cudart
    nvonnxparser  # TensorRT ONNX 解析器
  )
endif()

## 海康 SDK 库路径（根据架构选择）
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(${PROJECT_NAME} PUBLIC hikSDK/lib/amd64)
  install(DIRECTORY hikSDK/lib/amd64/ DESTINATION lib)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(${PROJECT_NAME} PUBLIC hikSDK/lib/arm64)
  install(DIRECTORY hikSDK/lib/arm64/ DESTINATION lib)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}")
endif()

## 注册 ROS2 节点
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rps::auto_aim::ArmorDetectorNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Install ##
#############
ament_auto_package(
  INSTALL_TO_SHARE
  model  # 安装模型文件（.trt 或 .xml/.bin）
)