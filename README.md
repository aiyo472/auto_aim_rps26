# 【RM2026】RPS前哨站15s速推+打车自瞄部分开源

## 项目亮点

- 在识别效果很差的情况下（远/传统）依然可以通过模型补偿还原前哨站模型
- 击打时机选择：第二块装甲板出现时即可击打，在全部高度装甲板均出现过一次后模型即刻收敛
- 单独判断前哨站旋转方向作为滤波器先验
- 根据兵种特点使用不同的选板方案
- 同时支持cv/net/cuda/openvino多种方案的识别器

## 简介/功能介绍

RPS战队全兵种前哨站完整代码+打车自瞄弹道解算、选板部分开源

由于本赛季规则改动，前哨站（Outpost）重建为三块高度不一样的装甲板。本模型基于之前赛季进行修改重构，哨兵机器人在赛场测试能够达到15s速推，且命中率80%+的前哨站击打效果，在岛上/岛下多点均有不错的击打效果。

## 测试结果

1.RPS vs 同济 八进四小能量机关25%防御增益，前哨血量加防御增益换算为1875,哨兵弹丸数量272-158, 命中率82.2%

![RPS vs SuperPower](open_source/RPS%20vs%20SuperPower%202.jpg)

![RPS vs SuperPower 2](open_source/RPS%20vs%20SuperPower.jpg)2.

🎥 **前哨站击打视频见：** [前哨站击打视频](open_source/77a9a566d4443b15fdf2155156fe50fd.mp4)

3.国赛自瞄效果展示

![步兵自瞄](open_source/步兵自瞄.png)

![英雄自瞄](open_source/英雄自瞄.png)

![国赛自瞄效果](open_source/3.jpg)

环境依赖

- Ubuntu 22.04 + ROS 2 Humble
- OpenCV、Eigen3、Sophus等
- 推理后端（二选一）：
  - **TensorRT 后端**：CUDA + TensorRT + cuDNN（GPU）
  - **OpenVINO 后端**：OpenVINO（CPU，NUC 等无独显平台）

完整依赖即安装方法见 [nx自瞄环境配置保姆级教程](open_source/nx自瞄环境配置保姆级教程/nx自瞄环境配置保姆级教程.md)，附上给队里入门小朋友写的小教程，可作为环境配置的参考

## 编译

#### onnx to trt （路径需自行修改）

```bash
trtexec --onnx=/home/rps/auto_aim/src/rm_auto_aim/armor_detector/model/aim0719.onnx --saveEngine=/home/rps/auto_aim/src/rm_auto_aim/armor_detector/model/aim0719.trt --fp16
```

#### 构建

```bash
cd auto_aim_rps26

# TensorRT 后端（默认，需 GPU）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# OpenVINO 后端（NUC 等 CPU 平台）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_OPENVINO=ON
```

> 也可直接执行仓库根目录的 [build.sh](build.sh)。

## 运行（默认运行前哨站测试视频）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 启动项目
ros2 launch rm_vision_bringup vision_bringup.launch.py
```

可以在launch文件自行选择切换成仿真进行测试，特别鸣谢高源学长初创后人修改的识别消息模拟部分

## 原理介绍与理论支持分析

### 旋转方向判断

由于前哨站仅有两种转速：+0.8pi rad/s 和 -0.8pi rad/s ，我们认为只要判断出前哨站旋转方向，就可以获得其固定的旋转速度。获得固定的速度之后将其作为卡尔曼的先验丢入滤波器，可以加速模型收敛。

这里借鉴了哈工大能量机关开源中的 `calDirection()` 方法判断：

1. 收集 m 帧连续的 `orient_yaw` 数据
2. 比较间隔 n 帧间的角度变化量
3. 统计顺时针、逆时针、稳定三种情况的票数
4. 票数最多的方向即为旋转方向

![解算出的装甲板朝向角 orient\_yaw](open_source/outpost_orient_yaw.png)

**前哨站逆时针旋转（俯视）下的装甲板朝向角 orient\_yaw曲线图**

![解算出的装甲板朝向角 orient\_yaw](open_source/outpost_orient_yaw_2.png)

**前哨站顺时针旋转（俯视）下的装甲板朝向角 orient\_yaw曲线图**

可见，对于旋转的装甲板，orient\_yaw有递增，递减，阶跃三种状态，针对变量的三种状态，代码中分别设置了anti,clockwise,jump三个变量使用投票法，anti和clockwise可以记录出现次数作为判断旋转方向的依据，jump的情况认为出现大角度阶跃，无法和异常值区分开，所以这里将jump简单区分不计入投票。在anti与clockwise中选出得分最多的一项作为最终旋转方向

考虑到距离较远，在观测时可能会有较大的观测噪声扰动，因此间隔几个数值取差值，保证大趋势为递增/递减即可判断。

### 目标选择

在测试条件中，之前出现过瞄准装甲板但莫名切换到其他路过车辆上的bug，装甲板消失时间过长会触发切换目标逻辑，由于处理与打车不同，因此在识别端添加小补丁，为前哨站写了单独的击打选择，在滤波器中保留有前哨站信息时不对其他车辆进行追踪，傻瓜方式简单的防止切换。

## 系统架构

```
┌─────────────┐   图像   ┌──────────────────┐   Armors    ┌──────────────────┐
│  海康相机    │ ───────▶ │  armor_detector   │ ──────────▶ │  armor_tracker   │
│ hikcamera   │          │   装甲板识别       │             │   目标跟踪与预测   │
└─────────────┘          └──────────────────┘             └────────┬─────────┘
                                                                    │ TrackerTarget
                                                                    ▼
┌─────────────┐   串口   ┌──────────────────┐   SendData   ┌──────────────────┐
│  电控系统    │ ◀──────▶ │  rm_serial_driver │ ◀────────── │  rm_angle_solver │
│ (裁判系统)   │          │    串口通信       │             │    弹道解算       │
└─────────────┘          └──────────────────┘             └──────────────────┘
```

## 数据流

1. **armor\_detector**：从海康相机采图，识别装甲板，发布 `/detector/armors`（`auto_aim_interfaces::msg::Armors`）。
2. **armor\_tracker**：订阅识别结果，进行目标选择与运动预测（EKF / 前哨站模型），发布 `/tracker/target`（`TrackerTarget`）。
3. **rm\_angle\_solver**：订阅跟踪目标，解算云台开火角度，发布 `SendData`。
4. **rm\_serial\_driver**：将解算结果通过串口发送给电控，并接收电控回传的机器人状态（`RecieveData`）。

## 目录结构及文件用途说明

```
auto_aim_rps26/
├── src/
│   ├── auto_aim_interfaces/        # 自瞄系统自定义消息（Armor、Target、TrackerTarget 等）
│   ├── rm_interfaces/              # 哨兵上与导航/决策系统通信的自定义消息
│   ├── rm_utils/                   # 通用工具库（滤波器、角度优化、轨迹补偿等）
│   ├── rm_auto_aim/                # 自瞄核心功能（元包）
│   │   ├── rm_auto_aim/            # 元包（聚合以下子包）
│   │   ├── armor_detector/         # 装甲板识别
│   │   ├── armor_tracker/          # 目标跟踪与运动预测
│   │   └── rm_angle_solver/        # 弹道解算与云台控制
│   ├── rm_serial_driver/           # 串口通信
│   ├── rm_gimbal_description/      # 云台 URDF 模型与坐标系定义
│   ├── rm_vision_bringup/          # 启动配置
│   └── filter_test/                # 自定义测试 / 仿真数据源
├── open_source/                    # 开源参考资料
├── build.sh                        # 构建脚本
└── README.md
```

## 项目缺陷

本赛季哨兵上部署的nuc拼尽全力运行了4个相机2个雷达，自瞄仅能部署算力要求比较低的传统方案，而测试发现对前哨站的识别效果差，也许是场上未能发挥出测试时的效果的原因之一

旋转方向判断方法容易对静止的前哨站产生方向误判，本赛季在场上击打静止前哨使用的是电控的标志位

## 未来优化方向

1. **优化标定方式**：当前相机内外参以及云台到相机的外参（odom\_aim2camera）依赖手动标定，标定误差会直接传导至弹道解算。可引入自动标定程序，降低标定误差、提升部署效率。
2. **远距离识别优化**：当前模型在3-5m距离内达到最好效果，当距离变远时，识别噪声变大导致数据质量变差，可尝试引入图像去噪方法，提升识别效果。

## 致谢

这是本人第一次写开源项目，放出了RPS26自瞄仓库的小小一部分，并没有非常高深复杂的算法，只是调试和验证后的的成果呈现，如果对任何方面有疑惑或提出建议都欢迎与我讨论。

赛季初视觉留队的队员加上我只有3个，一个是被我求回来的，另一个要工作很快就离队了，本人因为没人愿意干/看起来不太容易跑等一系列原因被推成了视觉组长。后面我和王檄两个人在组里做山一样多的活累得要死，到今天带着新人一共有9个视觉成员一起走完国赛，感谢王檄同学陪我走完26赛季，没他我拉不起视觉组，也感谢视觉组本赛季的所有付出的成员。我是国赛过洞和哨兵的自瞄，分区赛和之前什么都调，赛外负责符、英雄瞄、新赛季代码迭代等研发，来自视觉瞄符组。为自己的项目做了非常多的努力，很难过在国赛场上有车因为非技术因素自瞄效果很差，可能因为某些车的自瞄还看的过去，最后的意外地在官方数据里占了一个“好”位置，我幸运也惭愧。谨以此项目，纪念26赛季。

感谢自瞄组王檄，王语欣，梁言，徐祎飞的贡献，本项目的神经网络推理部分由王檄完成，感谢之前赛季视觉组学长学姐们对我的帮助，没有他们自瞄不是现在的自瞄。

## 参考致谢

\[1] 陈君. rm\_vision\[EB/OL]. GitHub, (2023)\[2026-08-12]. <https://github.com/chenjunnn/rm_vision>.

\[2] 中南大学FYT视觉组. FYT2024\_vision\[CP/OL]. GitHub, (2024)\[2026-08-12]. <https://github.com/CSU-FYT-Vision/FYT2024_vision>.

\[3] 辽宁科技大学COD战队(COD\_Vision). SentryAutoAim\[CP/OL]. Gitee, (2026)\[2026-08-12]. <https://gitee.com/ustl-cod/sentry-auto-aim>.

\[4] zmsbruce(哈尔滨工业大学竞技机器人队视觉组). rm\_power\_rune\[CP/OL]. GitHub, (2023)\[2026-08-12]. <https://github.com/zmsbruce/rm_power_rune>.

\[5] SnocrashWang(西北工业大学WMJ战队). WMJAimer\[CP/OL]. GitHub, (2023)\[2026-08-12]. <https://github.com/SnocrashWang/WMJAimer>.

\[6] julyfun(上海交通大学RoboMaster战队). rm.cv.fans\[CP/OL]. GitHub, (2024)\[2026-08-12]. <https://github.com/julyfun/rm.cv.fans>.

##通讯

qq:2529137384
