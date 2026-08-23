#!/bin/bash

# 编译7个包

# colcon build --packages-select rm_vision_bringup hik_camera armor_detector armor_tracker auto_aim_interfaces rm_angle_solver rm_serial_driver rm_auto_aim rm_gimbal_description buff  rm_interfaces --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release


#colcon build --packages-select rm_vision_bringup hik_detector armor_tracker auto_aim_interfaces  rm_serial_driver rm_auto_aim rm_gimbal_description filter_test  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release 

## nuc编译用这个
#colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_OPENVINO=ON 

#符编译用这个（如果不开openvino）
# colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_OPENVINO_RUNE=OFF


