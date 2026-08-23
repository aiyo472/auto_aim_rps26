# armor_tracker_node
- [armor\_tracker\_node](#armor_tracker_node)
  - [armor\_tracker](#armor_tracker)
    - [energy model 🏄🏻](#energy-model-)
    - [outpost model 🏄🏻‍♂️](#outpost-model-️)

## armor_tracker
选择跟踪目标，更新不同运动模型进行预测


### energy model 🏄🏻
整车运动模型  
通过EKF模型进行预测，状态量为  
车中心坐标及速度 xc, v_xc, yc, v_yc  
装甲板高度及速度 za, v_za  
装甲板朝向角及速度yaw, v_yaw
r1, r2, dz
### outpost model 🏄🏻‍♂️
前哨站运动模型




















  