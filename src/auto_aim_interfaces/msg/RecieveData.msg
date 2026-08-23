std_msgs/Header header
float32 pitch
float32 yaw
float32 roll
float32 shoot_speed
int32 current_color      # 0: red, 1: blue
int32 game_state
int32 on_shoot
float32 shoot_frequency
###### 哨兵专有 ######
float32 big_yaw
# int32 enemies_blood_0 #26赛季不从电控端获取敌人血量，雷达万一可能发过来再用
# int32 enemies_blood_1
# int32 enemies_blood_2
# int32 enemies_blood_3
# int32 enemies_blood_4
# int32 enemies_blood_5
# int32 enemies_outpost
int32 another_priority 
int32 game_progress
int32 game_type
int32 if_attack_engineer
####################
int32 mode # 用于区分自瞄还是大符模式

