std_msgs/Header header
string id
string type # "large" or "small"
int32 armors_num
float64 dt
float64 lost_time
# ArmorInfo odd_armor # 奇数装甲板
# ArmorInfo even_armor # 偶数装甲板
EnemyInfo enemy
int32 match_state # 0: not matched, 1: matched single, 2: matched double
