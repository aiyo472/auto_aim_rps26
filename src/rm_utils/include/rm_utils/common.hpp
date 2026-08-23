

#ifndef RM_UTILS_COMMON_HPP_
#define RM_UTILS_COMMON_HPP_

#include <string>
#include <cmath>
#include <iostream>

namespace rps{
// 对于枚举类型，在此规范用 enum 来定义，而非 enum class
enum ArmorColor { 
    RED, 
    BLUE, 
    WHITE 
};

enum ArmorType { 
    SMALL, 
    LARGE, 
    BOTH,
    INVALID,
    OUTPOST_BASE,
};

const std::string ARMOR_TYPE_STR[4] = {"small", "large", "invalid", "outpost_base"};

enum ArmorsNum { 
    OUTPOST_3 = 3, 
    NORMAL_4 = 4
};

//TODO把这几个MODE统一用成这一个，不然太多了好狗屎
enum MODE
{
    SENTRY_MODE,
    INFANTRY_MODE,
    HERO_MODE
};

enum TrackerState
{
    LOST,
    DETECTING,
    TRACKING,
    TEMP_LOST,
};


enum MatchState
{
    MATCH_NONE,
    MATCH_SINGLE,
    MATCH_DOUBLE
};

struct ArmorPose{
    double x, y, z, orient_yaw;//xyz坐标系
    double yaw, pitch,distance;//陀螺仪坐标系
};


struct TrackedArmor
{
    int index_of_enemy; // 装甲板匹配到整车的次序(0123)       //这是个鸡毛阿//会了会了不是鸡毛
    double area; // 装甲板面积
    ArmorPose meas; // 测量值
    ArmorPose pri_e_A; // 装甲板模型下的预测值
    ArmorPose post_e_A;// 装甲板模型下的后验值
    ArmorPose pri_e_E; // 整车模型下的预测值
    ArmorPose post_e_E; // 整车模型下的后验值
};

enum ProgramStatus
{
    DIE, //自瞄程序中断 0
    ALIVE, //自瞄程序正常运行 1
    ATTACK //自瞄程序进入攻击模式 2
};

enum ROTATE{
    YAW_15_UP = 15 ,  // 朝上15度
    YAW_15_DOWN = -15 // 朝下15度
};

//用于存储目标装甲板的信息
struct TargetArmor
{
    int index;          //装甲板在整车中的次序
    double x;           //装甲板在odom_aim系下的x
    double y;           //装甲板在odom_aim系下的y
    double z;           //装甲板在odom_aim系下的z
    double yaw;         //装甲板坐标系相对于odom_aim系的yaw角
    double orientation_yaw; //装甲板yaw角度(-pi-pi)
    double abs_yaw_on_shoot_coord; // 装甲板相对于枪口坐标系下的yaw角度，正对枪口时为0 （-pi-pi)

    TargetArmor(const double &x = 0.0, 
                const double &y = 0.0, 
                const double &z = 0.0, 
                const double &yaw = 0.0, 
                const double &orientation_yaw = 0.0, 
                const double &abs_yaw_on_shoot_coord = 0.0){
        this->x = x;
        this->y = y;
        this->z = z;
        this->yaw = yaw;
        this->orientation_yaw = orientation_yaw;
        this->abs_yaw_on_shoot_coord = abs_yaw_on_shoot_coord;
    }

};

struct GimbalPose
{
    double yaw;
    double pitch;
    double roll;
    double timestamp;

    GimbalPose(double yaw = 0.0, double pitch = 0.0, double roll = 0.0,double timestamp = 0.0)
    {
        this->yaw = yaw;
        this->pitch = pitch;
        this->roll = roll;
        this->timestamp = timestamp;
    }

    //重载+
    friend GimbalPose operator+(const GimbalPose &gm1, const GimbalPose &gm2)
    {
        return {
            gm1.pitch + gm2.pitch,
            gm1.yaw + gm2.yaw,
            gm1.roll + gm2.roll,
            0.0 //TODO:换成当前时间戳
        };
    }

    //重载-
    friend GimbalPose operator-(const GimbalPose &gm1, const GimbalPose &gm2)
    {
        return {
            gm1.pitch - gm2.pitch,
            gm1.yaw - gm2.yaw,
            gm1.roll - gm2.roll,
            0.0 //TODO:换成当前时间戳
        };
    }

    friend std::ostream &operator<<(std::ostream &out, const GimbalPose &gm)
    {
        out << "[pitch : " << gm.pitch << ", yaw : " << gm.yaw << "]";
        return out;
    }

    float norm()
    {
        return sqrt(pow(this->pitch, 2) + pow(this->yaw, 2));
    }

};


// Armor size, Unit: m
// 装甲板两个灯条的长宽，用于pnp（适当调整使更接近真实角点）
inline constexpr double SMALL_ARMOR_WIDTH = 132.0 / 1000.0; // 135
inline constexpr double SMALL_ARMOR_HEIGHT = 55.0 / 1000.0; // 50
inline constexpr double LARGE_ARMOR_WIDTH = 230.0 / 1000.0; // 225
inline constexpr double LARGE_ARMOR_HEIGHT = 55.0 / 1000.0; // 50

// Armor size, Unit: m 
// 装甲板整体长宽，用于计算击打角度
inline constexpr double SMALL_ENTIRE_ARMOR_WIDTH = 135.0 / 1000.0; 
inline constexpr double SMALL_ENTIRE_ARMOR_HEIGHT = 125.0 / 1000.0; 
inline constexpr double LARGE_ENTIRE_ARMOR_WIDTH = 230.0 / 1000.0;
inline constexpr double LARGE_ENTIRE_ARMOR_HEIGHT = 125.0 / 1000.0; 

// 15 degree in rad
constexpr double FIFTTEN_DEGREE_RAD = 15 * M_PI / 180;


} // namespace rps

#endif
