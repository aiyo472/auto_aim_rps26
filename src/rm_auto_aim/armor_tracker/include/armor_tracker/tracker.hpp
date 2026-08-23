#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

#include <string>
// ROS
#include "rclcpp/rclcpp.hpp"
#include <angles/angles.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include "rm_utils/common.hpp"
#include "rm_utils/math.hpp"
#include "rm_utils/pnp_solver.hpp"
#include "rm_utils/angle_optimizer.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "armor_detector/armor.hpp"
#include "armor_tracker/motion/outpost_model.hpp"
// #include "armor_tracker/motion/enemy_model.hpp"
// #include "armor_tracker/motion/accelerator_model.hpp"
#include "armor_detector/armor_pose_estimator.hpp"

namespace rps::auto_aim
{

// using namespace rps::auto_aim::ArmorsNum;
class Tracker
{
public:
    using Armors = auto_aim_interfaces::msg::Armors;
    using Armor = auto_aim_interfaces::msg::Armor;
    Tracker();
    ~Tracker();

    void removeZeroPointArmors(auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg);
    
    bool findTrackedArmor(const auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg,const bool& tracked_state);
    bool updateTrackedArmor(const auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg);
    void pushTrakcer(const bool& success);
    
    // std::unique_ptr<EnemyModel> enemy_model;
    std::unique_ptr<OutpostModel> outpost_model;
    // std::unique_ptr<AcceleratorModel> accelerator_model;
    std::unique_ptr<PnPSolver> pnp_solver_;
        
    //pnp参数
    std::vector<cv::Point3f> small_pts_pnp_;
    std::vector<cv::Point3f> large_pts_pnp_; 
    std::vector<OptimizeObject> optimize_object_;
    std::unique_ptr<AngleOptimizer> angle_optimizer_;
    std::unique_ptr <ArmorPoseEstimator> armor_pose_estimator_;
    bool use_ba_;
    Eigen::Matrix3d camera_matrix_;

    MatchState match_state;
    std::string trackered_enemy_id;                 // 跟踪的装甲板id
    ArmorsNum enemy_armor_num;                      // 跟踪目标的装甲板数量
    std::string trackered_armor_type;               // 跟踪的装甲板类型 "large" or "small"
    std::vector<TrackedArmor> tracked_armors;       // 追踪到的装甲板
    bool changed_tracked_armor;                     // 是否更换了追踪的装甲板
    double change_armor_thres;                      // 更换装甲板的时间阈值
    double lost_count;                                 // 装甲板丢失计数

    double shoot_speed;
    GimbalPose gimbal_pose;
    double dt;

private:
    bool isZeroVector(const Eigen::VectorXd& vector, double epsilon = 1e-10) ;
    double orientationToYaw(const geometry_msgs::msg::Quaternion & q);

    template <typename T>
    void updateTrackerState(T& model,bool matched);

};

} // namespace rps::auto_aim
#endif // ARMOR_PROCESSOR__TRACKER_HPP_