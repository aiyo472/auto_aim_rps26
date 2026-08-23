#include "rm_utils/math.hpp"

namespace rps{

GimbalPose getAngle(const Eigen::Vector3d &target_position,const double &shoot_speed){
    Eigen::Vector3d ypd;
    xyz_to_ypd(target_position,ypd);
    double target_yaw = ypd[0], target_pitch = ypd[1];
    double dis = std::sqrt(target_position.x() * target_position.x() + 
                            target_position.y() * target_position.y());
    double angle_fix = 0;
    if(abs(9.8 * dis * pow(cos(target_pitch), 2) / pow(shoot_speed, 2)
        - sin(target_pitch)) <= 1){
        angle_fix = 0.5 * (asin(9.8 * dis * pow(cos(target_pitch), 2) 
                                / pow(shoot_speed, 2) - sin(target_pitch)) 
                            + target_pitch);
    }else{
        // std::cout << std::string("\033[40;33;1;7m") + "[getAngle] Wrong distance in angle_fix" + "\033[0m" << std::endl;
    }
    target_pitch += angle_fix;

    return GimbalPose{target_yaw,target_pitch};
}




} // namespace rps

