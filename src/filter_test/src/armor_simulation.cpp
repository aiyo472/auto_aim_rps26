#include "filter_test/armor_simulation.hpp"

ArmorSimulation::ArmorSimulation(const rclcpp::NodeOptions & options) 
: Node("armor_simulation", options) {

    mode = this->declare_parameter<std::string>("mode","standard");
    publish_rate = this->declare_parameter<int>("publish_rate", 10);
    using_noise = this->declare_parameter<bool>("using_noise", true);
    linear_limit = this->declare_parameter<double>("linear_limit", 3.0);
    angle_limit = this->declare_parameter<double>("angle_limit", 2 * M_PI);

    // 运动限制
    linear_speed_limit = this->declare_parameter<double>("linear_speed_limit", 1.0);
    angle_speed_limit = this->declare_parameter<double>("angle_speed_limit", 8.0);

    // 加速度参数
    linear_acc = this->declare_parameter<double>("linear_acceleration", 0.1);
    angle_acc = this->declare_parameter<double>("angular_acceleration", M_PI_4 / 2.0);
    
    // 初始状态
    x = this->declare_parameter<double>("initial_state.x", 2.0);
    y = this->declare_parameter<double>("initial_state.y", -2.0);
    yaw = this->declare_parameter<double>("initial_state.yaw", 0.0);
    x_v = this->declare_parameter<double>("initial_state.x_velocity", 0.0);
    y_v = this->declare_parameter<double>("initial_state.y_velocity", 0.0);
    yaw_v = this->declare_parameter<double>("initial_state.yaw_velocity", 5.0);
    x_a = this->declare_parameter<double>("initial_state.x_acceleration", 0.0);
    y_a = this->declare_parameter<double>("initial_state.y_acceleration", 0.0);
    yaw_a = this->declare_parameter<double>("initial_state.yaw_acceleration", 0.0);
    
    // 几何参数
    z1 = this->declare_parameter<double>("geometry.z1", 0.3);
    z2 = this->declare_parameter<double>("geometry.z2", 0.2);
    r1 = this->declare_parameter<double>("geometry.r1", 0.25);
    r2 = this->declare_parameter<double>("geometry.r2", 0.35);

     // 初始化随机数生成器
    random_engine_ = std::mt19937(std::random_device{}());
    noise_distribution_ = std::normal_distribution<double>(0.0, 0.02); // 均值为0，标准差为0.02

    // 初始化last_t
    last_t = this->now();
    position_marker_.ns = "position_";
    position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
    position_marker_.color.a = 1.0;
    position_marker_.color.r = 0.0;
    position_marker_.color.g = 1.0;
    position_marker_.color.b = 1.0;
    armor_marker_.ns = "armors_";
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
    armor_marker_.scale.x = 0.03;
    armor_marker_.scale.y = 0.135;
    armor_marker_.scale.z = 0.1;
    armor_marker_.color.a = 1.0;
    armor_marker_.color.g = 0.5;
    armor_marker_.color.b = 1.0;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);
  
    marker_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>("/simulation/marker", 10);

    // 创建发布者
    sim_pub_ = this->create_publisher<filter_test::msg::Simulation>(
      "/armor_simulation", rclcpp::SensorDataQoS());

    armor_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
      "/detector/armors", rclcpp::SensorDataQoS());

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/simulation/image", rclcpp::SensorDataQoS());
    // 初始化定时器
    timer_1_ = this->create_wall_timer(
      1000ms / publish_rate, std::bind(&ArmorSimulation::publishSimulation, this));

    // 创建tf2的缓冲区
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    // 在调用waitForTransform之前创建定时器接口，
    // 以避免tf2_ros::CreateTimerInterfaceException异常
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
            this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);// 设置定时器接口
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);// 创建tf2的转换监听器

    // 构造相机内参矩阵 K
    K_ << 1749.23969217601, 0.660368480658370, 711.302879207889,
        0, 1748.77539275011, 562.465887239595,
        0, 0, 1;
  }
void ArmorSimulation::addNoiseToPose(auto_aim_interfaces::msg::Armor &armor) {
    if (using_noise) {
        armor.pose.position.x += noise_distribution_(random_engine_);
        armor.pose.position.y += noise_distribution_(random_engine_);
        armor.pose.position.z += noise_distribution_(random_engine_);
    }
}

void ArmorSimulation::publishSimulation() {
    rclcpp::Time target_time = this->now();
  if (!tf2_buffer_->canTransform("odom_aim", "camera_optical_frame", tf2::TimePointZero)) {
      RCLCPP_WARN(this->get_logger(), "No transform available from odom_aim to camera_optical_frame");
      return;
  }
  try 
  {
    auto odom_aim_to_gimbal = tf2_buffer_->lookupTransform(
            "odom_aim", "camera_optical_frame", target_time,
            rclcpp::Duration::from_seconds(0.01));
            
    auto msg_q = odom_aim_to_gimbal.transform.rotation;
    //TODO:有没有考虑平移矩阵？
    tf2::Quaternion tf_q;
    tf2::fromMsg(msg_q, tf_q);
    tf2::Matrix3x3 tf2_matrix = tf2::Matrix3x3(tf_q);
    imu_to_camera_ << tf2_matrix.getRow(0)[0], tf2_matrix.getRow(0)[1], tf2_matrix.getRow(0)[2],
            tf2_matrix.getRow(1)[0], tf2_matrix.getRow(1)[1], tf2_matrix.getRow(1)[2],
            tf2_matrix.getRow(2)[0], tf2_matrix.getRow(2)[1], tf2_matrix.getRow(2)[2];
    // std::cout<<"imu_to_camera_: "<<std::endl;
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR(this->get_logger(), "Transform failed: %s", ex.what());
    RCLCPP_WARN(this->get_logger(), "Transform unavailable. TF tree: %s", tf2_buffer_->allFramesAsString().c_str());
    return;
}
    filter_test::msg::Simulation sim_msg;
    
    rclcpp::Time now = this->now();
    rclcpp::Duration dt_duration = now - last_t; // 计算时间差
    double dt = std::min(dt_duration.seconds(), 1.); // 将时间差转换为秒并取最小值
    // std::cout<<"dt: "<<dt<<std::endl;
    last_t = now;

    // // 创建随机数引擎和分布对象
    // static std::random_device rd;  // 用于获取随机种子
    // static std::mt19937 gen(rd()); // 使用Mersenne Twister算法生成随机数
    // static std::uniform_real_distribution<> dis(-5.0, 5.0); // 定义均匀分布范围为-5到5

    // // 引入随机数生成器
    // static std::random_device rd_;
    // static std::mt19937 gen_(rd_());
    // static std::uniform_real_distribution<> dis_prob(0.0, 1.0); // 生成0到1之间的均匀分布随机数

    x += x_v * dt + 0.5 * x_a * dt * dt;
    y += y_v * dt + 0.5 * y_a * dt * dt;
    yaw += yaw_v * dt + 0.5 * yaw_a * dt * dt;
    x_v += x_a * dt;
    y_v += y_a * dt;
    yaw_v += yaw_a * dt; 

    auto_aim_interfaces::msg::Armors armors_msg;
    armor_marker_.header.stamp = sim_msg.armors.header.stamp = this->now();;
    armor_marker_.header.frame_id = sim_msg.armors.header.frame_id = "odom_aim";
    armors_msg.header = sim_msg.armors.header;
    marker_array_.markers.clear();
    armor_marker_.id = 0;

    //发布可见装甲板位姿
    //普通四轮车
    if(mode=="standard"){
      for (size_t i = 0; i < 4; i++)
      {
          //计算4个装甲板位姿
          auto_aim_interfaces::msg::Armor armor;
          double armor_yaw;
          armor_yaw = yaw + i * M_PI_2;
          double r = i % 2 == 0 ? r1 : r2;
          double armor_x = x - cos(armor_yaw) * r ;
          double armor_y = y - sin(armor_yaw) * r ;
          double armor_z = i % 2 == 0 ? z1 : z2;
          armor.pose.position.x = armor_x;
          armor.pose.position.y = armor_y;
          armor.pose.position.z = armor_z;
          if(!using_noise){  
            addNoiseToPose(armor);
          }
          

          tf2::Quaternion q;
          q.setRPY(0, 0.26, angles::normalize_angle(armor_yaw));
          armor.pose.orientation = tf2::toMsg(q);
        
          // std::pair<double, double> vector_center = {x,y};
          // std::pair<double, double> vector_armor = {x - armor_x, y - armor_y};
          // double distance_armor = sqrt(vector_armor.first * vector_armor.first + vector_armor.second * vector_armor.second);
          // double distance_center = sqrt(vector_center.first * vector_center.first + vector_center.second * vector_center.second);
          // double abs_angle = (acos((vector_center.first * vector_armor.first + vector_center.first * vector_armor.second) / 
          // distance_armor * distance_center))/M_PI*180;
          // std::cout << "angle: " << abs_angle << std::endl;
          // //判断装甲板是否在可见角度范围内
          // if(abs_angle < 40){
          // std::cout<<"abs(R2D(normalize_angle(armor_yaw - atan2(y, x)))) :"<<abs(R2D(normalize_angle(armor_yaw - atan2(y, x)))) <<std::endl;
          
          if( abs(rps::R2D(angles::normalize_angle(armor_yaw - atan2(y, x)))) < 60){
          // if(angles::normalize_angle(armor_yaw) < M_PI_4 * 1.5 && angles::normalize_angle(armor_yaw) > - M_PI_4 * 1.5){
              // std::cout<<"发布装甲板！！！"<<std::endl;
              armor.type = "small";
              armor.priority = 1;
              armor.number = "4";
              armor.detected_points = 
                calculateArmorCorners(armor,armor_yaw,0.26);
              armors_msg.armors.push_back(armor);
              sim_msg.armors.armors.push_back(armor);
              // RCLCPP_INFO(this->get_logger(), "第%ld个装甲板,x: %f,y: %f,z: %f,armor_yaw: %f", i, armor.pose.position.x,
              //                                                                                   armor.pose.position.y,
              //                                                                                   armor.pose.position.z,
              //                                                                                   armor_yaw);
          }

          armor_marker_.id++;
          armor_marker_.pose = armor.pose;        
          q.setRPY(0, 0.26, angles::normalize_angle(armor_yaw));
          armor_marker_.pose.orientation = tf2::toMsg(q);
          marker_array_.markers.emplace_back(armor_marker_);
      }
    }else if(mode=="outpost"){
      //前哨站
      // z1 = 1.416;   //车在台阶下时地面到前哨站最低装甲板的纵坐标   //很遗憾，车车不会抬头，看不见前哨，，，
      for (size_t i = 0; i < 3; i++)
      {
          auto_aim_interfaces::msg::Armor armor;
          double armor_yaw = yaw + i * 2* M_PI / 3;
          double r = 0.2765;
          double armor_z = z1;
          if(i == 1)  armor_z+=0.1;
          if(i == 2)  armor_z-=0.1;
          //TODO: 更改噪声方式
            double armor_x = x - cos(armor_yaw) * r ;
            double armor_y = y - sin(armor_yaw) * r ;
            armor.pose.position.x = armor_x;
            armor.pose.position.y = armor_y;
            armor.pose.position.z = armor_z;
          if(using_noise){
            addNoiseToPose(armor);
          }


          tf2::Quaternion q;
          q.setRPY(0, -0.26, angles::normalize_angle(armor_yaw));
          armor.pose.orientation = tf2::toMsg(q);

          if(angles::normalize_angle(armor_yaw) < M_PI_4 * 1.2  && 
              angles::normalize_angle(armor_yaw) > - M_PI_4 * 1.2 ){
            armor.type = "small";
            armor.priority = 2;
            armor.number = "outpost";
            armor.detected_points = 
                calculateArmorCorners(armor,armor_yaw,-0.26);
            armors_msg.armors.push_back(armor);
            sim_msg.armors.armors.push_back(armor);
            // RCLCPP_INFO(this->get_logger(), 
            // "第%ld个装甲板,x: %f,y: %f,z: %f,armor_yaw: %f", 
            //                           i, 
            //                           armor.pose.position.x,
            //                           armor.pose.position.y,
            //                           armor.pose.position.z,
            //                           armor_yaw);
          }


          armor_marker_.id++;
          armor_marker_.pose = armor.pose;        
          q.setRPY(0, -0.26, angles::normalize_angle(armor_yaw));//弧度制
          armor_marker_.pose.orientation = tf2::toMsg(q);
          marker_array_.markers.emplace_back(armor_marker_);
      }
    }else{
      RCLCPP_INFO(this->get_logger(), "mode error");
    }

  // 绘制检测点图像
  if (!armors_msg.armors.empty()) {
    cv::Mat visualization_image_(1080, 1440, CV_8UC3, cv::Scalar(50, 30, 30));
    // 遍历所有装甲板的检测点
    for (const auto& armor : armors_msg.armors) {
      // 绘制装甲板的检测点
      if(armor.detected_points.size() != 6 ||  armor.detected_points.empty()) 
      {
        continue;
        RCLCPP_INFO(this->get_logger(), "armor.detected_points wrong!");
      }
      for (const auto& point : armor.detected_points) 
      {
        // 确保点在图像范围内
        if (point.x >= 0 && point.x < visualization_image_.cols && 
            point.y >= 0 && point.y < visualization_image_.rows) 
        {
          // 绘制点（绿色）
          cv::circle(visualization_image_, 
                    cv::Point(static_cast<int>(point.x), static_cast<int>(point.y)),
                    3, cv::Scalar(0, 255, 0), -1);
          cv::putText(visualization_image_, 
                      std::to_string(&point - &armor.detected_points[0]),
                      cv::Point(static_cast<int>(point.x) + 5, static_cast<int>(point.y) - 5),
                      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
        }
      }
        
        // 如果有至少两个点，绘制连线形成轮廓
        for (size_t i = 0; i < armor.detected_points.size(); i++) {
            size_t next_i = (i + 1) % armor.detected_points.size();
            cv::Point pt1(static_cast<int>(armor.detected_points[i].x),
                          static_cast<int>(armor.detected_points[i].y));
            cv::Point pt2(static_cast<int>(armor.detected_points[next_i].x),
                          static_cast<int>(armor.detected_points[next_i].y));
            
            // 确保点在图像范围内
            if (pt1.x >= 0 && pt1.x < visualization_image_.cols && 
                pt1.y >= 0 && pt1.y < visualization_image_.rows &&
                pt2.x >= 0 && pt2.x < visualization_image_.cols && 
                pt2.y >= 0 && pt2.y < visualization_image_.rows) {
                // 绘制连线（蓝色）
                cv::line(visualization_image_, pt1, pt2, cv::Scalar(255, 255, 255), 1);
            }
            else{
              // RCLCPP_INFO(this->get_logger(), "仿真模拟点不在图像范围内");
            }
        }
    }
    
    // 添加坐标轴指示
    cv::putText(visualization_image_, "Simulation View", 
                cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1, 
                cv::Scalar(255, 255, 255), 2);
    
    // 转换为ROS图像消息并发布
    sensor_msgs::msg::Image::SharedPtr img_msg = 
        cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", visualization_image_).toImageMsg();
    img_msg->header.stamp = this->now();
    img_msg->header.frame_id = "camera_optical_frame";
    image_pub_->publish(*img_msg);
}


    
    sim_msg.position.x = x;
    sim_msg.position.y = y;
    sim_msg.position.z = z1;
    sim_msg.velocity.x = x_v;
    sim_msg.velocity.y = y_v;
    // sim_msg.yaw = angles::normalize_angle(yaw);
    sim_msg.yaw = yaw;
    sim_msg.v_yaw = yaw_v;
    sim_msg.dz = z2 - z1;
    sim_msg.radius_1 = r1;
    sim_msg.radius_2 = r2;

    position_marker_.header = sim_msg.armors.header;
    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = x;
    position_marker_.pose.position.y = y;
    position_marker_.pose.position.z = (z1+z2)/2;
    if(mode == "outpost")     position_marker_.pose.position.z = z1+0.1;

    auto armors_msg_ptr = std::make_shared<auto_aim_interfaces::msg::Armors>(armors_msg);
    removeZeroPointArmors(armors_msg_ptr);

    sim_pub_->publish(sim_msg);
    armor_pub_->publish(*armors_msg_ptr);
    marker_array_.markers.emplace_back(position_marker_);
    marker_array_.markers.emplace_back(armor_marker_);
    marker_pub_->publish(marker_array_);

    
    // //整车模型运动控制
    // if(abs(x) > linear_limit){
    //     x_a += (x_v > 0 ? -1 : 1) * 0.1;
    // }
    // if(abs(y) > linear_limit){
    //     y_a += (y_v > 0 ? -1 : 1) * 0.1;
    // }
    // if(abs(yaw_v) > angle_speed_limit){
    //     yaw_a += (yaw_v > 0 ? -1 : 1) * 0.5;
    // }
    
  // 角速度限制
  if((abs(x_v) > linear_speed_limit) && linear_speed_limit != -1) { 
      RCLCPP_INFO(this->get_logger(), "限制x轴速度: %.3f -> %.3f", x_v, x_v / abs(x_v) * linear_speed_limit);
      x_v = x_v / abs(x_v) * linear_speed_limit;
  }
  if((abs(y_v) > linear_speed_limit) && linear_speed_limit != -1) { 
      RCLCPP_INFO(this->get_logger(), "限制y轴速度: %.3f -> %.3f", y_v, y_v / abs(y_v) * linear_speed_limit);
      y_v = y_v / abs(y_v) * linear_speed_limit;
  }   
  // if((abs(yaw_v) > angle_speed_limit) && angle_speed_limit != -1) { 
  //     RCLCPP_INFO(this->get_logger(), "限制角速度: %.3f -> %.3f", yaw_v, yaw_v / abs(yaw_v) * angle_speed_limit);
  //     yaw_v = yaw_v / abs(yaw_v) * angle_speed_limit;
  // }    

  // 位置过大时开始刹车并反向运动
  if((abs(x) > linear_limit) && linear_limit != -1) { 
      RCLCPP_INFO(this->get_logger(), "x位置超限 (%.3f > %.3f)，施加反向加速度: %.3f", abs(x), linear_limit, - x / abs(x) * linear_acc);
      x_a = - x / abs(x) * linear_acc;
  }
  if((abs(y) > linear_limit) && linear_limit != -1) { 
      RCLCPP_INFO(this->get_logger(), "y位置超限 (%.3f > %.3f)，施加反向加速度: %.3f", abs(y), linear_limit, - y / abs(y) * linear_acc);
      y_a = - y / abs(y) * linear_acc;
  }   
  if((abs(yaw) > angle_limit) && angle_limit != -1) { 
      RCLCPP_INFO(this->get_logger(), "角度位置超限 (%.3f > %.3f)，施加反向角加速度: %.3f", abs(yaw), angle_limit, - yaw / abs(yaw) * angle_acc);
      yaw_a = - yaw / abs(yaw) * angle_acc;
  }  
    // if(abs(last_v_yaw - yaw_v) > 1){
    //   RCLCPP_ERROR_STREAM(this->get_logger(), "error" + std::to_string(dt));
    // }
    // if(abs(yaw) > angle_limit) yaw = 0;    
    last_v_yaw = yaw_v;

  }
std::array<geometry_msgs::msg::Point, 6> 
                ArmorSimulation::calculateArmorCorners(
                auto_aim_interfaces::msg::Armor& armor, 
                double& armor_yaw,
                double armor_pitch)
{
  // std::cout<<"calculateArmorCorners"<<std::endl;
  // 装甲板本地坐标系下的六个点
  std::vector<cv::Point3f> local_corners = {
      cv::Point3f
        (0, rps::SMALL_ARMOR_WIDTH / 2.0F, -rps::SMALL_ARMOR_HEIGHT / 2.0F),  // 左下
      cv::Point3f
        (0, rps::SMALL_ARMOR_WIDTH / 2.0F, 0),                                // 左中
      cv::Point3f
        (0, rps::SMALL_ARMOR_WIDTH / 2.0F, rps::SMALL_ARMOR_HEIGHT / 2.0F),   // 左上
      cv::Point3f
        (0, -rps::SMALL_ARMOR_WIDTH / 2.0F, rps::SMALL_ARMOR_HEIGHT / 2.0F),  // 右上
      cv::Point3f
        (0, -rps::SMALL_ARMOR_WIDTH / 2.0F, 0),                               // 右中
      cv::Point3f
        (0, -rps::SMALL_ARMOR_WIDTH / 2.0F, -rps::SMALL_ARMOR_HEIGHT / 2.0F)  // 右下
  };
  //将装甲板位姿从odom_aim坐标系转换到相机坐标系
  geometry_msgs::msg::PoseStamped armor_pose_stamped;
  armor_pose_stamped.header.frame_id = "odom_aim";
  armor_pose_stamped.header.stamp = armor_marker_.header.stamp;
  armor_pose_stamped.pose = armor.pose;
  
  geometry_msgs::msg::PoseStamped camera_armor_pose_stamped;
  try
  {
      tf2_buffer_->transform(armor_pose_stamped, camera_armor_pose_stamped, "camera_optical_frame");  
  }
  catch (tf2::TransformException &ex)
  {
      RCLCPP_ERROR(this->get_logger(), "Failed to transform armor pose: %s", ex.what());
  }
  // tf2::Quaternion q;
  // q.setRPY(0, armor_pitch, armor_yaw);
  // tf2::Transform transform(q, tf2::Vector3(armor_pose.position.x, 
  //                                         armor_pose.position.y, 
  //                                         armor_pose.position.z));
  
  // for (size_t i = 0; i < 4; i++) {
  //   tf2::Vector3 world_corner = transform * local_corners[i];
  //   corners[i].x = world_corner.x();
  //   corners[i].y = world_corner.y();
  //   corners[i].z = world_corner.z();
  // }
  rps::OptimizeObject obj;
  obj.obj_points = local_corners;
  obj.pose = cv::Point3f(camera_armor_pose_stamped.pose.position.x,
              camera_armor_pose_stamped.pose.position.y,
              camera_armor_pose_stamped.pose.position.z);
  obj.yaw = armor_yaw;
  // obj.pitch = armor.number == "outpost" ? -15 * CV_PI / 180 : 15 * CV_PI / 180;
  obj.pitch = armor_pitch;
  obj.roll = 0;

  std::vector<cv::Point2f> reproject_points =  calReprojectionPoints(obj,imu_to_camera_, K_);
  std::array<geometry_msgs::msg::Point, 6> corners;
  for(size_t i = 0; i < corners.size(); i++)
  {
    if (reproject_points[i].x < 0 && reproject_points[i].x > 1440 && 
        reproject_points[i].y < 0 && reproject_points[i].y > 1080) 
    {
      corners = {};
      std::cout<<"超框了，整个板都不要！"<<std::endl;
      break;
    }
    corners[i].x = reproject_points[i].x;
    corners[i].y = reproject_points[i].y;
    
  }
  // std::cout<<"corners"<<corners.size()<<std::endl;
  return corners;
}
void ArmorSimulation::removeZeroPointArmors(auto_aim_interfaces::msg::Armors::SharedPtr & armors_msg)
{
    auto it = armors_msg->armors.begin();
    while (it != armors_msg->armors.end())
    {
        auto & armor = *it;

        bool all_position_zero = true;
        for(const auto & armor : armors_msg->armors)
        {
          if (armor.pose.position.x != 0.0f || 
              armor.pose.position.y != 0.0f || 
              armor.pose.position.z != 0.0f) 
          {
              all_position_zero = false;
              break;
          }
        }
        if (all_position_zero) 
        {
            RCLCPP_WARN(rclcpp::get_logger("Simulator"), "All position are zero, removing armor from list.");
            it = armors_msg->armors.erase(it);
        }
        else
        {
            ++it;
        }
    }
}


int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArmorSimulation>());
    rclcpp::shutdown();
    return 0;
}