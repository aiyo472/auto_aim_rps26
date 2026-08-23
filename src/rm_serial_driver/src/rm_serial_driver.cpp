// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <ctime>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"

namespace rm_serial_driver
{
RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  program_mode = this->declare_parameter("program_mode", 0);

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  recieve_pub_ = this->create_publisher<auto_aim_interfaces::msg::RecieveData>(
        "/recieve_pack", rclcpp::SensorDataQoS()
    );



  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      if(program_mode == INFANTRY_MODE){
        receive_thread_ = std::thread(&RMSerialDriver::infantryReceiveData, this);
      }else if(program_mode == HERO_MODE){
        receive_thread_ = std::thread(&RMSerialDriver::heroReceiveData, this);
      }else{
        receive_thread_ = std::thread(&RMSerialDriver::sentryReceiveData, this);
      }
      
      RCLCPP_INFO(get_logger(), "Start receive pack!");
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
    throw ex;
  } 

  // 定时监测是否发送数据
  check_frequency = declare_parameter<double>("check_frequency", 0.5);
  //设置超时阈值
  heartbeat_timeout_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / check_frequency));
  markSendActive();// 初始化发送数据的时间戳
  markReceiveActive();// 初始化接收数据的时间戳
  status_checker = this->create_wall_timer(
      std::chrono::milliseconds(int(1000/check_frequency)), 
      [this](){
          const auto now_ns = this->now().nanoseconds();
          const auto send_age_ns = now_ns - last_send_time_ns_.load(std::memory_order_relaxed);// 计算发送数据的时间间隔
          if (send_age_ns > heartbeat_timeout_.count()) {
            // RCLCPP_ERROR(this->get_logger(), "Long time not send data!");
            // rclcpp::shutdown();
            // exit(0);
          }
          const auto receive_age_ns = now_ns - last_receive_time_ns_.load(std::memory_order_relaxed);// 计算接收数据的时间间隔
          if (receive_age_ns > heartbeat_timeout_.count()) {
              RCLCPP_ERROR(this->get_logger(), "Long time not recieve data!");
          }
      }
  );

  // verifySerialPortTransmission();// 取消注释，以验证串口发送是否正常

  // Create Subscription
  
  if(program_mode == INFANTRY_MODE){
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::infantrySendData, this, std::placeholders::_1));
  }else if(program_mode == HERO_MODE){
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::heroSendData, this, std::placeholders::_1));
  }else{
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::sentrySendData, this, std::placeholders::_1));
  }

    RCLCPP_INFO(get_logger(), "Start send pack!");


}

RMSerialDriver::~RMSerialDriver()
{  
  //先关闭串口，确保线程安全
  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if(send_thread_.joinable()){
    send_thread_.join();
  }
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::markSendActive()
{
  // 更新发送数据的时间戳
  last_send_time_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
}

void RMSerialDriver::markReceiveActive()
{
  // 更新接收数据的时间戳
  last_receive_time_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
}

bool RMSerialDriver::hasRecentReceiveData() const
{
  // 检查是否最近有接收数据
  const auto now_ns = this->now().nanoseconds();
  const auto receive_age_ns = now_ns - last_receive_time_ns_.load(std::memory_order_relaxed);
  return receive_age_ns <= heartbeat_timeout_.count();
}

uint8_t RMSerialDriver::currentReceiveStatusCode() const
{
  // 返回当前接收数据的状态码
  return hasRecentReceiveData() ? kReceiveOkCode : kReceiveTimeoutCode;
}

// 接受数据回调函数
void RMSerialDriver::sentryReceiveData()
{
  RCLCPP_WARN(get_logger(), "sentryReceiveData!");
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(SentryReceivePacket));

  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);
      data.resize(sizeof(SentryReceivePacket)-1);
      serial_driver_->port()->receive(data);
      data.insert(data.begin(), header[0]);
      markReceiveActive();
      
      // printSerialPortContent(data);//取消注释，以打印串口数据
      if (header[0] == 0xBE) {
        // printSerialPortContent(data);//取消注释，以打印串口数据

        SentryReceivePacket packet = fromVector<SentryReceivePacket>(data);
        // RCLCPP_WARN(get_logger(),"packet size %ld",sizeof(packet)); // 取消注释，以查看发送包长度
        bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
        timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
        rclcpp::Time now_time = rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        auto_aim_interfaces::msg::RecieveData pub_pack;
        pub_pack.header.stamp = now_time;
        pub_pack.pitch = packet.pitch;
        pub_pack.yaw = packet.yaw;
        pub_pack.shoot_speed = packet.shoot_speed;
        pub_pack.current_color = packet.current_color;
        pub_pack.big_yaw = packet.big_yaw;
        // pub_pack.enemies_blood_0 = packet.enemies_blood_0;
        // pub_pack.enemies_blood_1 = packet.enemies_blood_1;
        // pub_pack.enemies_blood_2 = packet.enemies_blood_2;
        // pub_pack.enemies_blood_3 = packet.enemies_blood_3;
        // pub_pack.enemies_blood_4 = packet.enemies_blood_4;
        // pub_pack.enemies_blood_5 = packet.enemies_blood_5;
        // pub_pack.enemies_outpost = packet.enemies_outpost;
        // pub_pack.another_priority = packet.another_priority;
        pub_pack.game_progress = packet.game_progress;
        pub_pack.game_state = packet.game_progress;
        pub_pack.game_type = packet.game_type;
        // pub_pack.if_attack_engineer = packet.if_attack_engineer;
        pub_pack.on_shoot = packet.on_shoot;
        pub_pack.shoot_frequency = packet.shoot_frequency;
        pub_pack.mode = packet.mode;
        recieve_pub_->publish(pub_pack);
        // RCLCPP_INFO(get_logger(), "publish recieve_pack!");


        geometry_msgs::msg::TransformStamped tf_odom_aim_small_gimbal;
        tf_odom_aim_small_gimbal.header.stamp = now_time;
        tf_odom_aim_small_gimbal.header.frame_id = "odom_aim";
        tf_odom_aim_small_gimbal.child_frame_id = "gimbal_link";

        tf2::Quaternion q_1;
        double roll = packet.roll*M_PI/180;
        double pitch = packet.pitch*M_PI/180;
        double yaw = packet.yaw*M_PI/180;
        q_1.setRPY(roll, -pitch, yaw);
        tf_odom_aim_small_gimbal.transform.rotation = tf2::toMsg(q_1);
        tf_broadcaster_->sendTransform(tf_odom_aim_small_gimbal);

        geometry_msgs::msg::TransformStamped tf_odom_aim_big_gimbal;
        tf_odom_aim_big_gimbal.header.stamp = now_time;
        tf_odom_aim_big_gimbal.header.frame_id = "odom_aim";
        tf_odom_aim_big_gimbal.child_frame_id = "big_gimbal_link";

        tf2::Quaternion q_2;
        double big_roll = 0.0;
        double big_pitch = 0.0;
        double big_yaw = packet.big_yaw*M_PI/180;
        q_2.setRPY(big_roll, big_pitch, big_yaw);
        tf_odom_aim_big_gimbal.transform.rotation = tf2::toMsg(q_2);
        tf_broadcaster_->sendTransform(tf_odom_aim_big_gimbal);
        invaild_count = 0;
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
        invaild_count++;
        if(invaild_count > 10){
          reopenPort();
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
        reopenPort();
      }
    }
  }
}

// 发送数据回调函数
void RMSerialDriver::sentrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  markSendActive();
  try {
    SentrySendPacket packet;
    const auto receive_status = currentReceiveStatusCode();
    // msg为空指针判断为测试模式
    if(receive_status == kReceiveOkCode && msg!= nullptr){
    packet.pitch = msg->pitch;
    packet.yaw = msg->yaw;
    // packet.priority = msg->priority;
    packet.attack_choice = msg->attack_choice;
    packet.enable_shoot = msg->enable_shoot;
    packet.if_recieve_data = receive_status;//66-recieve 100-no
    packet.buff_shoot_delay = msg->buff_shoot_delay;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
    }else if(receive_status == kReceiveTimeoutCode){
    packet.pitch = 0;
    packet.yaw = 0;
    // packet.priority = 0;
    packet.attack_choice = 0;
    packet.enable_shoot = 0;
    packet.if_recieve_data = receive_status;
    packet.buff_shoot_delay = 0;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);
    // rclcpp::shutdown();
    // exit(0);

    }


    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::infantryReceiveData()
{
  RCLCPP_INFO(get_logger(), "infantryReceiveData!");
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(InfantryReceivePacket));
  std::cout<<"infantryReceiveData!"<<std::endl;
  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);
      // printSerialPortContent(data);//取消注释，以打印串口数据
      if (header[0] == 0xBE) {
        data.resize(sizeof(InfantryReceivePacket)-1);
        serial_driver_->port()->receive(data);
        // printSerialPortContent(data);//取消注释，以打印串口数据
        data.insert(data.begin(), header[0]);
        markReceiveActive();
        

        InfantryReceivePacket packet = fromVector<InfantryReceivePacket>(data);

        bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
        timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
        rclcpp::Time now_time = rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        auto_aim_interfaces::msg::RecieveData pub_pack;
        pub_pack.header.stamp = now_time;
        pub_pack.pitch = packet.pitch;
        pub_pack.yaw = packet.yaw;
        pub_pack.roll = packet.roll;
        pub_pack.shoot_speed = packet.shoot_speed;
        pub_pack.current_color = packet.current_color;
        pub_pack.game_state = packet.game_state;
        pub_pack.mode = packet.mode;
        pub_pack.on_shoot = packet.on_shoot;
        pub_pack.shoot_frequency = packet.shoot_frequency;
        // RCLCPP_INFO(this->get_logger(),"%f, %f, %f, %f, %d, %d, %d, %d",packet.pitch,packet.yaw,packet.roll,packet.shoot_speed,packet.current_color,
          //  packet.game_state, packet.mode, packet.is_shoot);
        // for (auto &[service_name, client] : set_mode_clients_) {
        //   if (client.mode.load() != packet.mode && !client.on_waiting.load()) {
        //     setMode(client, packet.mode);
        //   }
        // }

        recieve_pub_->publish(pub_pack);
        // RCLCPP_INFO(get_logger(), "publish recieve_pack!");


        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = now_time;
        t.header.frame_id = "odom_aim";
        t.child_frame_id = "gimbal_link";
        tf2::Quaternion q;
        double roll = packet.roll*M_PI/180;
        double pitch = packet.pitch*M_PI/180;
        double yaw = packet.yaw*M_PI/180;
        q.setRPY(roll, -pitch, yaw);
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);

        invaild_count = 0;
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
        invaild_count++;
        if(invaild_count > 10){
          reopenPort();
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
        reopenPort();
      }
    }
  }

}


void RMSerialDriver::infantrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  markSendActive();
  try {
    InfantrySendPacket packet;
    if(hasRecentReceiveData()){
    packet.pitch = msg->pitch;
    packet.yaw = msg->yaw;
    packet.enable_shoot = msg->enable_shoot;
    // packet.enable_shoot = 0;
    packet.state = msg->aim_state;
    packet.buff_shoot_delay = msg->buff_shoot_delay;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
    }else{
    packet.pitch = 0;
    packet.yaw = 0;
    packet.enable_shoot = 0;
    packet.state = 0;
    packet.buff_shoot_delay = 0;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);
    // rclcpp::shutdown();
    // exit(0);
    RCLCPP_ERROR(this->get_logger(), "Long time not recieve data!");

    }


    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);

  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::heroReceiveData()
{
  RCLCPP_INFO(get_logger(), "heroReceiveData!");
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(HeroReceivePacket));
  std::cout<<"heroReceiveData!"<<std::endl;


  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);
      // printSerialPortContent(data);//取消注释，以打印串口数据
      if (header[0] == 0xBE) {
        data.resize(sizeof(HeroReceivePacket)-1);
        serial_driver_->port()->receive(data);
        // printSerialPortContent(data);//取消注释，以打印串口数据
        data.insert(data.begin(), header[0]);
        markReceiveActive();
        

        HeroReceivePacket packet = fromVector<HeroReceivePacket>(data);

        bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
        timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
        rclcpp::Time now_time = rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        auto_aim_interfaces::msg::RecieveData pub_pack;
        pub_pack.header.stamp = now_time;
        pub_pack.pitch = packet.pitch;
        pub_pack.yaw = packet.yaw;
        pub_pack.roll = packet.roll;
        pub_pack.shoot_speed = packet.shoot_speed;
        pub_pack.current_color = packet.current_color;
        pub_pack.game_state = packet.game_state;
        pub_pack.mode = packet.mode;
        pub_pack.on_shoot = packet.on_shoot;

        // for (auto &[service_name, client] : set_mode_clients_) {
        //   if (client.mode.load() != packet.mode && !client.on_waiting.load()) {
        //     setMode(client, packet.mode);
        //   }
        // }

        recieve_pub_->publish(pub_pack);
        // RCLCPP_INFO(get_logger(), "publish recieve_pack!");


        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = now_time;
        t.header.frame_id = "odom_aim";
        t.child_frame_id = "gimbal_link";
        tf2::Quaternion q;
        double roll = packet.roll*M_PI/180;
        double pitch = packet.pitch*M_PI/180;
        double yaw = packet.yaw*M_PI/180;
        q.setRPY(roll, -pitch, yaw);
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);

        invaild_count = 0;
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
        invaild_count++;
        if(invaild_count > 10){
          reopenPort();
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
        reopenPort();
      }
    }
  }
}

// 发送数据回调函数
void RMSerialDriver::heroSendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  markSendActive();
  try {
    HeroSendPacket packet;
    if(hasRecentReceiveData()){
    packet.pitch = msg->pitch;
    packet.yaw = msg->yaw;
    packet.enable_shoot = msg->enable_shoot;
    packet.state = msg->aim_state;
    packet.enemy_number = msg->enemy_number;
    packet.edgemode = msg->edgemode;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
    }else{
    packet.pitch = 0;
    packet.yaw = 0;
    packet.enable_shoot = 0;
    packet.state = 0;
    packet.enemy_number = 66;//枪枪爆头好运连连66666
    packet.edgemode = 0;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);
    // rclcpp::shutdown();
    // exit(0);
    RCLCPP_ERROR(this->get_logger(), "Long time not recieve data!");

    }

    


    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);

  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}



void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "/dev/ttyACM0");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "none");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "none");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "1");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort()
{
    while (rclcpp::ok()) {
    RCLCPP_WARN(get_logger(), "Attempting to reopen port");
    try {
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->close();
      }
      serial_driver_->port()->open();
      RCLCPP_INFO(get_logger(), "Successfully reopened port");
      return;
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
}
// 打印串口数据
void RMSerialDriver::printSerialPortContent(const std::vector<uint8_t> & data)
{
  for(long unsigned int i=0;i<data.size();i++){
    std::cout<< std::hex<<std::setw(2)<<std::setfill('0') <<(unsigned int) (unsigned char)(data[i]) <<"  ";
    // std::cout<< std::hex<<std::setw(2)<<std::setfill('0') << static_cast<int>(data[i]) <<"  ";
    // printf("hex: %#x\n",data[i]); //输出带有前缀 0x 的十六进制数
  }
  std::cout<<std::endl;
}
// 验证串口发送
void RMSerialDriver::verifySerialPortTransmission(){
  RCLCPP_WARN(get_logger(), "Verify serial port transmission");
  auto msg = std::make_shared<auto_aim_interfaces::msg::SendData>();
  try{
    if(program_mode == INFANTRY_MODE){
      send_thread_ = std::thread(&RMSerialDriver::infantrySendData,this,msg);
    }else if(program_mode == HERO_MODE){
      send_thread_ = std::thread(&RMSerialDriver::heroSendData,this,msg);
    }else{
      send_thread_ = std::thread(&RMSerialDriver::sentrySendData,this,msg);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Failed to create send thread: %s", ex.what());
    throw ex;
  }

}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)