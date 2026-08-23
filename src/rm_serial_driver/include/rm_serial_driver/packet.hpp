// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

namespace rm_serial_driver
{


/// @brief 哨兵收发数据包结构体
struct SentryReceivePacket
{
  uint8_t header = 0xBE;
  float pitch;
  float yaw;
  float roll;
  float big_yaw;
  float shoot_speed;
  uint8_t current_color;
  uint8_t game_progress:4;//
  uint8_t game_type:4;//1
  uint8_t on_shoot;
  uint8_t mode;//AUTO_AIM: 0, BUFF: 1
  float shoot_frequency;
  uint8_t enemy_status; //0,默认状态可击打，1不可击打，顺序同/enemy_invincible
  uint16_t checksum = 0;
} __attribute__((packed));//packed可以，好东西

struct SentrySendPacket
{
  uint8_t header = 0xBE;  
  float pitch;
  float yaw;
  float buff_shoot_delay;
	uint8_t attack_choice; 
  uint8_t enable_shoot; 
  uint8_t if_recieve_data;
  uint16_t checksum = 0;
  uint8_t tail = 0xED;
} __attribute__((packed));

/// @brief 步兵收发数据结构体
struct InfantryReceivePacket
{
  uint8_t header = 0xBE;
  float pitch;
  float yaw;
  float roll;
  float shoot_speed;
  uint8_t current_color;
  uint8_t mode;//AUTO_AIM: 0, SMALL_BUFF: 1, BIG_BUFF: 2
  uint8_t game_state; // 0: 未开始 1: 准备阶段 2: 裁判系统自检 3: 5秒倒计时 4: 比赛中 5: 比赛结算中
  uint8_t on_shoot;
  float shoot_frequency;
  uint16_t checksum = 0;
} __attribute__((packed));//27字节

struct InfantrySendPacket
{
  uint8_t header = 0xBE;  
  float pitch;
  float yaw; 
  uint8_t enable_shoot;
  uint8_t state;//自瞄在线: 1,自瞄锁定：2
  float buff_shoot_delay;
  uint16_t checksum = 0;
  uint8_t tail = 0xED;
} __attribute__((packed));

struct HeroReceivePacket
{
  uint8_t header = 0xBE;
  float pitch;
  float yaw;
  float roll;
  float shoot_speed;
  uint8_t current_color;
  uint8_t mode;//AUTO_AIM: 0, SMALL_BUFF: 1, BIG_BUFF: 2
  uint8_t game_state; // 0: 未开始 1: 准备阶段 2: 裁判系统自检 3: 5秒倒计时 4: 比赛中 5: 比赛结算中
  uint8_t on_shoot;
  uint16_t checksum = 0;
} __attribute__((packed));//23字节

struct HeroSendPacket
{
  uint8_t header = 0xBE;  
  float pitch;
  float yaw; 
  uint8_t enable_shoot;
  uint8_t state;//自瞄在线: 1,自瞄锁定：2
  uint8_t enemy_number;//追踪的车辆编号
  uint8_t edgemode;
  uint16_t checksum = 0;
  uint8_t tail = 0xED;
} __attribute__((packed));

// std::vector<uint8_t> ===> ReceivePacket
template <typename PacketType>
inline PacketType fromVector(const std::vector<uint8_t> & data)
{
  PacketType packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}
// SendPacket ===> std::vector<uint8_t>
template <typename PacketType>
inline std::vector<uint8_t> toVector(const PacketType & data)
{
  std::vector<uint8_t> packet(sizeof(PacketType));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(PacketType), packet.begin());
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
