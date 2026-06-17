#pragma once

#include <cstdint>

namespace application {

enum class GimbalState : uint8_t {
  Relax = 0,
  ManualAim,
  AutoAim,
};

enum class ShooterState : uint8_t {
  Closed = 0,
  Shoot,
};

enum class BulletFreq : uint8_t {
  Low = 0,
  High,
};

struct BoardLinkStatus {
  bool inited = false;
  uint16_t heat_now = 0;
  uint16_t heat_limit = 0;
};

struct VisionInput {
  float yaw = 0.0f;
  float pitch = 0.0f;
  bool tracking = false;
  bool fire = false;
  bool valid = false;
};

struct GimbalAhrsInput {
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  float total_yaw = 0.0f;
  float gyro_r = 0.0f;
  float gyro_p = 0.0f;
  float gyro_y = 0.0f;
};

struct GimbalCmdInput {
  float dyaw = 0.0f;
  float dpitch = 0.0f;
  bool move = false;
  bool shoot = false;
  bool fire = false;
  bool auto_aim = false;
  bool auto_shoot = false;
  bool shoot_check = false;
  bool aim_rune = false;
  bool ifturn = false;
  bool ifreverse = false;
  bool ifgimbalonly = false;
  BulletFreq bullet_freq = BulletFreq::High;
};

struct GimbalInput {
  GimbalAhrsInput ahrs{};
  GimbalCmdInput cmd{};
  BoardLinkStatus board{};
  VisionInput vision{};
  bool imu_alive = false;
};

struct GimbalOutput {
  int16_t yaw_current = 0;
  int8_t trigger_speed = 0;
};

}  // namespace application
