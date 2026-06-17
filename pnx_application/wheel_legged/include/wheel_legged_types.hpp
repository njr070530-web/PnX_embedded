#pragma once

#include <cstdint>

namespace application {

enum class JumpStage : uint8_t {
  Dont = 0,
  Extending,
  InAir,
  Landing,
};

enum class BalanceState : uint8_t {
  Relax = 0,
  Recover,
  Flatten,
  Neutral,
  Normal,
  OffGround,
  Spin,
  GoStair,
  Jump,
};

struct WheelLeggedInput {
  float pitch = 0.0f;
  float dpitch = 0.0f;
  float yaw = 0.0f;
  float dyaw = 0.0f;
  float roll = 0.0f;
  float gyro_r = 0.0f;
  float quaternion[4]{};
  float accel[3]{};
  float cmd_x = 0.0f;
  float cmd_v = 0.0f;
  float cmd_len = 0.0f;
  float cmd_yaw = 0.0f;
  float cmd_dyaw = 0.0f;
  bool move = false;
  bool spin = false;
  bool ifjump = false;
  bool iffly = false;
  bool gostair = false;
  bool imu_alive = false;
};

struct WheelLeggedOutput {
  float N = 0.0f;
  float x = 0.0f;
  float v = 0.0f;
  float len = 0.0f;
  float pitch = 0.0f;
  float lalpha = 0.0f;
  float ralpha = 0.0f;
  bool flying = false;
  bool normal = false;
  bool recovered = false;
  bool stairing = false;
  bool spinning = false;
  bool request_motor_output = true;
  bool hip_motors_enabled = true;
};

constexpr float kL1 = 0.220f;
constexpr float kL2 = 0.260f;
constexpr float kLNormal = 0.16f;
constexpr float kLMin = 0.16f;
constexpr float kLMid = 0.25f;
constexpr float kLMax = 0.35f;
constexpr float kLFly = 0.25f;
constexpr float kLqrLenResolution = 0.01f;
constexpr float kLSwitch = 0.25f;

constexpr float kWheelRadius = 0.06f;
constexpr float kWheelMass = 0.21f;
constexpr float kWheelDiameter = 0.43f;
constexpr float kBodyMass = 14.0f;

constexpr float kHipTorqueMax = 40.0f;
constexpr float kWheelTorqueMax = 10.0f;

constexpr float kSpringForce = 250.0f;
constexpr float kSpringD1 = 0.03f;
constexpr float kSpringD2 = 0.05f;
constexpr float kSpringAngle = 0.2164f;

constexpr float kSpinLenAmp = 0.08f;
constexpr float kSpinLenOmega = 2.94395f;

constexpr float kGravityFeedforward = 67.865f;

constexpr float kAlphaEqCoeff[3] = {0.280918f, -1.101757f, 1.232768f};

}  // namespace application
