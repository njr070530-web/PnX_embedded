#pragma once

#include "lqr_controller.hpp"
#include "odometry.hpp"
#include "pid.hpp"
#include "slope.hpp"
#include "wheel_legged.hpp"
#include "wheel_legged_types.hpp"

#include <type_traits>

namespace application {

template <typename HipType, typename WheelType>
class WheelLeggedController {
  static_assert(devices::is_actuator_v<HipType>, "HipType must derive from devices::Actuator");
  static_assert(devices::is_actuator_v<WheelType>, "WheelType must derive from devices::Actuator");
 public:
  void bind_motors(HipType* left_joint1, HipType* left_joint4, WheelType* left_wheel,
                   HipType* right_joint1, HipType* right_joint4, WheelType* right_wheel);

  void update(const WheelLeggedInput& input);
  const WheelLeggedOutput& output() const { return output_; }

  void set_len_pid_tuning(float kp, float ki, float kd);

 private:
  void update_motor_health();
  void fill_observed_state(const WheelLeggedInput& input, float pitch, float dpitch, float yaw,
                           float dyaw, float vlwheel, float vrwheel);
  void publish_telemetry(float pitch);

  HipType* left_joint1_ = nullptr;
  HipType* left_joint4_ = nullptr;
  WheelType* left_wheel_ = nullptr;
  HipType* right_joint1_ = nullptr;
  HipType* right_joint4_ = nullptr;
  WheelType* right_wheel_ = nullptr;

  float observed_x_[10]{};
  float ref_x_[10]{};

  WheelLegged<HipType, WheelType> left_{false, nullptr, nullptr, nullptr};
  WheelLegged<HipType, WheelType> right_{true, nullptr, nullptr, nullptr};
  Odometry odom_{};
  LqrController lqr_{observed_x_, ref_x_};

  float target_len_ = kLMin;
  float cmd_len_ = kLMin;
  tools::Slope len_slope_{kLMin, 0.0002f};
  pid::Pid roll_pd_{0.7f, 0.0001f, 1.4f, 0.05f, 0.005f};

  BalanceState balance_state_ = BalanceState::Relax;
  JumpStage jump_stage_ = JumpStage::Dont;

  float tw_left_ = 0.0f;
  float tw_right_ = 0.0f;
  float fl_[2] = {};
  float fr_[2] = {};

  uint32_t recover_cnt_ = 0;
  uint32_t jumpair_cnt_ = 0;
  uint8_t check_cnt_ = 0;
  uint32_t dead_cnt_ = 0;
  uint32_t alive_cnt_ = 0;
  uint32_t airprotect_cnt_ = 0;
  uint32_t flipover_cnt_ = 0;
  uint32_t landing_cnt_ = 0;

  bool offground_ = false;
  bool landing_ = false;
  bool just_offground_ = false;
  bool pre_stair_ = false;
  bool first_jump_ = false;
  bool going_stair_ = false;
  bool flying_ = false;
  float maintain_yaw_ = 0.0f;

  float len_pd_kp_ = 2000.0f;
  float len_pd_ki_ = 0.0f;
  float len_pd_kd_ = -400.0f;

  WheelLeggedOutput output_{};
};

}  // namespace application
