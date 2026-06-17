#pragma once

#include "motor.hpp"
#include "numeric.hpp"
#include "pid.hpp"
#include "slope.hpp"
#include "vmc_solver.hpp"
#include "wheel_legged_types.hpp"

#include "arm_math.h"
#include <type_traits>

#include <type_traits>

namespace application {

template <typename HipType, typename WheelType>
class WheelLegged {
  static_assert(devices::is_actuator_v<HipType>, "HipType must derive from devices::Actuator");
  static_assert(devices::is_actuator_v<WheelType>, "WheelType must derive from devices::Actuator");
 public:
  WheelLegged(bool reverse, HipType* joint1, HipType* joint4, WheelType* wheel)
      : reverse_(reverse), joint1_(joint1), joint4_(joint4), wheel_(wheel) {}

  float phi = 0.0f;
  float dphi = 0.0f;
  float alpha = 0.0f;
  float dalpha = 0.0f;
  float alpha_eq = 0.0f;
  float len = 0.0f;
  float dlen = 0.0f;
  float N = 0.0f;
  float Fs = 0.0f;
  float Freal = 0.0f;
  float Treal = 0.0f;
  bool flat = false;
  bool neutral = false;
  bool delta_init = false;

  void solve(float pitch, float dpitch, float az) {
    const float joint1_pos = joint1_->feedback.position_fdb;
    const float joint4_pos = joint4_->feedback.position_fdb;
    const float joint1_vel = joint1_->feedback.speed_fdb;
    const float joint4_vel = joint4_->feedback.speed_fdb;
    float joint1_tor = joint1_->feedback.torque_fdb;
    float joint4_tor = joint4_->feedback.torque_fdb;

    const float phi1 = reverse_ ? (numeric::kPi - joint1_pos) : (numeric::kPi + joint1_pos);
    const float phi4 = reverse_ ? (-joint4_pos) : joint4_pos;
    const float dphi1 = reverse_ ? (-joint1_vel) : joint1_vel;
    const float dphi4 = reverse_ ? (-joint4_vel) : joint4_vel;
    joint1_tor = reverse_ ? (-joint1_tor) : joint1_tor;
    joint4_tor = reverse_ ? (-joint4_tor) : joint4_tor;

    vmc_.Resolve(phi1, phi4);

    const float qdot[2] = {dphi1, dphi4};
    float xdot[2] = {0.0f, 0.0f};
    vmc_.VMCVelCal(const_cast<float*>(qdot), xdot);

    len = vmc_.GetLen();
    dlen = xdot[0];
    phi = vmc_.GetPhi();
    dphi = xdot[1];

    if (!phi_init_) {
      total_phi_ = phi;
      last_phi_ = phi;
      phi_init_ = true;
    } else {
      total_phi_ += numeric::loop_float_constrain(phi - last_phi_, -numeric::kPi, numeric::kPi);
      last_phi_ = phi;
    }

    alpha = numeric::loop_float_constrain(phi - 0.5f * numeric::kPi + pitch, -numeric::kPi,
                                          numeric::kPi);
    dalpha = dphi + dpitch;
    alpha_eq = kAlphaEqCoeff[0] + kAlphaEqCoeff[1] * len + kAlphaEqCoeff[2] * len * len;

    const float Treal_arr[2] = {joint1_tor, joint4_tor};
    float Trev[2] = {0.0f, 0.0f};
    vmc_.VMCRevCal(Trev, const_cast<float*>(Treal_arr));
    Freal = Trev[0];
    Treal = Trev[1];
    Fs = vmc_.GetFs();

    const float cos_alpha = arm_cos_f32(alpha);
    const float sin_alpha = arm_sin_f32(alpha);
    const float P = (Trev[0] + Fs) * cos_alpha;
    const float ddlen = dlen - prev_dlen_;
    const float ddalpha = dalpha - prev_dalpha_;

    const float Zw = (az - numeric::kGravity) - ddlen * cos_alpha +
                     2.0f * dlen * dalpha * sin_alpha + len * ddalpha * sin_alpha +
                     len * dalpha * dalpha * cos_alpha;

    N = P + kWheelMass * numeric::kGravity + kWheelMass * Zw;
    neutral = numeric::abs_f(alpha) < 0.5f;
    flat = (2.5f <= phi && phi <= 3.1f);

    prev_dlen_ = dlen;
    prev_dalpha_ = dalpha;
  }

  void relax() {
    neutral = false;
    delta_init = false;
    neutral_count_ = 0;
    landing_count_ = 0;
    liftoff_count_ = 0;
    phi_init_ = false;

    joint1_->kp = 0.0f;
    joint4_->kp = 0.0f;
    joint1_->kd = 0.0f;
    joint4_->kd = 0.0f;
    joint1_->relax();
    joint4_->relax();
    wheel_->relax();
    len_pd_.clear();
    phi_pd_.clear();
  }

  float phi_control(float target_phi, float kp, float kd, float slope, bool positive) {
    if (!delta_init) {
      phi_updater_.set_default(total_phi_);
      phi_updater_.set_path(slope);
      target_phi_ = target_phi;
      while (target_phi_ - total_phi_ > numeric::kPi) {
        target_phi_ -= 2.0f * numeric::kPi;
      }
      while (target_phi_ - total_phi_ < -numeric::kPi) {
        target_phi_ += 2.0f * numeric::kPi;
      }
      if (positive && target_phi_ < total_phi_) {
        target_phi_ += 2.0f * numeric::kPi;
      } else if (!positive && target_phi_ > total_phi_) {
        target_phi_ -= 2.0f * numeric::kPi;
      }
      delta_init = true;
    }

    phi_pd_.tuning(kp, 0.0f, kd);
    phi_pd_.ref_ = phi_updater_.update_value(target_phi_);
    phi_pd_.fdb_ = total_phi_;
    phi_pd_.update_result(dphi);
    return phi_pd_.result_;
  }

  float len_control(float ref) {
    len_pd_.ref_ = ref;
    len_pd_.fdb_ = len;
    len_pd_.update_result(dlen);
    return len_pd_.result_;
  }

  void torque_control(const float* F, float wheel_torque) {
    float T[2] = {0.0f, 0.0f};
    vmc_.VMCCal(const_cast<float*>(F), T);
    const float sign = reverse_ ? -1.0f : 1.0f;
    joint1_->torque_set =
        numeric::float_constrain(T[0], -kHipTorqueMax, kHipTorqueMax) * sign;
    joint4_->torque_set =
        numeric::float_constrain(T[1], -kHipTorqueMax, kHipTorqueMax) * sign;

    constexpr float kToCurrent = devices::ActuatorTraits<WheelType>::kTorqueToCurrent;
    const float wheel_sign = reverse_ ? 1.0f : -1.0f;
    wheel_->current_set = static_cast<int16_t>(
        numeric::float_constrain(wheel_torque, -kWheelTorqueMax, kWheelTorqueMax) * kToCurrent *
        wheel_sign);
    joint1_->control_mode = devices::ActuatorMode::Torque;
    joint4_->control_mode = devices::ActuatorMode::Torque;
    wheel_->control_mode = devices::ActuatorMode::Relax;
  }

  pid::Pid& len_pid() { return len_pd_; }

 private:
  VmcSolver vmc_{};
  float prev_dlen_ = 0.0f;
  float prev_dalpha_ = 0.0f;
  bool reverse_ = false;

  HipType* joint1_ = nullptr;
  HipType* joint4_ = nullptr;
  WheelType* wheel_ = nullptr;

  float total_phi_ = 0.0f;
  float last_phi_ = 0.0f;
  float target_phi_ = 0.0f;
  bool phi_init_ = false;

  uint32_t liftoff_count_ = 0;
  uint32_t landing_count_ = 0;
  uint32_t neutral_count_ = 0;

  pid::Pid len_pd_{5000.0f, 0.0f, -1500.0f, 125.0f, 0.0f, pid::Delta};
  pid::Pid phi_pd_{0.7f, 0.0f, 1.4f, 40.0f, 0.005f};
  tools::Slope phi_updater_{0.0f, 0.005f};
};

}  // namespace application
