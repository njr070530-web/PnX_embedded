#pragma once

#include "djimotorhandler.hpp"
#include "gimbal_types.hpp"
#include "kalman_filter.hpp"
#include "motor.hpp"
#include "numeric.hpp"
#include "pid.hpp"

#include "arm_math.h"

#include <type_traits>

namespace application {

template <typename PitchMotor, typename FrictionMotor>
class GimbalControl {
  static_assert(devices::is_actuator_v<PitchMotor>,
                "PitchMotor must derive from devices::Actuator");
  static_assert(devices::is_actuator_v<FrictionMotor>,
                "FrictionMotor must derive from devices::Actuator");
 public:
  void bind(PitchMotor* pitch, FrictionMotor* left_fric, FrictionMotor* right_fric);

  void update(const GimbalInput& input);
  void apply_output();
  const GimbalOutput& output() const { return output_; }

 private:
  void update_yaw_loop(const GimbalInput& input, float yaw_ref);
  void update_pitch_loop(const GimbalInput& input, float pitch_ref);
  void update_shooter(const GimbalInput& input);

  PitchMotor* pitch_ = nullptr;
  FrictionMotor* left_fric_ = nullptr;
  FrictionMotor* right_fric_ = nullptr;

  pid::Pid yaw_pos_pid_{200.0f, 0.0f, 0.0f, 500.0f, 10.0f,
                        pid::Position | pid::DerivativeOnMeasurement};
  pid::Pid yaw_spd_pid_{40.0f, 0.0f, 1800.0f, 25000.0f, 100.0f, pid::Position};
  pid::Pid pitch_pos_pid_{200.0f, 0.0f, 0.0f, 500.0f, 50.0f,
                          pid::Position | pid::DerivativeOnMeasurement};
  pid::Pid pitch_spd_pid_{200.0f, 0.0f, 1000.0f, 500.0f, 50.0f,
                          pid::Position | pid::DerivativeOnMeasurement};

  filter::KalmanFilter1D vision_yaw_filter_{};
  filter::KalmanFilter1D vision_pitch_filter_{};

  GimbalState gimbal_state_ = GimbalState::Relax;
  ShooterState shooter_state_ = ShooterState::Closed;
  GimbalOutput output_{};

  bool maintained_yaw_ = false;
  bool maintained_pitch_ = false;
  float yaw_maintain_ = 0.0f;
  float pitch_maintain_ = 0.0f;
  float delta_yaw_ = 0.0f;

  static constexpr float kPitchCurrentScale = 50.0f;
  static constexpr float kPitchGravityComp = 3500.0f;
};

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::bind(PitchMotor* pitch, FrictionMotor* left_fric,
                                                    FrictionMotor* right_fric) {
  pitch_ = pitch;
  left_fric_ = left_fric;
  right_fric_ = right_fric;

  left_fric_->control_mode = devices::ActuatorMode::Speed;
  right_fric_->control_mode = devices::ActuatorMode::Speed;
  left_fric_->speed_pid_.kp_ = 100.0f;
  right_fric_->speed_pid_.kp_ = 100.0f;

  vision_yaw_filter_.set_q(0.001f);
  vision_yaw_filter_.set_r(0.543f);
  vision_pitch_filter_.set_q(0.0001f);
  vision_pitch_filter_.set_r(0.543f);
}

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::update_yaw_loop(const GimbalInput& input,
                                                               float yaw_ref) {
  yaw_pos_pid_.ref_ = yaw_ref;
  yaw_pos_pid_.fdb_ = input.ahrs.total_yaw;
  yaw_pos_pid_.update_result();
  yaw_spd_pid_.ref_ = yaw_pos_pid_.result_;
  yaw_spd_pid_.fdb_ = input.ahrs.gyro_y;
  yaw_spd_pid_.update_result();
  output_.yaw_current = numeric::int16_constrain(
      static_cast<int16_t>(-yaw_spd_pid_.result_), -25000, 25000);
}

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::update_pitch_loop(const GimbalInput& input,
                                                                float pitch_ref) {
  pitch_pos_pid_.ref_ = pitch_ref;
  pitch_pos_pid_.fdb_ = input.ahrs.pitch;
  pitch_pos_pid_.update_result();
  pitch_spd_pid_.ref_ = pitch_pos_pid_.result_;
  pitch_spd_pid_.fdb_ = input.ahrs.gyro_p;
  pitch_spd_pid_.update_result();
  const float gravity_comp =
      kPitchGravityComp * arm_cos_f32(input.ahrs.pitch) * 0.5f;
  pitch_->current_set = static_cast<int16_t>(pitch_spd_pid_.result_ * kPitchCurrentScale +
                                             gravity_comp);
  pitch_->control_mode = devices::ActuatorMode::Relax;
}

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::update_shooter(const GimbalInput& input) {
  if (!input.cmd.shoot) {
    shooter_state_ = ShooterState::Closed;
  }

  switch (shooter_state_) {
    case ShooterState::Closed:
      left_fric_->current_set = 0;
      right_fric_->current_set = 0;
      output_.trigger_speed = 0;
      if (input.cmd.shoot) {
        shooter_state_ = ShooterState::Shoot;
      }
      break;

    case ShooterState::Shoot:
      left_fric_->speed_set = 600.0f;
      right_fric_->speed_set = -600.0f;
      left_fric_->control_mode = devices::ActuatorMode::Speed;
      right_fric_->control_mode = devices::ActuatorMode::Speed;

      if (input.cmd.fire) {
        output_.trigger_speed = 8;
        if (input.cmd.aim_rune || input.cmd.bullet_freq == BulletFreq::Low) {
          output_.trigger_speed = 4;
        }
        if (input.cmd.ifreverse) {
          output_.trigger_speed = -8;
        }
        if (input.board.heat_limit > 0 &&
            input.board.heat_now >= static_cast<uint16_t>(input.board.heat_limit * 0.70f)) {
          output_.trigger_speed = 0;
        }
      } else if (input.cmd.auto_shoot) {
        if ((yaw_pos_pid_.ref_ - yaw_pos_pid_.fdb_) < 0.01f &&
            (pitch_pos_pid_.ref_ - pitch_pos_pid_.fdb_) < 0.002f && input.vision.fire &&
            input.cmd.auto_aim && input.vision.tracking) {
          output_.trigger_speed =
              input.cmd.bullet_freq == BulletFreq::Low ? 4 : 8;
        }
        if (input.board.heat_limit > 0 &&
            input.board.heat_now >= static_cast<uint16_t>(input.board.heat_limit * 0.70f)) {
          output_.trigger_speed = 0;
        }
      } else if (input.cmd.shoot_check) {
        output_.trigger_speed = 16;
      } else {
        output_.trigger_speed = 0;
      }
      break;
  }
}

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::update(const GimbalInput& input) {
  if (!input.cmd.move || !input.imu_alive) {
    gimbal_state_ = GimbalState::Relax;
  }

  switch (gimbal_state_) {
    case GimbalState::Relax:
      output_.yaw_current = 0;
      pitch_->current_set = 0;
      yaw_maintain_ = input.ahrs.total_yaw;
      pitch_maintain_ = input.ahrs.pitch;
      maintained_yaw_ = false;
      maintained_pitch_ = false;
      if (input.cmd.move) {
        gimbal_state_ = GimbalState::ManualAim;
      }
      break;

    case GimbalState::AutoAim:
      maintained_yaw_ = false;
      delta_yaw_ = vision_yaw_filter_.update(input.vision.yaw) - input.ahrs.yaw;
      if (delta_yaw_ > numeric::kPi) {
        delta_yaw_ -= 2.0f * numeric::kPi;
      } else if (delta_yaw_ < -numeric::kPi) {
        delta_yaw_ += 2.0f * numeric::kPi;
      }
      if (delta_yaw_ > 0.5f * numeric::kPi || delta_yaw_ < -0.5f * numeric::kPi) {
        delta_yaw_ = 0.0f;
      }
      if (!input.cmd.auto_aim || !input.vision.tracking) {
        gimbal_state_ = GimbalState::ManualAim;
        break;
      }
      update_yaw_loop(input, input.ahrs.total_yaw + delta_yaw_);
      update_pitch_loop(input, -vision_pitch_filter_.update(input.vision.pitch));
      break;

    case GimbalState::ManualAim:
      if (!input.board.inited && !input.cmd.ifgimbalonly) {
        update_yaw_loop(input, input.ahrs.total_yaw);
        update_pitch_loop(input, 0.0f);
        maintained_yaw_ = false;
      } else {
        float yaw_ref = input.ahrs.total_yaw;
        float pitch_ref = input.ahrs.pitch;

        if (numeric::abs_f(input.cmd.dpitch) < 0.005f) {
          if (!maintained_pitch_) {
            pitch_maintain_ = input.ahrs.pitch;
            maintained_pitch_ = true;
          }
          pitch_ref = pitch_maintain_;
        } else {
          maintained_pitch_ = false;
          pitch_ref = numeric::float_constrain(input.ahrs.pitch - input.cmd.dpitch * 0.05f,
                                               -0.6f, 0.4f);
        }

        if (numeric::abs_f(input.cmd.dyaw) < 0.005f) {
          if (!maintained_yaw_) {
            yaw_maintain_ = input.ahrs.total_yaw;
            maintained_yaw_ = true;
          }
          yaw_ref = yaw_maintain_;
        } else {
          maintained_yaw_ = false;
          yaw_ref = input.ahrs.total_yaw - input.cmd.dyaw * 0.05f;
        }

        if (input.cmd.ifturn) {
          yaw_ref = input.ahrs.total_yaw + numeric::kPi;
          yaw_maintain_ = yaw_ref;
          maintained_yaw_ = true;
        }

        update_yaw_loop(input, yaw_ref);
        update_pitch_loop(input, pitch_ref);
      }

      if (input.vision.valid && input.cmd.auto_aim && input.vision.tracking) {
        gimbal_state_ = GimbalState::AutoAim;
      }
      break;
  }

  update_shooter(input);
}

template <typename PitchMotor, typename FrictionMotor>
void GimbalControl<PitchMotor, FrictionMotor>::apply_output() {
  pitch_->set_output();
  left_fric_->set_output();
  right_fric_->set_output();
  devices::DjiMotorHandler::instance().send_control_data();
}

}  // namespace application
