#pragma once

#include "dmmotorhandler.hpp"
#include "wheel_legged_controller.hpp"

namespace application {

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::bind_motors(
    HipType* left_joint1, HipType* left_joint4, WheelType* left_wheel,
    HipType* right_joint1, HipType* right_joint4, WheelType* right_wheel) {
  left_joint1_ = left_joint1;
  left_joint4_ = left_joint4;
  left_wheel_ = left_wheel;
  right_joint1_ = right_joint1;
  right_joint4_ = right_joint4;
  right_wheel_ = right_wheel;
  left_ = WheelLegged<HipType, WheelType>(false, left_joint1_, left_joint4_, left_wheel_);
  right_ = WheelLegged<HipType, WheelType>(true, right_joint1_, right_joint4_, right_wheel_);
}

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::set_len_pid_tuning(float kp, float ki, float kd) {
  len_pd_kp_ = kp;
  len_pd_ki_ = ki;
  len_pd_kd_ = kd;
}

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::fill_observed_state(
    const WheelLeggedInput& input, float pitch, float dpitch, float yaw, float dyaw,
    float vlwheel, float vrwheel) {
  odom_.update(input.quaternion, input.accel, (vlwheel + vrwheel) * 0.5f, yaw);
  left_.solve(pitch, dpitch, odom_.az);
  right_.solve(pitch, dpitch, odom_.az);
  observed_x_[0] = odom_.x;
  observed_x_[1] = odom_.v;
  observed_x_[2] = yaw;
  observed_x_[3] = dyaw;
  observed_x_[4] = left_.alpha;
  observed_x_[5] = left_.dalpha;
  observed_x_[6] = right_.alpha;
  observed_x_[7] = right_.dalpha;
  observed_x_[8] = pitch;
  observed_x_[9] = dpitch;
}

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::update_motor_health() {
  check_cnt_++;
  if (check_cnt_ == 3) {
    if (left_wheel_->alive_check() != devices::State::Online ||
        right_wheel_->alive_check() != devices::State::Online) {
      dead_cnt_++;
      alive_cnt_ = 0;
    } else {
      alive_cnt_++;
      dead_cnt_ = 0;
    }
    check_cnt_ = 0;
    if (dead_cnt_ > 500) {
      balance_state_ = BalanceState::Relax;
      output_.hip_motors_enabled = false;
      if constexpr (devices::is_actuator_v<HipType>) {
        devices::DmMotorHandler::instance().disable_motor(left_joint1_);
        devices::DmMotorHandler::instance().disable_motor(left_joint4_);
        devices::DmMotorHandler::instance().disable_motor(right_joint1_);
        devices::DmMotorHandler::instance().disable_motor(right_joint4_);
      }
    }
    if (alive_cnt_ > 500 && !output_.hip_motors_enabled) {
      output_.hip_motors_enabled = true;
      if constexpr (devices::is_actuator_v<HipType>) {
        devices::DmMotorHandler::instance().enable_motor(left_joint1_);
        devices::DmMotorHandler::instance().enable_motor(left_joint4_);
        devices::DmMotorHandler::instance().enable_motor(right_joint1_);
        devices::DmMotorHandler::instance().enable_motor(right_joint4_);
      }
    }
  }
}

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::publish_telemetry(float pitch) {
  output_.x = odom_.x;
  output_.v = odom_.v;
  output_.N = (left_.N + right_.N) * 0.5f;
  output_.len = (left_.len + right_.len) * 0.5f;
  output_.flying = flying_;
  output_.stairing = going_stair_;
  output_.lalpha = left_.alpha;
  output_.ralpha = right_.alpha;
  output_.pitch = pitch;
  output_.spinning = (balance_state_ == BalanceState::Spin);
}

template <typename HipType, typename WheelType>
void WheelLeggedController<HipType, WheelType>::update(const WheelLeggedInput& input) {
  const float pitch = input.pitch;
  const float dpitch = input.dpitch;
  const float yaw = input.yaw;
  const float dyaw = input.dyaw;
  const float vlwheel = -left_wheel_->feedback.speed_fdb * kWheelRadius;
  const float vrwheel = right_wheel_->feedback.speed_fdb * kWheelRadius;

  fill_observed_state(input, pitch, dpitch, yaw, dyaw, vlwheel, vrwheel);

  const float N = left_.N + right_.N;

  if (!input.move || !input.imu_alive) {
    balance_state_ = BalanceState::Relax;
  } else if (input.accel[2] < 0.0f && balance_state_ != BalanceState::Recover) {
    flipover_cnt_++;
    if (flipover_cnt_ > 1000) {
      left_.delta_init = false;
      right_.delta_init = false;
      balance_state_ = BalanceState::Relax;
      flipover_cnt_ = 0;
    }
  } else {
    flipover_cnt_ = 0;
  }

  update_motor_health();
  const bool wheels_dead_ = dead_cnt_ > 500;

  switch (balance_state_) {


        case BalanceState::Relax:
        {
            left_.relax();
            right_.relax();
            left_.delta_init = false;
            right_.delta_init = false;
            odom_.reset();
            target_len_ = kLMin;
            len_slope_.set_default(left_.len);
            if (input.accel[2] < 0.0f)
                output_.recovered = false;
            else
                output_.recovered = true;
            output_.normal = false;
            fl_[0] = 0.0f;
            fl_[1] = 0.0f;
            fr_[0] = 0.0f;
            fr_[1] = 0.0f;
            tw_left_ = 0.0f;
            tw_right_ = 0.0f;
            if (input.move && !wheels_dead_)
            {
                if (input.accel[2] < 0.0f)
                    balance_state_ = BalanceState::Recover;
                else
                    balance_state_ = BalanceState::Flatten;
            }
                
            break;
        }

        case BalanceState::Recover:
        {
            odom_.reset();
            const bool imu_upright = (input.accel[2] > 5.0f);
            const bool pitch_ok   = (numeric::abs_f(pitch) < 0.35f) && (numeric::abs_f(dpitch) < 1.0f);
            if (imu_upright && pitch_ok)
            {
                left_.relax();
                right_.relax();
                output_.recovered = true;
                balance_state_ = BalanceState::Flatten;
                break;
            }

            if (pitch > 0.0f)
            {
                fl_[1] = left_.phi_control(0, 20.0f, 10.0f, 0.005f, true);
                fr_[1] = right_.phi_control(0, 20.0f, 10.0f, 0.005f, true);

                const bool both_zero = (numeric::abs_f(left_.phi) < 0.1f) && (numeric::abs_f(right_.phi) < 0.1f);

                if (both_zero)
                {
                    fl_[1] = -35.0f;
                    fr_[1] = 35.0f;
                }
            }
            else
            {
                fl_[1] = left_.phi_control(numeric::kPi, 20.0f, 10.0f, 0.005f, false);
                fr_[1] = right_.phi_control(numeric::kPi, 20.0f, 10.0f, 0.005f, false);

                const bool both_pi = (numeric::abs_f(left_.phi - numeric::kPi) < 0.1f) && (numeric::abs_f(right_.phi - numeric::kPi) < 0.1f);

                if (both_pi)
                {
                    fl_[1] = 35.0f;
                    fr_[1] = -35.0f;
                }
            }

            fl_[0] = 0.0f;
            fr_[0] = 0.0f;
            tw_left_ = 0.0f;
            tw_right_ = 0.0f;

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);
            
            break;
        }

        case BalanceState::Flatten:
        {
            output_.normal = true;
            output_.recovered = true;
            if ((left_.phi >= 0.7f && left_.phi <= 1.4f) && (right_.phi >= 0.7f && right_.phi <= 1.4f))
            {
                balance_state_ = BalanceState::Neutral;
                break;
            }
            if (left_.flat) 
            {
                fl_[0] = 0.0f;
                fl_[1] = 0.0f;
                left_.relax();
                left_.delta_init = false;
            }
            else
            {
                if (left_.phi >= numeric::kPi*0.4f)
                    fl_[1] = left_.phi_control(numeric::kPi, 10.0f, 5.0f, 0.01f, true);
                else
                    fl_[1] = left_.phi_control(numeric::kPi, 5.0f, 10.0f, 0.002f, false);
            }
                
            
            if (right_.flat)
            {
                fr_[0] = 0.0f;
                fr_[1] = 0.0f;
                right_.relax();
                right_.delta_init = false;
            } 
            else
            {
                if (right_.phi >= numeric::kPi*0.4f)
                    fr_[1] = right_.phi_control(numeric::kPi, 10.0f, 5.0f, 0.01f, true);
                else
                    fr_[1] = right_.phi_control(numeric::kPi, 5.0f, 10.0f, 0.002f, false);
            }
            fl_[0] = 0.0f;
            fr_[0] = 0.0f;
            tw_left_ = (input.cmd_v>0.0f)?1.5f:0.0f;
            tw_right_ = (input.cmd_v>0.0f)?1.5f:0.0f;

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            if (left_.flat && right_.flat)
            {
                odom_.reset();
                balance_state_ = BalanceState::Neutral;
            }
            break;
        }

        case BalanceState::Neutral:
        {
            odom_.reset();
            fl_[0] = left_.len_control(left_.len+(kLMin-left_.len)*0.6f)-left_.Fs;
            fr_[0] = right_.len_control(right_.len+(kLMin-right_.len)*0.6f)-right_.Fs;
            if (left_.phi >= numeric::kPi*0.45f)
                fl_[1] = left_.phi_control(numeric::kPi*0.5f, 30.0f, 10.0f, 0.003f, false);
            else
                fl_[1] = left_.phi_control(numeric::kPi*0.5f, 30.0f, 10.0f, 0.003f, true);
            if (right_.phi >= numeric::kPi*0.45f)
                fr_[1] = right_.phi_control(numeric::kPi*0.5f, 30.0f, 10.0f, 0.003f, false);
            else
                fr_[1] = right_.phi_control(numeric::kPi*0.5f, 30.0f, 10.0f, 0.003f, true);
            if (input.cmd_v > 0.005f)
            {
                tw_left_ = 1.5f;
                tw_right_ = 1.5f;
            }
            else if (input.cmd_v < -0.005f)
            {
                tw_left_ = -1.5f;
                tw_right_ = -1.5f;
            }

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            if (left_.neutral && right_.neutral)
            {
                balance_state_ = BalanceState::Normal;
                left_.delta_init = false;
                right_.delta_init = false;
                target_len_ = kLMin;
                len_slope_.set_default(left_.len);
            }
            break;
        }

        case BalanceState::Normal:
        {
            /* [x, dx, yaw, dyaw, alphal, dalphal, alphar, dalphar, theta, dtheta] */
            ref_x_[0] = input.cmd_x;
            ref_x_[1] = input.cmd_v;
            ref_x_[2] = input.cmd_yaw;
            ref_x_[3] = input.cmd_dyaw;
            ref_x_[4] = left_.alpha_eq+0.03f;
            ref_x_[5] = 0.0f;
            ref_x_[6] = right_.alpha_eq+0.03f;
            ref_x_[7] = 0.0f;
            ref_x_[8] = 0.0f;
            ref_x_[9] = 0.0f;

            if ((left_.len+right_.len)*0.5f > kLSwitch)
            {
                lqr_.mode = LqrMode::High;
                lqr_.update(left_.len, right_.len);
            }
            else
            {
                lqr_.mode = LqrMode::Low;
                if (input.cmd_v == 0.0f)
                {
                    lqr_.update(left_.len, right_.len);
                }
                else
                {
                    lqr_.update(left_.len, right_.len);
                }
            }

            tw_left_ = lqr_.torque_out[0];
            tw_right_ = lqr_.torque_out[1];
            fl_[1] = lqr_.torque_out[2];
            fr_[1] = lqr_.torque_out[3];

            roll_pd_.ref_ = 0.0f;
            roll_pd_.fdb_ = input.roll;
            roll_pd_.update_result(input.gyro_r);

            if (input.gostair)
            {
                if (!going_stair_)
                {
                    going_stair_ = true;
                }
                else
                {
                    target_len_ = kLMin;
                    going_stair_ = false;
                }
            }
            
            if (going_stair_)
            {
                target_len_ = kLMax;
                if ((left_.alpha-left_.alpha_eq>0.2f) && (right_.alpha-right_.alpha_eq>0.2f))
                {
                    left_.delta_init = false;
                    right_.delta_init = false;
                    balance_state_ = BalanceState::GoStair;
                    going_stair_ = false;
                    airprotect_cnt_ = 0;
                }
            }

            if (input.ifjump) 
            { 
                balance_state_ = BalanceState::Jump; 
                jump_stage_ = JumpStage::Extending;
                jumpair_cnt_ = 0;
                airprotect_cnt_ = 0;
                maintain_yaw_ = yaw;
            }

            if (input.spin)
            {
                balance_state_ = BalanceState::Spin;
            }

            if (input.iffly)
            {
                if (!flying_)
                {
                    flying_ = true;
                    target_len_ = kLFly;
                }
                else
                {
                    flying_ = false;
                    target_len_ = kLMin;
                }
            }

            if (!going_stair_ && !flying_)
            {
                target_len_ = numeric::float_constrain(input.cmd_len, kLMin, kLMax);
            }

            cmd_len_ = len_slope_.update_value(target_len_);

            fl_[0] = left_.len_control(cmd_len_+roll_pd_.result_) + kGravityFeedforward - left_.Fs;
            fr_[0] = right_.len_control(cmd_len_-roll_pd_.result_) + kGravityFeedforward - right_.Fs;

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            airprotect_cnt_ ++;
            if (airprotect_cnt_ < 500)
                output_.normal = false;
            else
            {
                output_.normal = true;
                len_slope_.set_path(0.00027f);
            }
                
            offground_ = (N<0.0f) && (left_.dlen > 0.05f) && (right_.dlen > 0.05f) && (airprotect_cnt_>500);
            if (offground_) 
            {
                balance_state_ = BalanceState::OffGround;
            }

            if (left_.alpha >= 0.8f || right_.alpha >= 0.8f)
            {
                balance_state_ = BalanceState::Relax;
                left_.delta_init = false;
                right_.delta_init = false;
                break;
            }

            left_.len_pid().tuning(len_pd_kp_, len_pd_ki_, len_pd_kd_);
            right_.len_pid().tuning(len_pd_kp_, len_pd_ki_, len_pd_kd_);
            break;
        }

        case BalanceState::OffGround:
        {
            ref_x_[0] = observed_x_[0];
            ref_x_[1] = observed_x_[1];
            ref_x_[2] = observed_x_[2];
            ref_x_[3] = observed_x_[3];
            ref_x_[4] = pitch;
            ref_x_[5] = 0.0f;
            ref_x_[6] = pitch;
            ref_x_[7] = 0.0f;
            ref_x_[8] = observed_x_[8];
            ref_x_[9] = observed_x_[9];            
            lqr_.mode = LqrMode::Low;
            lqr_.update(left_.len, right_.len);

            tw_left_ = 0.0f;
            tw_right_ = 0.0f;
            fl_[1] = lqr_.torque_out[2]*0.4f;
            fr_[1] = lqr_.torque_out[3]*0.4f;
            fl_[0] = 0.0f;
            fr_[0] = 0.0f;
            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            landing_cnt_++;

            if (flying_)
                landing_ = (left_.dlen < -0.05f) && (right_.dlen < -0.05f) && (landing_cnt_>100);
            else
                landing_ = (left_.dlen < -0.0f) && (right_.dlen < -0.0f);

            if (left_.alpha >= 0.8f || right_.alpha >= 0.8f)
            {
                balance_state_ = BalanceState::Relax;
                left_.delta_init = false;
                right_.delta_init = false;
                break;
            }

            if (landing_) 
            {
                landing_cnt_ = 0;
                airprotect_cnt_ = 0;
                balance_state_ = BalanceState::Normal;
                just_offground_ = true;
                target_len_ = kLMin;
                len_slope_.set_default(left_.len);
                if (flying_)
                    len_slope_.set_path(0.0006f);
                else
                    len_slope_.set_path(0.0009f);
                flying_ = false;
            }
            break;
        }

        case BalanceState::Spin:
        {
            /* [x, dx, yaw, dyaw, alphal, dalphal, alphar, dalphar, theta, dtheta] */
            ref_x_[0] = input.cmd_x;
            ref_x_[1] = input.cmd_v;
            ref_x_[2] = input.cmd_yaw;
            ref_x_[3] = input.cmd_dyaw;
            ref_x_[4] = left_.alpha_eq-0.03f;
            ref_x_[5] = 0.0f;
            ref_x_[6] = right_.alpha_eq-0.03f;
            ref_x_[7] = 0.0f;
            ref_x_[8] = 0.0f;//pitch_eq;
            ref_x_[9] = 0.0f;

            lqr_.mode = LqrMode::Spin;
            lqr_.update(left_.len, right_.len);

            tw_left_ = lqr_.torque_out[0];
            tw_right_ = lqr_.torque_out[1];
            fl_[1] = lqr_.torque_out[2];
            fr_[1] = lqr_.torque_out[3];

            roll_pd_.ref_ = 0.0f;
            roll_pd_.fdb_ = input.roll;
            roll_pd_.update_result(input.gyro_r);

            len_slope_.set_path(kSpinLenAmp * kSpinLenOmega * 0.001f * 1.2f);
            cmd_len_ = len_slope_.update_value(input.cmd_len);

            fl_[0] = left_.len_control(cmd_len_+roll_pd_.result_)+kGravityFeedforward-left_.Fs;
            fr_[0] = right_.len_control(cmd_len_-roll_pd_.result_)+kGravityFeedforward-right_.Fs;

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            if (!input.spin) 
            {
                // odom_.reset();
                balance_state_ = BalanceState::Normal; 
            }

            left_.len_pid().tuning(len_pd_kp_, len_pd_ki_, len_pd_kd_);
            right_.len_pid().tuning(len_pd_kp_, len_pd_ki_, len_pd_kd_);
            break;
        }

        case BalanceState::GoStair:
        {
            tw_left_ = 0.0f;
            tw_right_ = 0.0f;
            fl_[0] = 0.0f;
            fl_[1] = left_.phi_control(numeric::kPi, 10.0f, 5.0f, 0.01f, true);
            fr_[0] = 0.0f;
            fr_[1] = right_.phi_control(numeric::kPi, 10.0f, 5.0f, 0.01f, true);
            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);

            if (left_.flat && right_.flat)
            {
                balance_state_ = BalanceState::Neutral;
                left_.delta_init = false;
                right_.delta_init = false;
            }
            break;
        }

        case BalanceState::Jump:
        {
            switch (jump_stage_) 
            {
                case JumpStage::Dont:
                {
                    balance_state_ = BalanceState::Normal;
                    break;
                }

                case JumpStage::Extending:
                {
                    ref_x_[0] = 0.0f;
                    ref_x_[1] = 0.0f;
                    ref_x_[2] = maintain_yaw_;
                    ref_x_[3] = 0.0f;
                    ref_x_[4] = left_.alpha_eq;
                    ref_x_[5] = 0.0f;
                    ref_x_[6] = right_.alpha_eq;
                    ref_x_[7] = 0.0f;
                    ref_x_[8] = 0.0f;
                    ref_x_[9] = 0.0f;

                    lqr_.mode = LqrMode::Low;
                    lqr_.update(left_.len, right_.len);

                    tw_left_ = lqr_.torque_out[0];
                    tw_right_ = lqr_.torque_out[1];
                    fl_[1] = lqr_.torque_out[2];
                    fr_[1] = lqr_.torque_out[3];
                    fl_[0] = 700.0f;
                    fr_[0] = 700.0f;

                    if (left_.len>=0.3f && right_.len>=0.3f)
                    {
                        jumpair_cnt_ = 0;
                        jump_stage_ = JumpStage::InAir;
                    }

                    break;
                }

                case JumpStage::InAir:
                {
                    odom_.reset();

                    jumpair_cnt_++;

                    ref_x_[0] = observed_x_[0];
                    ref_x_[1] = observed_x_[1];
                    ref_x_[2] = observed_x_[2];
                    ref_x_[3] = observed_x_[3];
                    ref_x_[4] = left_.alpha_eq;
                    ref_x_[5] = 0.0f;
                    ref_x_[6] = right_.alpha_eq;
                    ref_x_[7] = 0.0f;
                    ref_x_[8] = 0.0f;
                    ref_x_[9] = 0.0f;            
                    lqr_.mode = LqrMode::Low;
                    lqr_.update(left_.len, right_.len);

                    tw_left_ = 0.0f;
                    tw_right_ = 0.0f;
                    fl_[1] = lqr_.torque_out[2]*0.4f;
                    fr_[1] = lqr_.torque_out[3]*0.4f;
                    fl_[0] = left_.len_control(kLMin)-left_.Fs;
                    fr_[0] = right_.len_control(kLMin)-right_.Fs;

                    if (jumpair_cnt_ > 500)
                    {
                        target_len_ = kLMin;
                        len_slope_.set_default(left_.len);
                        balance_state_ = BalanceState::Normal;
                        jump_stage_ = JumpStage::Dont;
                    }

                    break;
                }

                default:
                    break;
            }

            left_.torque_control(fl_, tw_left_);
            right_.torque_control(fr_, tw_right_);
            break;
        }

        default:
            break;
        }

  publish_telemetry(pitch);
}

}  // namespace application
