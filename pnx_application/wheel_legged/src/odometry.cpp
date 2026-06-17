#include "odometry.hpp"

#include "arm_math.h"

namespace application {

VelFusionKf::VelFusionKf() : filter::KalmanFilter(3, 0, 2) {
  std::memcpy(f_data_, kAInit, sizeof(kAInit));
  std::memcpy(h_data_, kHInit, sizeof(kHInit));
  std::memcpy(q_data_, kQInit, sizeof(kQInit));
  std::memcpy(r_data_, kRInit, sizeof(kRInit));
  std::memcpy(p_data_, kPInit, sizeof(kPInit));
}

void VelFusionKf::reset() {
  std::memset(x_hat_data_, 0, sizeof(float) * state_size_);
  std::memset(x_hat_minus_data_, 0, sizeof(float) * state_size_);
  std::memcpy(p_data_, kPInit, sizeof(kPInit));
}

void VelFusionKf::update_measurement(float velocity, float acceleration_x) {
  measured_vector_[0] = velocity;
  measured_vector_[1] = acceleration_x;
  KalmanFilter::update();
}

float VelFusionKf::x_hat() const { return x_hat_data_[0]; }

float VelFusionKf::v_hat() const { return x_hat_data_[1]; }

void Odometry::update(const float* quaternion, const float* acc, float vel, float yaw) {
  x = 0.0f;
  v = 0.0f;
  az = 0.0f;

  float temp[4] = {0};
  float a_world[4] = {0};
  const float a_body[4] = {0, acc[0], acc[1], acc[2]};
  const float quaternion_conj[4] = {quaternion[0], -quaternion[1], -quaternion[2],
                                    -quaternion[3]};
  arm_quaternion_product_f32(quaternion, a_body, temp, 1);
  arm_quaternion_product_f32(temp, quaternion_conj, a_world, 1);

  const float a_x = a_world[1] * arm_cos_f32(yaw) + a_world[2] * arm_sin_f32(yaw);
  vel_kf_.update_measurement(vel, a_x);
  v = vel_kf_.v_hat();
  x = vel_kf_.x_hat();
  az = a_world[3];
}

void Odometry::reset() {
  vel_kf_.reset();
  x = 0.0f;
  v = 0.0f;
}

}  // namespace application
