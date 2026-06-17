#pragma once

#include "kalman_filter.hpp"

#include <cstdint>
#include <cstring>

namespace application {

constexpr float kOdometryDt = 0.001f;

class VelFusionKf : public filter::KalmanFilter {
 public:
  VelFusionKf();

  void reset();
  void update_measurement(float velocity, float acceleration_x);
  float x_hat() const;
  float v_hat() const;

 private:
  static constexpr float kAInit[9] = {1, kOdometryDt, kOdometryDt * kOdometryDt / 2, 0, 1,
                                      kOdometryDt, 0, 0, 1};
  static constexpr float kQInit[9] = {
      kOdometryDt * kOdometryDt * kOdometryDt / 20 * 5.0f,
      kOdometryDt * kOdometryDt * kOdometryDt * kOdometryDt / 8 * 5.0f,
      kOdometryDt * kOdometryDt * kOdometryDt / 6 * 5.0f,
      kOdometryDt * kOdometryDt * kOdometryDt * kOdometryDt / 8 * 5.0f,
      kOdometryDt * kOdometryDt * kOdometryDt / 3 * 5.0f,
      kOdometryDt * kOdometryDt / 2 * 5.0f,
      kOdometryDt * kOdometryDt * kOdometryDt / 6 * 5.0f,
      kOdometryDt * kOdometryDt / 2 * 5.0f,
      kOdometryDt * 5.0f};
  static constexpr float kHInit[6] = {0, 1, 0, 0, 0, 1};
  static constexpr float kPInit[9] = {10, 0, 0, 0, 10, 0, 0, 0, 10};
  static constexpr float kRInit[4] = {0.1f, 0, 0, 50.0f};
};

class Odometry {
 public:
  float x = 0.0f;
  float v = 0.0f;
  float az = 0.0f;

  void update(const float* quaternion, const float* acc, float vel, float yaw);
  void reset();

 private:
  VelFusionKf vel_kf_;
};

}  // namespace application
