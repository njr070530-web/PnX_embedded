#pragma once

#include "lqr_coefficients.hpp"
#include "numeric.hpp"
#include "wheel_legged_types.hpp"

#include <cmath>
#include <cstdint>

namespace application {

enum class LqrMode : uint8_t {
  Low = 0,
  High,
  Spin,
};

class LqrController {
 public:
  LqrController(float* ref_x, float* observed_x);

  LqrMode mode = LqrMode::Low;
  float torque_out[4] = {0.0f, 0.0f, 0.0f, 0.0f};

  void update(float left_len, float right_len);

 private:
  float k_buf_[40] = {};
  float* ref_x_ = nullptr;
  float* observed_x_ = nullptr;
};

}  // namespace application
