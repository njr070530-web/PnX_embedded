#include "lqr_controller.hpp"

namespace application {

LqrController::LqrController(float* ref_x, float* observed_x)
    : ref_x_(ref_x), observed_x_(observed_x) {}

void LqrController::update(float left_len, float right_len) {
  float llen = left_len < kLMin ? kLMin : left_len;
  float rlen = right_len < kLMin ? kLMin : right_len;
  llen = llen > kLMax ? kLMax : llen;
  rlen = rlen > kLMax ? kLMax : rlen;
  llen = std::roundf(llen * 100.0f) / 100.0f;
  rlen = std::roundf(rlen * 100.0f) / 100.0f;

  const float (*coeffs)[6] = LQRKLowcoeffs;
  switch (mode) {
    case LqrMode::High:
      coeffs = LQRKHighcoeffs;
      break;
    case LqrMode::Spin:
      coeffs = LQRKSpincoeffs;
      break;
    default:
      coeffs = LQRKLowcoeffs;
      break;
  }

  for (int i = 0; i < 40; ++i) {
    k_buf_[i] = coeffs[i][0] + coeffs[i][1] * llen + coeffs[i][2] * rlen +
                coeffs[i][3] * llen * llen + coeffs[i][4] * llen * rlen +
                coeffs[i][5] * rlen * rlen;
  }

  float err[10] = {};
  for (int i = 0; i < 10; ++i) {
    err[i] = observed_x_[i] - ref_x_[i];
  }

  for (int i = 0; i < 4; ++i) {
    float temp = 0.0f;
    for (int j = 0; j < 10; ++j) {
      temp += k_buf_[i * 10 + j] * err[j];
    }
    torque_out[i] = temp;
  }

  torque_out[0] = numeric::float_constrain(torque_out[0], -kWheelTorqueMax, kWheelTorqueMax);
  torque_out[1] = numeric::float_constrain(torque_out[1], -kWheelTorqueMax, kWheelTorqueMax);
  torque_out[2] = numeric::float_constrain(torque_out[2], -kHipTorqueMax, kHipTorqueMax);
  torque_out[3] = numeric::float_constrain(torque_out[3], -kHipTorqueMax, kHipTorqueMax);
}

}  // namespace application
