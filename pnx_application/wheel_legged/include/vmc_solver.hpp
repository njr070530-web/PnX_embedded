#pragma once

#include "numeric.hpp"
#include "wheel_legged_types.hpp"

#include "arm_math.h"

namespace application {

class VmcSolver {
 protected:
  float J_mat[4] = {};
  float JT_mat[4] = {};
  float JT_inv_mat[4] = {};

  float phi1 = 0.0f;
  float phi4 = 0.0f;

  float len = 0.0f;
  float phi = numeric::kPi * 0.5f;
  float alpha = 0.0f;

  float CoorC[2] = {};
  float CoorB[2] = {};
  float U2 = 0.0f;
  float CoorD[2] = {};
  float U3 = 0.0f;

  float Fs = 0.0f;

  void CalcSpringForce();

 public:
  void Resolve(float phi1_in, float phi4_in);
  void VMCCal(float* F, float* T);
  void VMCRevCal(float* F, float* T);
  void VMCVelCal(float* phi_dot, float* v_dot);

  float GetLen() const { return len; }
  float GetPhi() const { return phi; }
  float GetPhi4() const { return phi4; }
  float GetPhi1() const { return phi1; }
  float GetFs() const { return Fs; }
};

}  // namespace application
