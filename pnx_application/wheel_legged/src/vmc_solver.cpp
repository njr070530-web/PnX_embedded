#include "vmc_solver.hpp"

#include <cmath>

namespace application {

void VmcSolver::CalcSpringForce() {
  // P 点（固定在 L1 上，随 phi1 转动）
  const float ang_P = phi1 + kSpringAngle - numeric::kPi * 0.5f;
  const float Px = kSpringD1 * arm_cos_f32(ang_P);
  const float Py = kSpringD1 * arm_sin_f32(ang_P);

  // Q 点（B + d2 沿 phi2 方向）
  const float cos1 = arm_cos_f32(phi1);
  const float sin1 = arm_sin_f32(phi1);
  const float cos2 = arm_cos_f32(U2);
  const float sin2 = arm_sin_f32(U2);
  const float Qx = kL1 * cos1 + kSpringD2 * cos2;
  const float Qy = kL1 * sin1 + kSpringD2 * sin2;

  // 弹簧力向量（恒力）
  const float dPQx = Qx - Px;
  const float dPQy = Qy - Py;
  const float ls = sqrtf(dPQx * dPQx + dPQy * dPQy);
  if (ls < 1e-5f) {
    Fs = 0.0f;
    return;
  }

  const float Fsx = kSpringForce * dPQx / ls;
  const float Fsy = kSpringForce * dPQy / ls;

  // d(phi2)/d(phi_i)
  const float s23 = arm_sin_f32(U2 - U3);
  if (fabsf(s23) < 0.05f) {
    Fs = 0.0f;
    return;
  }

  const float inv_L2s23 = 1.0f / (kL2 * s23);
  const float dphi2_dphi1 = kL1 * arm_sin_f32(U3 - phi1) * inv_L2s23;
  const float dphi2_dphi4 = kL1 * arm_sin_f32(phi4 - U3) * inv_L2s23;

  // d(Q-P)/d(phi_i)
  // dP/d(phi1) = (-kSpringD1*sin(ang_P), kSpringD1*cos(ang_P)) = (Py, -Px) 旋转
  // ang_P = phi1 + const，故 d(ang_P)/d(phi1) = 1
  const float dPx_d1 = -kSpringD1 * arm_sin_f32(ang_P);
  const float dPy_d1 = kSpringD1 * arm_cos_f32(ang_P);

  const float dQx_d1 = -kL1 * sin1 - kSpringD2 * sin2 * dphi2_dphi1;
  const float dQy_d1 = kL1 * cos1 + kSpringD2 * cos2 * dphi2_dphi1;

  // dQ/d(phi4)（P 不依赖 phi4）
  const float dQx_d4 = -kSpringD2 * sin2 * dphi2_dphi4;
  const float dQy_d4 = kSpringD2 * cos2 * dphi2_dphi4;

  // 等效关节力矩 tau = Js^T * Fs
  const float ddx_d1 = dQx_d1 - dPx_d1;
  const float ddy_d1 = dQy_d1 - dPy_d1;

  const float tau_s1 = Fsx * ddx_d1 + Fsy * ddy_d1;
  const float tau_s4 = Fsx * dQx_d4 + Fsy * dQy_d4;

  // 映射到虚腿广义力 [F_eq, tau_p]
  Fs = JT_inv_mat[0] * tau_s1 + JT_inv_mat[1] * tau_s4;
}

void VmcSolver::Resolve(float phi1_in, float phi4_in) {
  phi1 = phi1_in;
  phi4 = phi4_in;

  const float sin1 = arm_sin_f32(phi1);
  const float cos1 = arm_cos_f32(phi1);
  const float sin4 = arm_sin_f32(phi4);
  const float cos4 = arm_cos_f32(phi4);

  const float xdb = kL1 * (cos4 - cos1);
  const float ydb = kL1 * (sin4 - sin1);

  const float A0 = 2.0f * kL2 * xdb;
  const float B0 = 2.0f * kL2 * ydb;
  const float C0 = xdb * xdb + ydb * ydb;

  float u2t = 0.0f;
  arm_atan2_f32((B0 + sqrtf(A0 * A0 + B0 * B0 - C0 * C0)), (A0 + C0), &u2t);
  U2 = 2.0f * u2t;

  CoorB[0] = kL1 * cos1;
  CoorB[1] = kL1 * sin1;

  CoorC[0] = CoorB[0] + kL2 * arm_cos_f32(U2);
  CoorC[1] = CoorB[1] + kL2 * arm_sin_f32(U2);

  CoorD[0] = kL1 * cos4;
  CoorD[1] = kL1 * sin4;

  float u3t = 0.0f;
  arm_atan2_f32((CoorD[1] - CoorC[1]), (CoorD[0] - CoorC[0]), &u3t);
  U3 = numeric::kPi + u3t;

  arm_atan2_f32(CoorC[1], CoorC[0], &phi);
  len = sqrtf(CoorC[0] * CoorC[0] + CoorC[1] * CoorC[1]);

  const float sin32 = arm_sin_f32(U3 - U2);
  const float sin12 = arm_sin_f32(phi1 - U2);
  const float sin34 = arm_sin_f32(U3 - phi4);
  const float cos03 = arm_cos_f32(phi - U3);
  const float cos02 = arm_cos_f32(phi - U2);
  const float sin03 = arm_sin_f32(phi - U3);
  const float sin02 = arm_sin_f32(phi - U2);

  J_mat[0] = kL1 * sin03 * sin12 / sin32;
  J_mat[1] = kL1 * sin02 * sin34 / sin32;
  J_mat[2] = kL1 * cos03 * sin12 / (sin32 * len);
  J_mat[3] = kL1 * cos02 * sin34 / (sin32 * len);

  JT_mat[0] = kL1 * sin03 * sin12 / sin32;
  JT_mat[1] = kL1 * cos03 * sin12 / (sin32 * len);
  JT_mat[2] = kL1 * sin02 * sin34 / sin32;
  JT_mat[3] = kL1 * cos02 * sin34 / (sin32 * len);

  JT_inv_mat[0] = -cos02 / (sin12 * kL1);
  JT_inv_mat[1] = cos03 / (sin34 * kL1);
  JT_inv_mat[2] = sin02 * len / (sin12 * kL1);
  JT_inv_mat[3] = -sin03 * len / (sin34 * kL1);

  CalcSpringForce();
}

void VmcSolver::VMCCal(float* F, float* T) {
  T[0] = JT_mat[0] * F[0] + JT_mat[1] * F[1];
  T[1] = JT_mat[2] * F[0] + JT_mat[3] * F[1];
}

void VmcSolver::VMCRevCal(float* F, float* T) {
  F[0] = JT_inv_mat[0] * T[0] + JT_inv_mat[1] * T[1];
  F[1] = JT_inv_mat[2] * T[0] + JT_inv_mat[3] * T[1];
}

void VmcSolver::VMCVelCal(float* phi_dot, float* v_dot) {
  v_dot[0] = J_mat[0] * phi_dot[0] + J_mat[1] * phi_dot[1];
  v_dot[1] = J_mat[2] * phi_dot[0] + J_mat[3] * phi_dot[1];
}

}  // namespace application
