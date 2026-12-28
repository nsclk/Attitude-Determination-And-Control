/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: fsw_adcs_step.c
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

/* Include Files */
#include "fsw_adcs_step.h"
#include "mldivide.h"
#include "mrdivide_helper.h"
#include <math.h>
#include <string.h>

/* Function Declarations */
static void rotvec_to_quat(const double dtheta[3], double dq[4]);

/* Function Definitions */
/*
 * ROTVEC_TO_QUAT Exact exponential map exp(0.5*dtheta) -> unit quaternion.
 *
 * Arguments    : const double dtheta[3]
 *                double dq[4]
 * Return Type  : void
 */
static void rotvec_to_quat(const double dtheta[3], double dq[4])
{
  double ang2;
  ang2 =
      (dtheta[0] * dtheta[0] + dtheta[1] * dtheta[1]) + dtheta[2] * dtheta[2];
  if (ang2 > 1.0E-16) {
    double half_ang;
    double scale;
    ang2 = sqrt(ang2);
    half_ang = 0.5 * ang2;
    scale = sin(half_ang) / ang2;
    dq[0] = cos(half_ang);
    dq[1] = scale * dtheta[0];
    dq[2] = scale * dtheta[1];
    dq[3] = scale * dtheta[2];
  } else {
    double scale;
    scale = 0.5 - ang2 / 48.0;
    dq[0] = 1.0 - 0.125 * ang2;
    dq[1] = scale * dtheta[0];
    dq[2] = scale * dtheta[1];
    dq[3] = scale * dtheta[2];
  }
}

/*
 * FSW_ADCS_STEP Pure-functional, malloc-free, fixed-size double flight
 *  software core for 1U LEO CubeSat ADCS (MATLAB Coder / Embedded Coder
 *  ANSI C99 and Simulink MATLAB Function block compatible).
 *
 *  Implements per control cycle:
 *    1. 9-state MEKF (attitude dtheta, gyro bias bg, mag bias bm) with exact
 *       3D LVLH propagation (singularity-free over all SO(3) orientations)
 *    2. Multi-sensor Joseph-form measurement fusion:
 *       - Digital Sun Sensor (outside eclipse)
 *       - -Z_B Zenith Star Tracker (arcsec multiplicative quaternion residual)
 *       - 3-axis Magnetometer with chi-square NIS & per-axis FDI isolation
 *    3. Autonomous Mode Manager & Fault-Tolerant Active Control:
 *       - Mode 1: Critically-damped magnetorquer B-dot detumbling
 *       - Mode 2: 3-axis quaternion PD + gyroscopic decoupling on Reaction
 *                 Wheels with saturation protection + continuous MTQ dumping
 *
 *  Conventions (100% matched to HW1-HW5 & Phase 2 ADCS):
 *    - Scalar-first unit quaternion q = [qs; qv] (passive Orbit->Body DCM)
 *    - A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
 *    - A(q1 (x) q2) = A(q2) * A(q1)
 *    - Small multiplicative error: q_true = q_hat (x) [1; 0.5*dtheta]
 *    - Star Tracker residual: nu_st = 2 * vec(conj(q_hat) (x) q_st_meas)
 *      (sign-corrected so q_err(1) >= 0) => H_st = [I3, 0, 0]
 *
 * Arguments    : double t_s
 *                double dt
 *                const double q_prev[4]
 *                const double bg_prev[3]
 *                const double bm_prev[3]
 *                const double P_prev[81]
 *                const double B_meas_uT[3]
 *                const double H_orb_uT[3]
 *                const double sun_meas[3]
 *                const double sun_orb[3]
 *                double sun_valid
 *                const double q_st_meas[4]
 *                double st_valid
 *                const double w_gyro_meas[3]
 *                const double h_rw_meas[3]
 *                double mode_cmd
 *                const double J_diag[3]
 *                double w_orbit
 *                double t_switch_s
 *                double sigma_m_uT
 *                double sigma_sun_rad
 *                double sigma_st_xy_rad
 *                double sigma_st_z_rad
 *                double fdi_z_thresh
 *                double fdi_r_inflate
 *                double bdot_gain
 *                double pd_kp
 *                double pd_kd
 *                double dump_gain
 *                double rw_T_max
 *                double rw_h_max
 *                double mtq_m_max
 *                double q_hat[4]
 *                double bg_hat[3]
 *                double bm_hat[3]
 *                double P_next[81]
 *                double *fsw_mode
 *                double T_rw_cmd[3]
 *                double m_mtq_cmd[3]
 *                double *nis_mag
 *                double fault_flags[3]
 *                double *att_err_cov_deg
 * Return Type  : void
 */
void fsw_adcs_step(
    double t_s, double dt, const double q_prev[4], const double bg_prev[3],
    const double bm_prev[3], const double P_prev[81], const double B_meas_uT[3],
    const double H_orb_uT[3], const double sun_meas[3], const double sun_orb[3],
    double sun_valid, const double q_st_meas[4], double st_valid,
    const double w_gyro_meas[3], const double h_rw_meas[3], double mode_cmd,
    const double J_diag[3], double w_orbit, double t_switch_s,
    double sigma_m_uT, double sigma_sun_rad, double sigma_st_xy_rad,
    double sigma_st_z_rad, double fdi_z_thresh, double fdi_r_inflate,
    double bdot_gain, double pd_kp, double pd_kd, double dump_gain,
    double rw_T_max, double rw_h_max, double mtq_m_max, double q_hat[4],
    double bg_hat[3], double bm_hat[3], double P_next[81], double *fsw_mode,
    double T_rw_cmd[3], double m_mtq_cmd[3], double *nis_mag,
    double fault_flags[3], double *att_err_cov_deg)
{
  static const double S_m_tmp[9] = {1.0E-12, 0.0, 0.0, 0.0,    1.0E-12,
                                    0.0,     0.0, 0.0, 1.0E-12};
  static const double y[9] = {1.0E-18, 0.0, 0.0, 0.0,    1.0E-18,
                              0.0,     0.0, 0.0, 1.0E-18};
  static const signed char I9[81] = {
      1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
  static const signed char a[27] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0,
                                    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  static const signed char iv1[27] = {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
                                      0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0};
  static const signed char b[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  static const signed char iv[9] = {-1, 0, 0, 0, -1, 0, 0, 0, -1};
  double A_c[81];
  double F[81];
  double P[81];
  double b_F[81];
  double dv[81];
  double H_s[27];
  double K_s[27];
  double b_H_s[27];
  double R_m_eff[9];
  double R_s[9];
  double S_m_eff[9];
  double S_s[9];
  double dv1[9];
  double q_st_u[4];
  double nu_m[3];
  double w_bi_pred[3];
  double b_q_hat;
  double c_q_hat;
  double d;
  double d_q_hat;
  double e_q_hat;
  double f_q_hat;
  double g_q_hat;
  double h_q_hat;
  double i_q_hat;
  double j_q_hat;
  double nrm;
  double q_err_idx_1;
  double q_err_idx_2;
  double q_err_idx_3;
  double sn_meas;
  double w_bi_hat_idx_1;
  double w_bi_hat_idx_2;
  int A_c_tmp;
  int b_A_c_tmp;
  int i;
  int i1;
  /*     %% Fixed-Size Constants */
  /*  Discrete MEKF process noise densities (matched to adcs_config.m) */
  /*  (2.5e-4)^2 [rad^2/s] */
  /*  (2.0e-6)^2 [rad^2/s^3] */
  /*  (1.0e-4)^2 [uT^2/s] */
  /*     %% 1. State Initialization & Exact 3D LVLH Time Update */
  /*  QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely. */
  nrm = sqrt(((q_prev[0] * q_prev[0] + q_prev[1] * q_prev[1]) +
              q_prev[2] * q_prev[2]) +
             q_prev[3] * q_prev[3]);
  if (nrm > 1.0E-12) {
    q_hat[0] = q_prev[0] / nrm;
    q_hat[1] = q_prev[1] / nrm;
    q_hat[2] = q_prev[2] / nrm;
    q_hat[3] = q_prev[3] / nrm;
  } else {
    q_hat[0] = 1.0;
    q_hat[1] = 0.0;
    q_hat[2] = 0.0;
    q_hat[3] = 0.0;
  }
  /*  QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
   */
  /*  Exact exponential quaternion propagation */
  bg_hat[0] = bg_prev[0];
  bm_hat[0] = bm_prev[0];
  d = w_gyro_meas[0] - bg_prev[0];
  w_bi_pred[0] = d;
  nu_m[0] =
      (d + w_orbit * (2.0 * (q_hat[1] * q_hat[2] + q_hat[0] * q_hat[3]))) * dt;
  bg_hat[1] = bg_prev[1];
  bm_hat[1] = bm_prev[1];
  d = w_gyro_meas[1] - bg_prev[1];
  w_bi_pred[1] = d;
  nu_m[1] = (d + w_orbit * (((q_hat[0] * q_hat[0] - q_hat[1] * q_hat[1]) +
                             q_hat[2] * q_hat[2]) -
                            q_hat[3] * q_hat[3])) *
            dt;
  bg_hat[2] = bg_prev[2];
  bm_hat[2] = bm_prev[2];
  d = w_gyro_meas[2] - bg_prev[2];
  nu_m[2] =
      (d + w_orbit * (2.0 * (q_hat[2] * q_hat[3] - q_hat[0] * q_hat[1]))) * dt;
  rotvec_to_quat(nu_m, q_st_u);
  /*  QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions. */
  nrm = q_hat[0];
  q_err_idx_1 = q_hat[1];
  q_err_idx_2 = q_hat[2];
  q_err_idx_3 = q_hat[3];
  b_q_hat = q_hat[0];
  c_q_hat = q_hat[1];
  d_q_hat = q_hat[2];
  w_bi_hat_idx_1 = q_hat[3];
  w_bi_hat_idx_2 = q_hat[0];
  sn_meas = q_hat[1];
  e_q_hat = q_hat[2];
  f_q_hat = q_hat[3];
  g_q_hat = q_hat[0];
  h_q_hat = q_hat[1];
  i_q_hat = q_hat[2];
  j_q_hat = q_hat[3];
  q_hat[0] =
      ((nrm * q_st_u[0] - q_err_idx_1 * q_st_u[1]) - q_err_idx_2 * q_st_u[2]) -
      q_err_idx_3 * q_st_u[3];
  q_hat[1] =
      ((b_q_hat * q_st_u[1] + q_st_u[0] * c_q_hat) + d_q_hat * q_st_u[3]) -
      q_st_u[2] * w_bi_hat_idx_1;
  q_hat[2] = ((w_bi_hat_idx_2 * q_st_u[2] - sn_meas * q_st_u[3]) +
              q_st_u[0] * e_q_hat) +
             q_st_u[1] * f_q_hat;
  q_hat[3] =
      ((g_q_hat * q_st_u[3] + h_q_hat * q_st_u[2]) - q_st_u[1] * i_q_hat) +
      q_st_u[0] * j_q_hat;
  /*  QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely. */
  nrm =
      sqrt(((q_hat[0] * q_hat[0] + q_hat[1] * q_hat[1]) + q_hat[2] * q_hat[2]) +
           q_hat[3] * q_hat[3]);
  if (nrm > 1.0E-12) {
    q_hat[0] /= nrm;
    q_hat[1] /= nrm;
    q_hat[2] /= nrm;
    q_hat[3] /= nrm;
  } else {
    q_hat[0] = 1.0;
    q_hat[1] = 0.0;
    q_hat[2] = 0.0;
    q_hat[3] = 0.0;
  }
  /*  2nd-order discrete state transition matrix F = I + Ac*dt + 0.5*(Ac*dt)^2
   */
  memset(&A_c[0], 0, 81U * sizeof(double));
  /*  SKEW3 3x3 skew-symmetric cross-product matrix [v]_x. */
  /*  ========================================================================
   */
  /*   LOCAL FIXED-SIZE CODEGEN-SAFE HELPER FUNCTIONS */
  /*  =========================================================================
   */
  A_c[0] = -0.0;
  A_c[9] = d;
  A_c[18] = -w_bi_pred[1];
  A_c[1] = -d;
  A_c[10] = -0.0;
  A_c[19] = w_bi_pred[0];
  A_c[2] = w_bi_pred[1];
  A_c[11] = -w_bi_pred[0];
  A_c[20] = -0.0;
  for (i = 0; i < 3; i++) {
    A_c_tmp = 9 * (i + 3);
    A_c[A_c_tmp] = iv[3 * i];
    A_c[A_c_tmp + 1] = iv[3 * i + 1];
    A_c[A_c_tmp + 2] = iv[3 * i + 2];
  }
  for (i = 0; i < 81; i++) {
    A_c[i] *= dt;
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += A_c[i + 9 * A_c_tmp] * A_c[A_c_tmp + 9 * i1];
      }
      F[i + 9 * i1] = d;
    }
  }
  /*  Discrete-time process noise covariance Q_d */
  nrm = dt * dt;
  for (i = 0; i < 81; i++) {
    F[i] = (A_c[i] + (double)I9[i]) + 0.5 * F[i];
    A_c[i] = 0.0;
  }
  q_err_idx_1 = 6.25E-8 * dt + 1.3333333333333332E-12 * (nrm * dt);
  for (i = 0; i < 3; i++) {
    A_c[9 * i] = q_err_idx_1 * (double)b[3 * i];
    A_c[9 * i + 1] = q_err_idx_1 * (double)b[3 * i + 1];
    A_c[9 * i + 2] = q_err_idx_1 * (double)b[3 * i + 2];
  }
  q_err_idx_1 = -2.0E-12 * nrm;
  for (i = 0; i < 9; i++) {
    S_s[i] = q_err_idx_1 * (double)b[i];
  }
  q_err_idx_1 = 4.0E-12 * dt;
  nrm = 1.0E-8 * dt;
  for (i = 0; i < 3; i++) {
    signed char i2;
    d = S_s[3 * i];
    A_c_tmp = 9 * (i + 3);
    A_c[A_c_tmp] = d;
    A_c[9 * i + 3] = d;
    i2 = b[3 * i];
    A_c[A_c_tmp + 3] = q_err_idx_1 * (double)i2;
    b_A_c_tmp = 9 * (i + 6);
    A_c[b_A_c_tmp + 6] = nrm * (double)i2;
    i1 = 3 * i + 1;
    d = S_s[i1];
    A_c[A_c_tmp + 1] = d;
    A_c[9 * i + 4] = d;
    i2 = b[i1];
    A_c[A_c_tmp + 4] = q_err_idx_1 * (double)i2;
    A_c[b_A_c_tmp + 7] = nrm * (double)i2;
    i1 = 3 * i + 2;
    d = S_s[i1];
    A_c[A_c_tmp + 2] = d;
    A_c[9 * i + 5] = d;
    i2 = b[i1];
    A_c[A_c_tmp + 5] = q_err_idx_1 * (double)i2;
    A_c[b_A_c_tmp + 8] = nrm * (double)i2;
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      A_c_tmp = i1 + 9 * i;
      dv[A_c_tmp] = 0.5 * (P_prev[A_c_tmp] + P_prev[i + 9 * i1]);
    }
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += F[i + 9 * A_c_tmp] * dv[A_c_tmp + 9 * i1];
      }
      b_F[i + 9 * i1] = d;
    }
    for (i1 = 0; i1 < 9; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += b_F[i + 9 * A_c_tmp] * F[i1 + 9 * A_c_tmp];
      }
      A_c_tmp = i + 9 * i1;
      P[A_c_tmp] = d + A_c[A_c_tmp];
    }
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      A_c_tmp = i1 + 9 * i;
      dv[A_c_tmp] = 0.5 * (P[A_c_tmp] + P[i + 9 * i1]);
    }
  }
  memcpy(&P[0], &dv[0], 81U * sizeof(double));
  /*     %% 2. Digital Sun Sensor Measurement Update (Bias-Free Vector, When
   * Valid) */
  if (sun_valid > 0.5) {
    sn_meas = sqrt((sun_meas[0] * sun_meas[0] + sun_meas[1] * sun_meas[1]) +
                   sun_meas[2] * sun_meas[2]);
    nrm = sqrt((sun_orb[0] * sun_orb[0] + sun_orb[1] * sun_orb[1]) +
               sun_orb[2] * sun_orb[2]);
    if ((sn_meas > 0.1) && (nrm > 0.1)) {
      /*  QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion
       * q. */
      q_err_idx_1 = q_hat[0] * q_hat[0];
      q_err_idx_2 = q_hat[1] * q_hat[1];
      q_err_idx_3 = q_hat[2] * q_hat[2];
      w_bi_hat_idx_1 = q_hat[3] * q_hat[3];
      S_s[0] = ((q_err_idx_1 + q_err_idx_2) - q_err_idx_3) - w_bi_hat_idx_1;
      w_bi_hat_idx_2 = q_hat[1] * q_hat[2];
      b_q_hat = q_hat[0] * q_hat[3];
      S_s[3] = 2.0 * (w_bi_hat_idx_2 + b_q_hat);
      c_q_hat = q_hat[1] * q_hat[3];
      d_q_hat = q_hat[0] * q_hat[2];
      S_s[6] = 2.0 * (c_q_hat - d_q_hat);
      S_s[1] = 2.0 * (w_bi_hat_idx_2 - b_q_hat);
      q_err_idx_1 -= q_err_idx_2;
      S_s[4] = (q_err_idx_1 + q_err_idx_3) - w_bi_hat_idx_1;
      q_err_idx_2 = q_hat[2] * q_hat[3];
      w_bi_hat_idx_2 = q_hat[0] * q_hat[1];
      S_s[7] = 2.0 * (q_err_idx_2 + w_bi_hat_idx_2);
      S_s[2] = 2.0 * (c_q_hat + d_q_hat);
      S_s[5] = 2.0 * (q_err_idx_2 - w_bi_hat_idx_2);
      S_s[8] = (q_err_idx_1 - q_err_idx_3) + w_bi_hat_idx_1;
      d = sun_orb[0] / nrm;
      q_err_idx_2 = sun_orb[1] / nrm;
      q_err_idx_1 = sun_orb[2] / nrm;
      for (i = 0; i < 3; i++) {
        w_bi_pred[i] =
            (S_s[i] * d + S_s[i + 3] * q_err_idx_2) + S_s[i + 6] * q_err_idx_1;
      }
      memset(&H_s[0], 0, 27U * sizeof(double));
      /*  SKEW3 3x3 skew-symmetric cross-product matrix [v]_x. */
      /*  ========================================================================
       */
      /*   LOCAL FIXED-SIZE CODEGEN-SAFE HELPER FUNCTIONS */
      /*  =========================================================================
       */
      H_s[0] = 0.0;
      H_s[3] = -w_bi_pred[2];
      H_s[6] = w_bi_pred[1];
      H_s[1] = w_bi_pred[2];
      H_s[4] = 0.0;
      H_s[7] = -w_bi_pred[0];
      H_s[2] = -w_bi_pred[1];
      H_s[5] = w_bi_pred[0];
      H_s[8] = 0.0;
      q_err_idx_1 = sigma_sun_rad * sigma_sun_rad;
      for (i = 0; i < 9; i++) {
        R_s[i] = q_err_idx_1 * (double)b[i];
      }
      for (i = 0; i < 3; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          b_A_c_tmp = i + 3 * i1;
          K_s[i1 + 9 * i] = H_s[b_A_c_tmp];
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += H_s[i + 3 * A_c_tmp] * P[A_c_tmp + 9 * i1];
          }
          b_H_s[b_A_c_tmp] = d;
        }
      }
      for (i = 0; i < 3; i++) {
        for (i1 = 0; i1 < 3; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += b_H_s[i + 3 * A_c_tmp] * K_s[A_c_tmp + 9 * i1];
          }
          A_c_tmp = i + 3 * i1;
          S_s[A_c_tmp] = d + R_s[A_c_tmp];
        }
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 3; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += P[i + 9 * A_c_tmp] * K_s[A_c_tmp + 9 * i1];
          }
          b_H_s[i + 9 * i1] = d;
        }
      }
      for (i = 0; i < 3; i++) {
        dv1[3 * i] = 0.5 * (S_s[3 * i] + S_s[i]) + y[3 * i];
        i1 = 3 * i + 1;
        dv1[i1] = 0.5 * (S_s[i1] + S_s[i + 3]) + y[i1];
        i1 = 3 * i + 2;
        dv1[i1] = 0.5 * (S_s[i1] + S_s[i + 6]) + y[i1];
        w_bi_pred[i] = sun_meas[i] / sn_meas - w_bi_pred[i];
      }
      mrdiv(b_H_s, dv1, K_s);
      d = w_bi_pred[0];
      q_err_idx_2 = w_bi_pred[1];
      q_err_idx_1 = w_bi_pred[2];
      for (i = 0; i < 9; i++) {
        S_s[i] =
            (K_s[i] * d + K_s[i + 9] * q_err_idx_2) + K_s[i + 18] * q_err_idx_1;
      }
      rotvec_to_quat(&S_s[0], q_st_u);
      /*  QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions. */
      nrm = q_hat[0];
      q_err_idx_1 = q_hat[1];
      q_err_idx_2 = q_hat[2];
      q_err_idx_3 = q_hat[3];
      b_q_hat = q_hat[0];
      c_q_hat = q_hat[1];
      d_q_hat = q_hat[2];
      w_bi_hat_idx_1 = q_hat[3];
      w_bi_hat_idx_2 = q_hat[0];
      sn_meas = q_hat[1];
      e_q_hat = q_hat[2];
      f_q_hat = q_hat[3];
      g_q_hat = q_hat[0];
      h_q_hat = q_hat[1];
      i_q_hat = q_hat[2];
      j_q_hat = q_hat[3];
      q_hat[0] = ((nrm * q_st_u[0] - q_err_idx_1 * q_st_u[1]) -
                  q_err_idx_2 * q_st_u[2]) -
                 q_err_idx_3 * q_st_u[3];
      q_hat[1] =
          ((b_q_hat * q_st_u[1] + q_st_u[0] * c_q_hat) + d_q_hat * q_st_u[3]) -
          q_st_u[2] * w_bi_hat_idx_1;
      q_hat[2] = ((w_bi_hat_idx_2 * q_st_u[2] - sn_meas * q_st_u[3]) +
                  q_st_u[0] * e_q_hat) +
                 q_st_u[1] * f_q_hat;
      q_hat[3] =
          ((g_q_hat * q_st_u[3] + h_q_hat * q_st_u[2]) - q_st_u[1] * i_q_hat) +
          q_st_u[0] * j_q_hat;
      /*  QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely.
       */
      nrm = sqrt(
          ((q_hat[0] * q_hat[0] + q_hat[1] * q_hat[1]) + q_hat[2] * q_hat[2]) +
          q_hat[3] * q_hat[3]);
      if (nrm > 1.0E-12) {
        q_hat[0] /= nrm;
        q_hat[1] /= nrm;
        q_hat[2] /= nrm;
        q_hat[3] /= nrm;
      } else {
        q_hat[0] = 1.0;
        q_hat[1] = 0.0;
        q_hat[2] = 0.0;
        q_hat[3] = 0.0;
      }
      bg_hat[0] = bg_prev[0] + S_s[3];
      bm_hat[0] = bm_prev[0] + S_s[6];
      bg_hat[1] = bg_prev[1] + S_s[4];
      bm_hat[1] = bm_prev[1] + S_s[7];
      bg_hat[2] = bg_prev[2] + S_s[5];
      bm_hat[2] = bm_prev[2] + S_s[8];
      for (i = 0; i < 9; i++) {
        d = K_s[i];
        q_err_idx_2 = K_s[i + 9];
        q_err_idx_1 = K_s[i + 18];
        for (i1 = 0; i1 < 9; i1++) {
          A_c_tmp = i + 9 * i1;
          A_c[A_c_tmp] = (double)I9[A_c_tmp] -
                         ((d * H_s[3 * i1] + q_err_idx_2 * H_s[3 * i1 + 1]) +
                          q_err_idx_1 * H_s[3 * i1 + 2]);
        }
        for (i1 = 0; i1 < 9; i1++) {
          nrm = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            nrm += A_c[i + 9 * A_c_tmp] * P[A_c_tmp + 9 * i1];
          }
          F[i + 9 * i1] = nrm;
        }
        for (i1 = 0; i1 < 3; i1++) {
          b_H_s[i + 9 * i1] =
              (d * R_s[3 * i1] + q_err_idx_2 * R_s[3 * i1 + 1]) +
              q_err_idx_1 * R_s[3 * i1 + 2];
        }
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += F[i + 9 * A_c_tmp] * A_c[i1 + 9 * A_c_tmp];
          }
          P[i + 9 * i1] = d;
        }
        d = b_H_s[i];
        q_err_idx_2 = b_H_s[i + 9];
        q_err_idx_1 = b_H_s[i + 18];
        for (i1 = 0; i1 < 9; i1++) {
          F[i + 9 * i1] = (d * K_s[i1] + q_err_idx_2 * K_s[i1 + 9]) +
                          q_err_idx_1 * K_s[i1 + 18];
        }
      }
      for (i = 0; i < 81; i++) {
        P[i] += F[i];
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          A_c_tmp = i1 + 9 * i;
          dv[A_c_tmp] = 0.5 * (P[A_c_tmp] + P[i + 9 * i1]);
        }
      }
      memcpy(&P[0], &dv[0], 81U * sizeof(double));
    }
  }
  /*     %% 3. Star Tracker Measurement Update (Arcsecond Quaternion, When
   * Valid) */
  if (st_valid > 0.5) {
    nrm = sqrt(((q_st_meas[0] * q_st_meas[0] + q_st_meas[1] * q_st_meas[1]) +
                q_st_meas[2] * q_st_meas[2]) +
               q_st_meas[3] * q_st_meas[3]);
    if (nrm > 0.1) {
      q_st_u[0] = q_st_meas[0] / nrm;
      q_st_u[1] = q_st_meas[1] / nrm;
      q_st_u[2] = q_st_meas[2] / nrm;
      q_st_u[3] = q_st_meas[3] / nrm;
      /*  QUAT_CONJ Conjugate of a scalar-first unit quaternion q = [qs; qv]. */
      /*  QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions. */
      q_err_idx_1 = ((q_hat[0] * q_st_u[1] + q_st_u[0] * -q_hat[1]) +
                     -q_hat[2] * q_st_u[3]) -
                    q_st_u[2] * -q_hat[3];
      q_err_idx_2 = ((q_hat[0] * q_st_u[2] - -q_hat[1] * q_st_u[3]) +
                     q_st_u[0] * -q_hat[2]) +
                    q_st_u[1] * -q_hat[3];
      q_err_idx_3 = ((q_hat[0] * q_st_u[3] + -q_hat[1] * q_st_u[2]) -
                     q_st_u[1] * -q_hat[2]) +
                    q_st_u[0] * -q_hat[3];
      if (((q_hat[0] * q_st_u[0] - -q_hat[1] * q_st_u[1]) -
           -q_hat[2] * q_st_u[2]) -
              -q_hat[3] * q_st_u[3] <
          0.0) {
        q_err_idx_1 = -q_err_idx_1;
        q_err_idx_2 = -q_err_idx_2;
        q_err_idx_3 = -q_err_idx_3;
      }
      memset(&R_s[0], 0, 9U * sizeof(double));
      nrm = sigma_st_xy_rad * sigma_st_xy_rad;
      R_s[0] = nrm;
      R_s[4] = nrm;
      R_s[8] = sigma_st_z_rad * sigma_st_z_rad;
      for (i = 0; i < 3; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += (double)a[i + 3 * A_c_tmp] * P[A_c_tmp + 9 * i1];
          }
          H_s[i + 3 * i1] = d;
        }
        for (i1 = 0; i1 < 3; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += H_s[i + 3 * A_c_tmp] * (double)iv1[A_c_tmp + 9 * i1];
          }
          A_c_tmp = i + 3 * i1;
          S_s[A_c_tmp] = d + R_s[A_c_tmp];
        }
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 3; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += P[i + 9 * A_c_tmp] * (double)iv1[A_c_tmp + 9 * i1];
          }
          b_H_s[i + 9 * i1] = d;
        }
      }
      for (i = 0; i < 3; i++) {
        dv1[3 * i] = 0.5 * (S_s[3 * i] + S_s[i]) + y[3 * i];
        i1 = 3 * i + 1;
        dv1[i1] = 0.5 * (S_s[i1] + S_s[i + 3]) + y[i1];
        i1 = 3 * i + 2;
        dv1[i1] = 0.5 * (S_s[i1] + S_s[i + 6]) + y[i1];
      }
      mrdiv(b_H_s, dv1, K_s);
      for (i = 0; i < 9; i++) {
        S_s[i] =
            (K_s[i] * (2.0 * q_err_idx_1) + K_s[i + 9] * (2.0 * q_err_idx_2)) +
            K_s[i + 18] * (2.0 * q_err_idx_3);
      }
      rotvec_to_quat(&S_s[0], q_st_u);
      /*  QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions. */
      nrm = q_hat[0];
      q_err_idx_1 = q_hat[1];
      q_err_idx_2 = q_hat[2];
      q_err_idx_3 = q_hat[3];
      b_q_hat = q_hat[0];
      c_q_hat = q_hat[1];
      d_q_hat = q_hat[2];
      w_bi_hat_idx_1 = q_hat[3];
      w_bi_hat_idx_2 = q_hat[0];
      sn_meas = q_hat[1];
      e_q_hat = q_hat[2];
      f_q_hat = q_hat[3];
      g_q_hat = q_hat[0];
      h_q_hat = q_hat[1];
      i_q_hat = q_hat[2];
      j_q_hat = q_hat[3];
      q_hat[0] = ((nrm * q_st_u[0] - q_err_idx_1 * q_st_u[1]) -
                  q_err_idx_2 * q_st_u[2]) -
                 q_err_idx_3 * q_st_u[3];
      q_hat[1] =
          ((b_q_hat * q_st_u[1] + q_st_u[0] * c_q_hat) + d_q_hat * q_st_u[3]) -
          q_st_u[2] * w_bi_hat_idx_1;
      q_hat[2] = ((w_bi_hat_idx_2 * q_st_u[2] - sn_meas * q_st_u[3]) +
                  q_st_u[0] * e_q_hat) +
                 q_st_u[1] * f_q_hat;
      q_hat[3] =
          ((g_q_hat * q_st_u[3] + h_q_hat * q_st_u[2]) - q_st_u[1] * i_q_hat) +
          q_st_u[0] * j_q_hat;
      /*  QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely.
       */
      nrm = sqrt(
          ((q_hat[0] * q_hat[0] + q_hat[1] * q_hat[1]) + q_hat[2] * q_hat[2]) +
          q_hat[3] * q_hat[3]);
      if (nrm > 1.0E-12) {
        q_hat[0] /= nrm;
        q_hat[1] /= nrm;
        q_hat[2] /= nrm;
        q_hat[3] /= nrm;
      } else {
        q_hat[0] = 1.0;
        q_hat[1] = 0.0;
        q_hat[2] = 0.0;
        q_hat[3] = 0.0;
      }
      bg_hat[0] += S_s[3];
      bm_hat[0] += S_s[6];
      bg_hat[1] += S_s[4];
      bm_hat[1] += S_s[7];
      bg_hat[2] += S_s[5];
      bm_hat[2] += S_s[8];
      for (i = 0; i < 9; i++) {
        d = K_s[i];
        q_err_idx_2 = K_s[i + 9];
        q_err_idx_1 = K_s[i + 18];
        for (i1 = 0; i1 < 9; i1++) {
          A_c_tmp = i + 9 * i1;
          A_c[A_c_tmp] =
              (double)I9[A_c_tmp] -
              ((d * (double)a[3 * i1] + q_err_idx_2 * (double)a[3 * i1 + 1]) +
               q_err_idx_1 * (double)a[3 * i1 + 2]);
        }
        for (i1 = 0; i1 < 9; i1++) {
          nrm = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            nrm += A_c[i + 9 * A_c_tmp] * P[A_c_tmp + 9 * i1];
          }
          F[i + 9 * i1] = nrm;
        }
        for (i1 = 0; i1 < 3; i1++) {
          b_H_s[i + 9 * i1] =
              (d * R_s[3 * i1] + q_err_idx_2 * R_s[3 * i1 + 1]) +
              q_err_idx_1 * R_s[3 * i1 + 2];
        }
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          d = 0.0;
          for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
            d += F[i + 9 * A_c_tmp] * A_c[i1 + 9 * A_c_tmp];
          }
          P[i + 9 * i1] = d;
        }
        d = b_H_s[i];
        q_err_idx_2 = b_H_s[i + 9];
        q_err_idx_1 = b_H_s[i + 18];
        for (i1 = 0; i1 < 9; i1++) {
          F[i + 9 * i1] = (d * K_s[i1] + q_err_idx_2 * K_s[i1 + 9]) +
                          q_err_idx_1 * K_s[i1 + 18];
        }
      }
      for (i = 0; i < 81; i++) {
        P[i] += F[i];
      }
      for (i = 0; i < 9; i++) {
        for (i1 = 0; i1 < 9; i1++) {
          A_c_tmp = i1 + 9 * i;
          dv[A_c_tmp] = 0.5 * (P[A_c_tmp] + P[i + 9 * i1]);
        }
      }
      memcpy(&P[0], &dv[0], 81U * sizeof(double));
    }
  }
  /*     %% 4. Magnetometer Update with Chi-Square NIS & Per-Axis FDI Isolation
   */
  /*  QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
   */
  q_err_idx_1 = q_hat[0] * q_hat[0];
  q_err_idx_2 = q_hat[1] * q_hat[1];
  q_err_idx_3 = q_hat[2] * q_hat[2];
  w_bi_hat_idx_1 = q_hat[3] * q_hat[3];
  S_s[0] = ((q_err_idx_1 + q_err_idx_2) - q_err_idx_3) - w_bi_hat_idx_1;
  w_bi_hat_idx_2 = q_hat[1] * q_hat[2];
  b_q_hat = q_hat[0] * q_hat[3];
  S_s[3] = 2.0 * (w_bi_hat_idx_2 + b_q_hat);
  c_q_hat = q_hat[1] * q_hat[3];
  d_q_hat = q_hat[0] * q_hat[2];
  S_s[6] = 2.0 * (c_q_hat - d_q_hat);
  S_s[1] = 2.0 * (w_bi_hat_idx_2 - b_q_hat);
  q_err_idx_1 -= q_err_idx_2;
  S_s[4] = (q_err_idx_1 + q_err_idx_3) - w_bi_hat_idx_1;
  q_err_idx_2 = q_hat[2] * q_hat[3];
  w_bi_hat_idx_2 = q_hat[0] * q_hat[1];
  S_s[7] = 2.0 * (q_err_idx_2 + w_bi_hat_idx_2);
  S_s[2] = 2.0 * (c_q_hat + d_q_hat);
  S_s[5] = 2.0 * (q_err_idx_2 - w_bi_hat_idx_2);
  S_s[8] = (q_err_idx_1 - q_err_idx_3) + w_bi_hat_idx_1;
  d = H_orb_uT[0];
  q_err_idx_2 = H_orb_uT[1];
  q_err_idx_1 = H_orb_uT[2];
  for (A_c_tmp = 0; A_c_tmp < 3; A_c_tmp++) {
    nrm = (S_s[A_c_tmp] * d + S_s[A_c_tmp + 3] * q_err_idx_2) +
          S_s[A_c_tmp + 6] * q_err_idx_1;
    w_bi_pred[A_c_tmp] = nrm;
    nu_m[A_c_tmp] = B_meas_uT[A_c_tmp] - (nrm + bm_hat[A_c_tmp]);
  }
  memset(&H_s[0], 0, 27U * sizeof(double));
  /*  SKEW3 3x3 skew-symmetric cross-product matrix [v]_x. */
  /*  ========================================================================
   */
  /*   LOCAL FIXED-SIZE CODEGEN-SAFE HELPER FUNCTIONS */
  /*  =========================================================================
   */
  H_s[0] = 0.0;
  H_s[3] = -w_bi_pred[2];
  H_s[6] = w_bi_pred[1];
  H_s[1] = w_bi_pred[2];
  H_s[4] = 0.0;
  H_s[7] = -w_bi_pred[0];
  H_s[2] = -w_bi_pred[1];
  H_s[5] = w_bi_pred[0];
  H_s[8] = 0.0;
  for (i = 0; i < 3; i++) {
    A_c_tmp = 3 * (i + 6);
    H_s[A_c_tmp] = b[3 * i];
    H_s[A_c_tmp + 1] = b[3 * i + 1];
    H_s[A_c_tmp + 2] = b[3 * i + 2];
  }
  q_err_idx_1 = sigma_m_uT * sigma_m_uT;
  for (i = 0; i < 9; i++) {
    S_s[i] = q_err_idx_1 * (double)b[i];
  }
  for (i = 0; i < 3; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      b_A_c_tmp = i + 3 * i1;
      K_s[i1 + 9 * i] = H_s[b_A_c_tmp];
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += H_s[i + 3 * A_c_tmp] * P[A_c_tmp + 9 * i1];
      }
      b_H_s[b_A_c_tmp] = d;
    }
  }
  for (i = 0; i < 3; i++) {
    for (i1 = 0; i1 < 3; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += b_H_s[i + 3 * A_c_tmp] * K_s[A_c_tmp + 9 * i1];
      }
      S_m_eff[i + 3 * i1] = d;
    }
  }
  for (i = 0; i < 9; i++) {
    R_s[i] = S_m_eff[i] + S_s[i];
  }
  for (i = 0; i < 3; i++) {
    dv1[3 * i] = 0.5 * (R_s[3 * i] + R_s[i]) + S_m_tmp[3 * i];
    i1 = 3 * i + 1;
    dv1[i1] = 0.5 * (R_s[i1] + R_s[i + 3]) + S_m_tmp[i1];
    i1 = 3 * i + 2;
    dv1[i1] = 0.5 * (R_s[i1] + R_s[i + 6]) + S_m_tmp[i1];
  }
  memcpy(&R_s[0], &dv1[0], 9U * sizeof(double));
  mldivide(R_s, nu_m, w_bi_pred);
  /*  Per-axis innovation gating active after initial convergence (t >= 300 s)
   */
  fault_flags[0] = 0.0;
  fault_flags[1] = 0.0;
  nrm = (nu_m[0] * w_bi_pred[0] + nu_m[1] * w_bi_pred[1]) +
        nu_m[2] * w_bi_pred[2];
  fault_flags[2] = 0.0;
  if (nrm < 0.0) {
    *nis_mag = 0.0;
  } else {
    *nis_mag = nrm;
  }
  memcpy(&R_m_eff[0], &S_s[0], 9U * sizeof(double));
  if (t_s >= 300.0) {
    nrm = R_s[0];
    if (R_s[0] < 1.0E-12) {
      nrm = 1.0E-12;
    }
    if (fabs(nu_m[0]) / sqrt(nrm) > fdi_z_thresh) {
      fault_flags[0] = 1.0;
      R_m_eff[0] = fdi_r_inflate * S_s[0];
    }
    nrm = R_s[4];
    if (R_s[4] < 1.0E-12) {
      nrm = 1.0E-12;
    }
    if (fabs(nu_m[1]) / sqrt(nrm) > fdi_z_thresh) {
      fault_flags[1] = 1.0;
      R_m_eff[4] = fdi_r_inflate * S_s[4];
    }
    nrm = R_s[8];
    if (R_s[8] < 1.0E-12) {
      nrm = 1.0E-12;
    }
    if (fabs(nu_m[2]) / sqrt(nrm) > fdi_z_thresh) {
      fault_flags[2] = 1.0;
      R_m_eff[8] = fdi_r_inflate * S_s[8];
    }
  }
  for (i = 0; i < 9; i++) {
    S_m_eff[i] += R_m_eff[i];
    for (i1 = 0; i1 < 3; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += P[i + 9 * A_c_tmp] * K_s[A_c_tmp + 9 * i1];
      }
      b_H_s[i + 9 * i1] = d;
    }
  }
  for (i = 0; i < 3; i++) {
    dv1[3 * i] = 0.5 * (S_m_eff[3 * i] + S_m_eff[i]) + S_m_tmp[3 * i];
    i1 = 3 * i + 1;
    dv1[i1] = 0.5 * (S_m_eff[i1] + S_m_eff[i + 3]) + S_m_tmp[i1];
    i1 = 3 * i + 2;
    dv1[i1] = 0.5 * (S_m_eff[i1] + S_m_eff[i + 6]) + S_m_tmp[i1];
  }
  mrdiv(b_H_s, dv1, K_s);
  d = nu_m[0];
  q_err_idx_2 = nu_m[1];
  q_err_idx_1 = nu_m[2];
  for (i = 0; i < 9; i++) {
    S_s[i] =
        (K_s[i] * d + K_s[i + 9] * q_err_idx_2) + K_s[i + 18] * q_err_idx_1;
  }
  rotvec_to_quat(&S_s[0], q_st_u);
  /*  QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions. */
  nrm = q_hat[0];
  q_err_idx_1 = q_hat[1];
  q_err_idx_2 = q_hat[2];
  q_err_idx_3 = q_hat[3];
  b_q_hat = q_hat[0];
  c_q_hat = q_hat[1];
  d_q_hat = q_hat[2];
  w_bi_hat_idx_1 = q_hat[3];
  w_bi_hat_idx_2 = q_hat[0];
  sn_meas = q_hat[1];
  e_q_hat = q_hat[2];
  f_q_hat = q_hat[3];
  g_q_hat = q_hat[0];
  h_q_hat = q_hat[1];
  i_q_hat = q_hat[2];
  j_q_hat = q_hat[3];
  q_hat[0] =
      ((nrm * q_st_u[0] - q_err_idx_1 * q_st_u[1]) - q_err_idx_2 * q_st_u[2]) -
      q_err_idx_3 * q_st_u[3];
  q_hat[1] =
      ((b_q_hat * q_st_u[1] + q_st_u[0] * c_q_hat) + d_q_hat * q_st_u[3]) -
      q_st_u[2] * w_bi_hat_idx_1;
  q_hat[2] = ((w_bi_hat_idx_2 * q_st_u[2] - sn_meas * q_st_u[3]) +
              q_st_u[0] * e_q_hat) +
             q_st_u[1] * f_q_hat;
  q_hat[3] =
      ((g_q_hat * q_st_u[3] + h_q_hat * q_st_u[2]) - q_st_u[1] * i_q_hat) +
      q_st_u[0] * j_q_hat;
  /*  QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely. */
  nrm =
      sqrt(((q_hat[0] * q_hat[0] + q_hat[1] * q_hat[1]) + q_hat[2] * q_hat[2]) +
           q_hat[3] * q_hat[3]);
  if (nrm > 1.0E-12) {
    q_hat[0] /= nrm;
    q_hat[1] /= nrm;
    q_hat[2] /= nrm;
    q_hat[3] /= nrm;
  } else {
    q_hat[0] = 1.0;
    q_hat[1] = 0.0;
    q_hat[2] = 0.0;
    q_hat[3] = 0.0;
  }
  bg_hat[0] += S_s[3];
  bm_hat[0] += S_s[6];
  bg_hat[1] += S_s[4];
  bm_hat[1] += S_s[7];
  bg_hat[2] += S_s[5];
  bm_hat[2] += S_s[8];
  for (i = 0; i < 9; i++) {
    d = K_s[i];
    q_err_idx_2 = K_s[i + 9];
    q_err_idx_1 = K_s[i + 18];
    for (i1 = 0; i1 < 9; i1++) {
      A_c_tmp = i + 9 * i1;
      A_c[A_c_tmp] = (double)I9[A_c_tmp] -
                     ((d * H_s[3 * i1] + q_err_idx_2 * H_s[3 * i1 + 1]) +
                      q_err_idx_1 * H_s[3 * i1 + 2]);
    }
    for (i1 = 0; i1 < 9; i1++) {
      nrm = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        nrm += A_c[i + 9 * A_c_tmp] * P[A_c_tmp + 9 * i1];
      }
      F[i + 9 * i1] = nrm;
    }
    for (i1 = 0; i1 < 3; i1++) {
      b_H_s[i + 9 * i1] =
          (d * R_m_eff[3 * i1] + q_err_idx_2 * R_m_eff[3 * i1 + 1]) +
          q_err_idx_1 * R_m_eff[3 * i1 + 2];
    }
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      d = 0.0;
      for (A_c_tmp = 0; A_c_tmp < 9; A_c_tmp++) {
        d += F[i + 9 * A_c_tmp] * A_c[i1 + 9 * A_c_tmp];
      }
      P[i + 9 * i1] = d;
    }
    d = b_H_s[i];
    q_err_idx_2 = b_H_s[i + 9];
    q_err_idx_1 = b_H_s[i + 18];
    for (i1 = 0; i1 < 9; i1++) {
      F[i + 9 * i1] = (d * K_s[i1] + q_err_idx_2 * K_s[i1 + 9]) +
                      q_err_idx_1 * K_s[i1 + 18];
    }
  }
  for (i = 0; i < 81; i++) {
    P[i] += F[i];
  }
  /*     %% 5. Finalize Posterior Estimation Outputs */
  if (((q_hat[0] * q_prev[0] + q_hat[1] * q_prev[1]) + q_hat[2] * q_prev[2]) +
          q_hat[3] * q_prev[3] <
      0.0) {
    q_hat[0] = -q_hat[0];
    q_hat[1] = -q_hat[1];
    q_hat[2] = -q_hat[2];
    q_hat[3] = -q_hat[3];
  }
  for (i = 0; i < 9; i++) {
    for (i1 = 0; i1 < 9; i1++) {
      A_c_tmp = i1 + 9 * i;
      P_next[A_c_tmp] = 0.5 * (P[A_c_tmp] + P[i + 9 * i1]);
    }
  }
  nrm = (P_next[0] + P_next[10]) + P_next[20];
  if (nrm < 0.0) {
    nrm = 0.0;
  }
  *att_err_cov_deg = 57.295779513082323 * sqrt(nrm);
  /*     %% 6. Autonomous Mode Manager & Fault-Tolerant Active Control */
  if (mode_cmd > 0.5) {
    *fsw_mode = mode_cmd;
  } else if (t_s < t_switch_s - 1.0E-9) {
    *fsw_mode = 1.0;
  } else {
    *fsw_mode = 2.0;
  }
  /*  QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
   */
  q_err_idx_1 = q_hat[0] * q_hat[0];
  q_err_idx_2 = q_hat[1] * q_hat[1];
  q_err_idx_3 = q_hat[2] * q_hat[2];
  w_bi_hat_idx_1 = q_hat[3] * q_hat[3];
  S_s[0] = ((q_err_idx_1 + q_err_idx_2) - q_err_idx_3) - w_bi_hat_idx_1;
  w_bi_hat_idx_2 = q_hat[1] * q_hat[2];
  b_q_hat = q_hat[0] * q_hat[3];
  S_s[3] = 2.0 * (w_bi_hat_idx_2 + b_q_hat);
  c_q_hat = q_hat[1] * q_hat[3];
  d_q_hat = q_hat[0] * q_hat[2];
  S_s[6] = 2.0 * (c_q_hat - d_q_hat);
  S_s[1] = 2.0 * (w_bi_hat_idx_2 - b_q_hat);
  q_err_idx_1 -= q_err_idx_2;
  S_s[4] = (q_err_idx_1 + q_err_idx_3) - w_bi_hat_idx_1;
  q_err_idx_2 = q_hat[2] * q_hat[3];
  w_bi_hat_idx_2 = q_hat[0] * q_hat[1];
  S_s[7] = 2.0 * (q_err_idx_2 + w_bi_hat_idx_2);
  S_s[2] = 2.0 * (c_q_hat + d_q_hat);
  S_s[5] = 2.0 * (q_err_idx_2 - w_bi_hat_idx_2);
  S_s[8] = (q_err_idx_1 - q_err_idx_3) + w_bi_hat_idx_1;
  q_err_idx_3 = w_gyro_meas[0] - bg_hat[0];
  w_bi_hat_idx_1 = w_gyro_meas[1] - bg_hat[1];
  w_bi_hat_idx_2 = w_gyro_meas[2] - bg_hat[2];
  /*  Fault-tolerant body magnetic field estimate [T]: */
  /*  use calibrated magnetometer when healthy, fall back to A_hat*H_orb on
   * fault */
  if ((fault_flags[0] > 0.5) || (fault_flags[1] > 0.5) ||
      (fault_flags[2] > 0.5)) {
    d = H_orb_uT[0];
    q_err_idx_2 = H_orb_uT[1];
    q_err_idx_1 = H_orb_uT[2];
    for (i = 0; i < 3; i++) {
      nu_m[i] =
          ((S_s[i] * d + S_s[i + 3] * q_err_idx_2) + S_s[i + 6] * q_err_idx_1) *
          1.0E-6;
    }
  } else {
    nu_m[0] = (B_meas_uT[0] - bm_hat[0]) * 1.0E-6;
    nu_m[1] = (B_meas_uT[1] - bm_hat[1]) * 1.0E-6;
    nu_m[2] = (B_meas_uT[2] - bm_hat[2]) * 1.0E-6;
  }
  q_err_idx_1 = (nu_m[0] * nu_m[0] + nu_m[1] * nu_m[1]) + nu_m[2] * nu_m[2];
  if (q_err_idx_1 < 1.0E-12) {
    q_err_idx_1 = 1.0E-12;
  }
  if (*fsw_mode < 1.5) {
    /*  Mode 1: B-Dot Magnetorquer Detumbling (Reaction Wheels Idle) */
    T_rw_cmd[0] = 0.0;
    T_rw_cmd[1] = 0.0;
    T_rw_cmd[2] = 0.0;
    nrm = J_diag[0];
    if (J_diag[1] < J_diag[0]) {
      nrm = J_diag[1];
    }
    if (J_diag[2] < nrm) {
      nrm = J_diag[2];
    }
    nrm *= 3.0 * w_orbit;
    if (bdot_gain < nrm) {
      nrm = bdot_gain;
    }
    q_err_idx_1 = nrm / q_err_idx_1;
    /*  CROSS3 Fixed-size 3x1 vector cross product. */
    w_bi_pred[0] =
        q_err_idx_1 * (w_bi_hat_idx_1 * nu_m[2] - nu_m[1] * w_bi_hat_idx_2);
    w_bi_pred[1] =
        q_err_idx_1 * (nu_m[0] * w_bi_hat_idx_2 - q_err_idx_3 * nu_m[2]);
    w_bi_pred[2] =
        q_err_idx_1 * (q_err_idx_3 * nu_m[1] - nu_m[0] * w_bi_hat_idx_1);
    /*  CLAMP3 Element-wise saturation of 3x1 vector x to [lo, hi]. */
    if (w_bi_pred[0] > mtq_m_max) {
      m_mtq_cmd[0] = mtq_m_max;
    } else if (w_bi_pred[0] < -mtq_m_max) {
      m_mtq_cmd[0] = -mtq_m_max;
    } else {
      m_mtq_cmd[0] = w_bi_pred[0];
    }
    if (w_bi_pred[1] > mtq_m_max) {
      m_mtq_cmd[1] = mtq_m_max;
    } else if (w_bi_pred[1] < -mtq_m_max) {
      m_mtq_cmd[1] = -mtq_m_max;
    } else {
      m_mtq_cmd[1] = w_bi_pred[1];
    }
    if (w_bi_pred[2] > mtq_m_max) {
      m_mtq_cmd[2] = mtq_m_max;
    } else if (w_bi_pred[2] < -mtq_m_max) {
      m_mtq_cmd[2] = -mtq_m_max;
    } else {
      m_mtq_cmd[2] = w_bi_pred[2];
    }
  } else {
    /*  Mode 2: 3-Axis Nadir Pointing Quaternion PD (RW) + MTQ Momentum Dumping
     */
    if (q_hat[0] >= 0.0) {
      A_c_tmp = 1;
    } else {
      A_c_tmp = -1;
    }
    w_bi_pred[0] = J_diag[0] * q_err_idx_3 + h_rw_meas[0];
    w_bi_pred[1] = J_diag[1] * w_bi_hat_idx_1 + h_rw_meas[1];
    w_bi_pred[2] = J_diag[2] * w_bi_hat_idx_2 + h_rw_meas[2];
    /*  CROSS3 Fixed-size 3x1 vector cross product. */
    /*  CLAMP3 Element-wise saturation of 3x1 vector x to [lo, hi]. */
    /*  Enforce per-axis reaction wheel momentum saturation guard */
    d = -((-pd_kp * ((double)A_c_tmp * q_hat[1]) -
           pd_kd * (q_err_idx_3 + w_orbit * S_s[3])) +
          (w_bi_hat_idx_1 * w_bi_pred[2] - w_bi_pred[1] * w_bi_hat_idx_2));
    if (d > rw_T_max) {
      d = rw_T_max;
    } else if (d < -rw_T_max) {
      d = -rw_T_max;
    }
    T_rw_cmd[0] = d;
    if (((h_rw_meas[0] >= rw_h_max) && (d > 0.0)) ||
        ((h_rw_meas[0] <= -rw_h_max) && (d < 0.0))) {
      T_rw_cmd[0] = 0.0;
    }
    d = -((-pd_kp * ((double)A_c_tmp * q_hat[2]) -
           pd_kd * (w_bi_hat_idx_1 + w_orbit * S_s[4])) +
          (w_bi_pred[0] * w_bi_hat_idx_2 - q_err_idx_3 * w_bi_pred[2]));
    if (d > rw_T_max) {
      d = rw_T_max;
    } else if (d < -rw_T_max) {
      d = -rw_T_max;
    }
    T_rw_cmd[1] = d;
    if (((h_rw_meas[1] >= rw_h_max) && (d > 0.0)) ||
        ((h_rw_meas[1] <= -rw_h_max) && (d < 0.0))) {
      T_rw_cmd[1] = 0.0;
    }
    d = -((-pd_kp * ((double)A_c_tmp * q_hat[3]) -
           pd_kd * (w_bi_hat_idx_2 + w_orbit * S_s[5])) +
          (q_err_idx_3 * w_bi_pred[1] - w_bi_pred[0] * w_bi_hat_idx_1));
    if (d > rw_T_max) {
      d = rw_T_max;
    } else if (d < -rw_T_max) {
      d = -rw_T_max;
    }
    T_rw_cmd[2] = d;
    if (((h_rw_meas[2] >= rw_h_max) && (d > 0.0)) ||
        ((h_rw_meas[2] <= -rw_h_max) && (d < 0.0))) {
      T_rw_cmd[2] = 0.0;
    }
    q_err_idx_1 = dump_gain / q_err_idx_1;
    /*  CROSS3 Fixed-size 3x1 vector cross product. */
    w_bi_pred[0] =
        q_err_idx_1 * (h_rw_meas[1] * nu_m[2] - nu_m[1] * h_rw_meas[2]);
    w_bi_pred[1] =
        q_err_idx_1 * (nu_m[0] * h_rw_meas[2] - h_rw_meas[0] * nu_m[2]);
    w_bi_pred[2] =
        q_err_idx_1 * (h_rw_meas[0] * nu_m[1] - nu_m[0] * h_rw_meas[1]);
    /*  CLAMP3 Element-wise saturation of 3x1 vector x to [lo, hi]. */
    if (w_bi_pred[0] > mtq_m_max) {
      m_mtq_cmd[0] = mtq_m_max;
    } else if (w_bi_pred[0] < -mtq_m_max) {
      m_mtq_cmd[0] = -mtq_m_max;
    } else {
      m_mtq_cmd[0] = w_bi_pred[0];
    }
    if (w_bi_pred[1] > mtq_m_max) {
      m_mtq_cmd[1] = mtq_m_max;
    } else if (w_bi_pred[1] < -mtq_m_max) {
      m_mtq_cmd[1] = -mtq_m_max;
    } else {
      m_mtq_cmd[1] = w_bi_pred[1];
    }
    if (w_bi_pred[2] > mtq_m_max) {
      m_mtq_cmd[2] = mtq_m_max;
    } else if (w_bi_pred[2] < -mtq_m_max) {
      m_mtq_cmd[2] = -mtq_m_max;
    } else {
      m_mtq_cmd[2] = w_bi_pred[2];
    }
  }
}

/*
 * File trailer for fsw_adcs_step.c
 *
 * [EOF]
 */
