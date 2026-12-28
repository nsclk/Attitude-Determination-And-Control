/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: fsw_adcs_step.h
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

#ifndef FSW_ADCS_STEP_H
#define FSW_ADCS_STEP_H

/* Include Files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
extern void fsw_adcs_step(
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
    double fault_flags[3], double *att_err_cov_deg);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for fsw_adcs_step.h
 *
 * [EOF]
 */
