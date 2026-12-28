/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: _coder_fsw_adcs_step_api.h
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

#ifndef _CODER_FSW_ADCS_STEP_API_H
#define _CODER_FSW_ADCS_STEP_API_H

/* Include Files */
#include "emlrt.h"
#include "tmwtypes.h"
#include <string.h>

/* Variable Declarations */
extern emlrtCTX emlrtRootTLSGlobal;
extern emlrtContext emlrtContextGlobal;

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void fsw_adcs_step(real_T t_s, real_T dt, real_T q_prev[4], real_T bg_prev[3],
                   real_T bm_prev[3], real_T P_prev[81], real_T B_meas_uT[3],
                   real_T H_orb_uT[3], real_T sun_meas[3], real_T sun_orb[3],
                   real_T sun_valid, real_T q_st_meas[4], real_T st_valid,
                   real_T w_gyro_meas[3], real_T h_rw_meas[3], real_T mode_cmd,
                   real_T J_diag[3], real_T w_orbit, real_T t_switch_s,
                   real_T sigma_m_uT, real_T sigma_sun_rad,
                   real_T sigma_st_xy_rad, real_T sigma_st_z_rad,
                   real_T fdi_z_thresh, real_T fdi_r_inflate, real_T bdot_gain,
                   real_T pd_kp, real_T pd_kd, real_T dump_gain,
                   real_T rw_T_max, real_T rw_h_max, real_T mtq_m_max,
                   real_T q_hat[4], real_T bg_hat[3], real_T bm_hat[3],
                   real_T P_next[81], real_T *fsw_mode, real_T T_rw_cmd[3],
                   real_T m_mtq_cmd[3], real_T *nis_mag, real_T fault_flags[3],
                   real_T *att_err_cov_deg);

void fsw_adcs_step_api(const mxArray *const prhs[32], int32_T nlhs,
                       const mxArray *plhs[10]);

void fsw_adcs_step_atexit(void);

void fsw_adcs_step_initialize(void);

void fsw_adcs_step_terminate(void);

void fsw_adcs_step_xil_shutdown(void);

void fsw_adcs_step_xil_terminate(void);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for _coder_fsw_adcs_step_api.h
 *
 * [EOF]
 */
