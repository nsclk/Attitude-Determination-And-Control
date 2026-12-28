/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: _coder_fsw_adcs_step_api.c
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

/* Include Files */
#include "_coder_fsw_adcs_step_api.h"
#include "_coder_fsw_adcs_step_mex.h"

/* Variable Definitions */
emlrtCTX emlrtRootTLSGlobal = NULL;

emlrtContext emlrtContextGlobal = {
    true,                                                 /* bFirstTime */
    false,                                                /* bInitialized */
    131627U,                                              /* fVersionInfo */
    NULL,                                                 /* fErrorFunction */
    "fsw_adcs_step",                                      /* fFunctionName */
    NULL,                                                 /* fRTCallStack */
    false,                                                /* bDebugMode */
    {2045744189U, 2170104910U, 2743257031U, 4284093946U}, /* fSigWrd */
    NULL                                                  /* fSigMem */
};

/* Function Declarations */
static real_T b_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                 const emlrtMsgIdentifier *parentId);

static const mxArray *b_emlrt_marshallOut(const real_T u[3]);

static real_T (*c_emlrt_marshallIn(const emlrtStack *sp, const mxArray *q_prev,
                                   const char_T *identifier))[4];

static const mxArray *c_emlrt_marshallOut(const real_T u[81]);

static real_T (*d_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[4];

static const mxArray *d_emlrt_marshallOut(const real_T u);

static real_T (*e_emlrt_marshallIn(const emlrtStack *sp, const mxArray *bg_prev,
                                   const char_T *identifier))[3];

static real_T emlrt_marshallIn(const emlrtStack *sp, const mxArray *t_s,
                               const char_T *identifier);

static const mxArray *emlrt_marshallOut(const real_T u[4]);

static real_T (*f_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[3];

static real_T (*g_emlrt_marshallIn(const emlrtStack *sp, const mxArray *P_prev,
                                   const char_T *identifier))[81];

static real_T (*h_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[81];

static real_T i_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                 const emlrtMsgIdentifier *msgId);

static real_T (*j_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[4];

static real_T (*k_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[3];

static real_T (*l_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[81];

/* Function Definitions */
/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *u
 *                const emlrtMsgIdentifier *parentId
 * Return Type  : real_T
 */
static real_T b_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                 const emlrtMsgIdentifier *parentId)
{
  real_T y;
  y = i_emlrt_marshallIn(sp, emlrtAlias(u), parentId);
  emlrtDestroyArray(&u);
  return y;
}

/*
 * Arguments    : const real_T u[3]
 * Return Type  : const mxArray *
 */
static const mxArray *b_emlrt_marshallOut(const real_T u[3])
{
  static const int32_T i = 0;
  static const int32_T i1 = 3;
  const mxArray *m;
  const mxArray *y;
  y = NULL;
  m = emlrtCreateNumericArray(1, (const void *)&i, mxDOUBLE_CLASS, mxREAL);
  emlrtMxSetData((mxArray *)m, (void *)&u[0]);
  emlrtSetDimensions((mxArray *)m, &i1, 1);
  emlrtAssign(&y, m);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *q_prev
 *                const char_T *identifier
 * Return Type  : real_T (*)[4]
 */
static real_T (*c_emlrt_marshallIn(const emlrtStack *sp, const mxArray *q_prev,
                                   const char_T *identifier))[4]
{
  emlrtMsgIdentifier thisId;
  real_T(*y)[4];
  thisId.fIdentifier = (const char_T *)identifier;
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  y = d_emlrt_marshallIn(sp, emlrtAlias(q_prev), &thisId);
  emlrtDestroyArray(&q_prev);
  return y;
}

/*
 * Arguments    : const real_T u[81]
 * Return Type  : const mxArray *
 */
static const mxArray *c_emlrt_marshallOut(const real_T u[81])
{
  static const int32_T iv[2] = {0, 0};
  static const int32_T iv1[2] = {9, 9};
  const mxArray *m;
  const mxArray *y;
  y = NULL;
  m = emlrtCreateNumericArray(2, (const void *)&iv[0], mxDOUBLE_CLASS, mxREAL);
  emlrtMxSetData((mxArray *)m, (void *)&u[0]);
  emlrtSetDimensions((mxArray *)m, &iv1[0], 2);
  emlrtAssign(&y, m);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *u
 *                const emlrtMsgIdentifier *parentId
 * Return Type  : real_T (*)[4]
 */
static real_T (*d_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[4]
{
  real_T(*y)[4];
  y = j_emlrt_marshallIn(sp, emlrtAlias(u), parentId);
  emlrtDestroyArray(&u);
  return y;
}

/*
 * Arguments    : const real_T u
 * Return Type  : const mxArray *
 */
static const mxArray *d_emlrt_marshallOut(const real_T u)
{
  const mxArray *m;
  const mxArray *y;
  y = NULL;
  m = emlrtCreateDoubleScalar(u);
  emlrtAssign(&y, m);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *bg_prev
 *                const char_T *identifier
 * Return Type  : real_T (*)[3]
 */
static real_T (*e_emlrt_marshallIn(const emlrtStack *sp, const mxArray *bg_prev,
                                   const char_T *identifier))[3]
{
  emlrtMsgIdentifier thisId;
  real_T(*y)[3];
  thisId.fIdentifier = (const char_T *)identifier;
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  y = f_emlrt_marshallIn(sp, emlrtAlias(bg_prev), &thisId);
  emlrtDestroyArray(&bg_prev);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *t_s
 *                const char_T *identifier
 * Return Type  : real_T
 */
static real_T emlrt_marshallIn(const emlrtStack *sp, const mxArray *t_s,
                               const char_T *identifier)
{
  emlrtMsgIdentifier thisId;
  real_T y;
  thisId.fIdentifier = (const char_T *)identifier;
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  y = b_emlrt_marshallIn(sp, emlrtAlias(t_s), &thisId);
  emlrtDestroyArray(&t_s);
  return y;
}

/*
 * Arguments    : const real_T u[4]
 * Return Type  : const mxArray *
 */
static const mxArray *emlrt_marshallOut(const real_T u[4])
{
  static const int32_T i = 0;
  static const int32_T i1 = 4;
  const mxArray *m;
  const mxArray *y;
  y = NULL;
  m = emlrtCreateNumericArray(1, (const void *)&i, mxDOUBLE_CLASS, mxREAL);
  emlrtMxSetData((mxArray *)m, (void *)&u[0]);
  emlrtSetDimensions((mxArray *)m, &i1, 1);
  emlrtAssign(&y, m);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *u
 *                const emlrtMsgIdentifier *parentId
 * Return Type  : real_T (*)[3]
 */
static real_T (*f_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[3]
{
  real_T(*y)[3];
  y = k_emlrt_marshallIn(sp, emlrtAlias(u), parentId);
  emlrtDestroyArray(&u);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *P_prev
 *                const char_T *identifier
 * Return Type  : real_T (*)[81]
 */
static real_T (*g_emlrt_marshallIn(const emlrtStack *sp, const mxArray *P_prev,
                                   const char_T *identifier))[81]
{
  emlrtMsgIdentifier thisId;
  real_T(*y)[81];
  thisId.fIdentifier = (const char_T *)identifier;
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  y = h_emlrt_marshallIn(sp, emlrtAlias(P_prev), &thisId);
  emlrtDestroyArray(&P_prev);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *u
 *                const emlrtMsgIdentifier *parentId
 * Return Type  : real_T (*)[81]
 */
static real_T (*h_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u,
                                   const emlrtMsgIdentifier *parentId))[81]
{
  real_T(*y)[81];
  y = l_emlrt_marshallIn(sp, emlrtAlias(u), parentId);
  emlrtDestroyArray(&u);
  return y;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *src
 *                const emlrtMsgIdentifier *msgId
 * Return Type  : real_T
 */
static real_T i_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                 const emlrtMsgIdentifier *msgId)
{
  static const int32_T dims = 0;
  real_T ret;
  emlrtCheckBuiltInR2012b((emlrtConstCTX)sp, msgId, src, "double", false, 0U,
                          (const void *)&dims);
  ret = *(real_T *)emlrtMxGetData(src);
  emlrtDestroyArray(&src);
  return ret;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *src
 *                const emlrtMsgIdentifier *msgId
 * Return Type  : real_T (*)[4]
 */
static real_T (*j_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[4]
{
  static const int32_T dims = 4;
  real_T(*ret)[4];
  emlrtCheckBuiltInR2012b((emlrtConstCTX)sp, msgId, src, "double", false, 1U,
                          (const void *)&dims);
  ret = (real_T(*)[4])emlrtMxGetData(src);
  emlrtDestroyArray(&src);
  return ret;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *src
 *                const emlrtMsgIdentifier *msgId
 * Return Type  : real_T (*)[3]
 */
static real_T (*k_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[3]
{
  static const int32_T dims = 3;
  real_T(*ret)[3];
  emlrtCheckBuiltInR2012b((emlrtConstCTX)sp, msgId, src, "double", false, 1U,
                          (const void *)&dims);
  ret = (real_T(*)[3])emlrtMxGetData(src);
  emlrtDestroyArray(&src);
  return ret;
}

/*
 * Arguments    : const emlrtStack *sp
 *                const mxArray *src
 *                const emlrtMsgIdentifier *msgId
 * Return Type  : real_T (*)[81]
 */
static real_T (*l_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src,
                                   const emlrtMsgIdentifier *msgId))[81]
{
  static const int32_T dims[2] = {9, 9};
  real_T(*ret)[81];
  emlrtCheckBuiltInR2012b((emlrtConstCTX)sp, msgId, src, "double", false, 2U,
                          (const void *)&dims[0]);
  ret = (real_T(*)[81])emlrtMxGetData(src);
  emlrtDestroyArray(&src);
  return ret;
}

/*
 * Arguments    : const mxArray * const prhs[32]
 *                int32_T nlhs
 *                const mxArray *plhs[10]
 * Return Type  : void
 */
void fsw_adcs_step_api(const mxArray *const prhs[32], int32_T nlhs,
                       const mxArray *plhs[10])
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  real_T(*P_next)[81];
  real_T(*P_prev)[81];
  real_T(*q_hat)[4];
  real_T(*q_prev)[4];
  real_T(*q_st_meas)[4];
  real_T(*B_meas_uT)[3];
  real_T(*H_orb_uT)[3];
  real_T(*J_diag)[3];
  real_T(*T_rw_cmd)[3];
  real_T(*bg_hat)[3];
  real_T(*bg_prev)[3];
  real_T(*bm_hat)[3];
  real_T(*bm_prev)[3];
  real_T(*fault_flags)[3];
  real_T(*h_rw_meas)[3];
  real_T(*m_mtq_cmd)[3];
  real_T(*sun_meas)[3];
  real_T(*sun_orb)[3];
  real_T(*w_gyro_meas)[3];
  real_T att_err_cov_deg;
  real_T bdot_gain;
  real_T dt;
  real_T dump_gain;
  real_T fdi_r_inflate;
  real_T fdi_z_thresh;
  real_T fsw_mode;
  real_T mode_cmd;
  real_T mtq_m_max;
  real_T nis_mag;
  real_T pd_kd;
  real_T pd_kp;
  real_T rw_T_max;
  real_T rw_h_max;
  real_T sigma_m_uT;
  real_T sigma_st_xy_rad;
  real_T sigma_st_z_rad;
  real_T sigma_sun_rad;
  real_T st_valid;
  real_T sun_valid;
  real_T t_s;
  real_T t_switch_s;
  real_T w_orbit;
  st.tls = emlrtRootTLSGlobal;
  q_hat = (real_T(*)[4])mxMalloc(sizeof(real_T[4]));
  bg_hat = (real_T(*)[3])mxMalloc(sizeof(real_T[3]));
  bm_hat = (real_T(*)[3])mxMalloc(sizeof(real_T[3]));
  P_next = (real_T(*)[81])mxMalloc(sizeof(real_T[81]));
  T_rw_cmd = (real_T(*)[3])mxMalloc(sizeof(real_T[3]));
  m_mtq_cmd = (real_T(*)[3])mxMalloc(sizeof(real_T[3]));
  fault_flags = (real_T(*)[3])mxMalloc(sizeof(real_T[3]));
  /* Marshall function inputs */
  t_s = emlrt_marshallIn(&st, emlrtAliasP(prhs[0]), "t_s");
  dt = emlrt_marshallIn(&st, emlrtAliasP(prhs[1]), "dt");
  q_prev = c_emlrt_marshallIn(&st, emlrtAlias(prhs[2]), "q_prev");
  bg_prev = e_emlrt_marshallIn(&st, emlrtAlias(prhs[3]), "bg_prev");
  bm_prev = e_emlrt_marshallIn(&st, emlrtAlias(prhs[4]), "bm_prev");
  P_prev = g_emlrt_marshallIn(&st, emlrtAlias(prhs[5]), "P_prev");
  B_meas_uT = e_emlrt_marshallIn(&st, emlrtAlias(prhs[6]), "B_meas_uT");
  H_orb_uT = e_emlrt_marshallIn(&st, emlrtAlias(prhs[7]), "H_orb_uT");
  sun_meas = e_emlrt_marshallIn(&st, emlrtAlias(prhs[8]), "sun_meas");
  sun_orb = e_emlrt_marshallIn(&st, emlrtAlias(prhs[9]), "sun_orb");
  sun_valid = emlrt_marshallIn(&st, emlrtAliasP(prhs[10]), "sun_valid");
  q_st_meas = c_emlrt_marshallIn(&st, emlrtAlias(prhs[11]), "q_st_meas");
  st_valid = emlrt_marshallIn(&st, emlrtAliasP(prhs[12]), "st_valid");
  w_gyro_meas = e_emlrt_marshallIn(&st, emlrtAlias(prhs[13]), "w_gyro_meas");
  h_rw_meas = e_emlrt_marshallIn(&st, emlrtAlias(prhs[14]), "h_rw_meas");
  mode_cmd = emlrt_marshallIn(&st, emlrtAliasP(prhs[15]), "mode_cmd");
  J_diag = e_emlrt_marshallIn(&st, emlrtAlias(prhs[16]), "J_diag");
  w_orbit = emlrt_marshallIn(&st, emlrtAliasP(prhs[17]), "w_orbit");
  t_switch_s = emlrt_marshallIn(&st, emlrtAliasP(prhs[18]), "t_switch_s");
  sigma_m_uT = emlrt_marshallIn(&st, emlrtAliasP(prhs[19]), "sigma_m_uT");
  sigma_sun_rad = emlrt_marshallIn(&st, emlrtAliasP(prhs[20]), "sigma_sun_rad");
  sigma_st_xy_rad =
      emlrt_marshallIn(&st, emlrtAliasP(prhs[21]), "sigma_st_xy_rad");
  sigma_st_z_rad =
      emlrt_marshallIn(&st, emlrtAliasP(prhs[22]), "sigma_st_z_rad");
  fdi_z_thresh = emlrt_marshallIn(&st, emlrtAliasP(prhs[23]), "fdi_z_thresh");
  fdi_r_inflate = emlrt_marshallIn(&st, emlrtAliasP(prhs[24]), "fdi_r_inflate");
  bdot_gain = emlrt_marshallIn(&st, emlrtAliasP(prhs[25]), "bdot_gain");
  pd_kp = emlrt_marshallIn(&st, emlrtAliasP(prhs[26]), "pd_kp");
  pd_kd = emlrt_marshallIn(&st, emlrtAliasP(prhs[27]), "pd_kd");
  dump_gain = emlrt_marshallIn(&st, emlrtAliasP(prhs[28]), "dump_gain");
  rw_T_max = emlrt_marshallIn(&st, emlrtAliasP(prhs[29]), "rw_T_max");
  rw_h_max = emlrt_marshallIn(&st, emlrtAliasP(prhs[30]), "rw_h_max");
  mtq_m_max = emlrt_marshallIn(&st, emlrtAliasP(prhs[31]), "mtq_m_max");
  /* Invoke the target function */
  fsw_adcs_step(t_s, dt, *q_prev, *bg_prev, *bm_prev, *P_prev, *B_meas_uT,
                *H_orb_uT, *sun_meas, *sun_orb, sun_valid, *q_st_meas, st_valid,
                *w_gyro_meas, *h_rw_meas, mode_cmd, *J_diag, w_orbit,
                t_switch_s, sigma_m_uT, sigma_sun_rad, sigma_st_xy_rad,
                sigma_st_z_rad, fdi_z_thresh, fdi_r_inflate, bdot_gain, pd_kp,
                pd_kd, dump_gain, rw_T_max, rw_h_max, mtq_m_max, *q_hat,
                *bg_hat, *bm_hat, *P_next, &fsw_mode, *T_rw_cmd, *m_mtq_cmd,
                &nis_mag, *fault_flags, &att_err_cov_deg);
  /* Marshall function outputs */
  plhs[0] = emlrt_marshallOut(*q_hat);
  if (nlhs > 1) {
    plhs[1] = b_emlrt_marshallOut(*bg_hat);
  }
  if (nlhs > 2) {
    plhs[2] = b_emlrt_marshallOut(*bm_hat);
  }
  if (nlhs > 3) {
    plhs[3] = c_emlrt_marshallOut(*P_next);
  }
  if (nlhs > 4) {
    plhs[4] = d_emlrt_marshallOut(fsw_mode);
  }
  if (nlhs > 5) {
    plhs[5] = b_emlrt_marshallOut(*T_rw_cmd);
  }
  if (nlhs > 6) {
    plhs[6] = b_emlrt_marshallOut(*m_mtq_cmd);
  }
  if (nlhs > 7) {
    plhs[7] = d_emlrt_marshallOut(nis_mag);
  }
  if (nlhs > 8) {
    plhs[8] = b_emlrt_marshallOut(*fault_flags);
  }
  if (nlhs > 9) {
    plhs[9] = d_emlrt_marshallOut(att_err_cov_deg);
  }
}

/*
 * Arguments    : void
 * Return Type  : void
 */
void fsw_adcs_step_atexit(void)
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtEnterRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
  fsw_adcs_step_xil_terminate();
  fsw_adcs_step_xil_shutdown();
  emlrtExitTimeCleanup(&emlrtContextGlobal);
}

/*
 * Arguments    : void
 * Return Type  : void
 */
void fsw_adcs_step_initialize(void)
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtClearAllocCountR2012b(&st, false, 0U, NULL);
  emlrtEnterRtStackR2012b(&st);
  emlrtFirstTimeR2012b(emlrtRootTLSGlobal);
}

/*
 * Arguments    : void
 * Return Type  : void
 */
void fsw_adcs_step_terminate(void)
{
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
}

/*
 * File trailer for _coder_fsw_adcs_step_api.c
 *
 * [EOF]
 */
