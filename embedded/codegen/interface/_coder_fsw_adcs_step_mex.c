/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: _coder_fsw_adcs_step_mex.c
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

/* Include Files */
#include "_coder_fsw_adcs_step_mex.h"
#include "_coder_fsw_adcs_step_api.h"

/* Function Definitions */
/*
 * Arguments    : int32_T nlhs
 *                mxArray *plhs[]
 *                int32_T nrhs
 *                const mxArray *prhs[]
 * Return Type  : void
 */
void mexFunction(int32_T nlhs, mxArray *plhs[], int32_T nrhs,
                 const mxArray *prhs[])
{
  mexAtExit(&fsw_adcs_step_atexit);
  /* Module initialization. */
  fsw_adcs_step_initialize();
  /* Dispatch the entry-point. */
  unsafe_fsw_adcs_step_mexFunction(nlhs, plhs, nrhs, prhs);
  /* Module termination. */
  fsw_adcs_step_terminate();
}

/*
 * Arguments    : void
 * Return Type  : emlrtCTX
 */
emlrtCTX mexFunctionCreateRootTLS(void)
{
  emlrtCreateRootTLSR2022a(&emlrtRootTLSGlobal, &emlrtContextGlobal, NULL, 1,
                           NULL, "UTF-8", true);
  return emlrtRootTLSGlobal;
}

/*
 * Arguments    : int32_T nlhs
 *                mxArray *plhs[10]
 *                int32_T nrhs
 *                const mxArray *prhs[32]
 * Return Type  : void
 */
void unsafe_fsw_adcs_step_mexFunction(int32_T nlhs, mxArray *plhs[10],
                                      int32_T nrhs, const mxArray *prhs[32])
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  const mxArray *outputs[10];
  int32_T i;
  st.tls = emlrtRootTLSGlobal;
  /* Check for proper number of arguments. */
  if (nrhs != 32) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:WrongNumberOfInputs", 5, 12, 32, 4,
                        13, "fsw_adcs_step");
  }
  if (nlhs > 10) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:TooManyOutputArguments", 3, 4, 13,
                        "fsw_adcs_step");
  }
  /* Call the function. */
  fsw_adcs_step_api(prhs, nlhs, outputs);
  /* Copy over outputs to the caller. */
  if (nlhs < 1) {
    i = 1;
  } else {
    i = nlhs;
  }
  emlrtReturnArrays(i, &plhs[0], &outputs[0]);
}

/*
 * File trailer for _coder_fsw_adcs_step_mex.c
 *
 * [EOF]
 */
