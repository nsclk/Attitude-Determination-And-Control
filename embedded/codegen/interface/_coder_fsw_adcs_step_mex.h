/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: _coder_fsw_adcs_step_mex.h
 *
 * MATLAB Coder version            : 5.5
 * C/C++ source code generated on  : 08-Dec-2026 03:01:50
 */

#ifndef _CODER_FSW_ADCS_STEP_MEX_H
#define _CODER_FSW_ADCS_STEP_MEX_H

/* Include Files */
#include "emlrt.h"
#include "mex.h"
#include "tmwtypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
MEXFUNCTION_LINKAGE void mexFunction(int32_T nlhs, mxArray *plhs[],
                                     int32_T nrhs, const mxArray *prhs[]);

emlrtCTX mexFunctionCreateRootTLS(void);

void unsafe_fsw_adcs_step_mexFunction(int32_T nlhs, mxArray *plhs[10],
                                      int32_T nrhs, const mxArray *prhs[32]);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for _coder_fsw_adcs_step_mex.h
 *
 * [EOF]
 */
