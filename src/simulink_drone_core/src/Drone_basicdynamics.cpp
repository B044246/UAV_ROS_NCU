//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: Drone_basicdynamics.cpp
//
// Code generated for Simulink model 'Drone_basicdynamics'.
//
// Model version                  : 1.6
// Simulink Coder version         : 26.1 (R2026a) 20-Nov-2025
// C/C++ source code generated on : Fri Sep 18 14:25:20 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Windows64)
// Code generation objectives:
//    1. Execution efficiency
//    2. RAM efficiency
// Validation result: Not run
//
#include "Drone_basicdynamics.h"
#include <cmath>
#include "rtwtypes.h"
#include <limits>

// private model entry point functions
extern void Drone_basicdynamics_derivatives();
extern "C"
{
  real_T rtNaN { -std::numeric_limits<real_T>::quiet_NaN() };

  real_T rtInf { std::numeric_limits<real_T>::infinity() };

  real_T rtMinusInf { -std::numeric_limits<real_T>::infinity() };

  real32_T rtNaNF { -std::numeric_limits<real32_T>::quiet_NaN() };

  real32_T rtInfF { std::numeric_limits<real32_T>::infinity() };

  real32_T rtMinusInfF { -std::numeric_limits<real32_T>::infinity() };
}

extern "C"
{
  // Return rtInf needed by the generated code.
  static real_T rtGetInf(void)
  {
    return rtInf;
  }

  // Get rtInfF needed by the generated code.
  static real32_T rtGetInfF(void)
  {
    return rtInfF;
  }

  // Return rtMinusInf needed by the generated code.
  static real_T rtGetMinusInf(void)
  {
    return rtMinusInf;
  }

  // Return rtMinusInfF needed by the generated code.
  static real32_T rtGetMinusInfF(void)
  {
    return rtMinusInfF;
  }
}

extern "C"
{
  // Return rtNaN needed by the generated code.
  static real_T rtGetNaN(void)
  {
    return rtNaN;
  }

  // Return rtNaNF needed by the generated code.
  static real32_T rtGetNaNF(void)
  {
    return rtNaNF;
  }
}

extern "C"
{
  // Test if value is infinite
  static boolean_T rtIsInf(real_T value)
  {
    return std::isinf(value);
  }

  // Test if single-precision value is infinite
  static boolean_T rtIsInfF(real32_T value)
  {
    return std::isinf(value);
  }

  // Test if value is not a number
  static boolean_T rtIsNaN(real_T value)
  {
    return std::isnan(value);
  }

  // Test if single-precision value is not a number
  static boolean_T rtIsNaNF(real32_T value)
  {
    return std::isnan(value);
  }
}

//
// This function updates continuous states using the ODE3 fixed-step
// solver algorithm
//
void Drone_basicdynamics::rt_ertODEUpdateContinuousStates(RTWSolverInfo *si )
{
  // Solver Matrices
  static const real_T rt_ODE3_A[3]{
    1.0/2.0, 3.0/4.0, 1.0
  };

  static const real_T rt_ODE3_B[3][3]{
    { 1.0/2.0, 0.0, 0.0 },

    { 0.0, 3.0/4.0, 0.0 },

    { 2.0/9.0, 1.0/3.0, 4.0/9.0 }
  };

  time_T t { rtsiGetT(si) };

  time_T tnew { rtsiGetSolverStopTime(si) };

  time_T h { rtsiGetStepSize(si) };

  real_T *x { rtsiGetContStates(si) };

  ODE3_IntgData *id { static_cast<ODE3_IntgData *>(rtsiGetSolverData(si)) };

  real_T *y { id->y };

  real_T *f0 { id->f[0] };

  real_T *f1 { id->f[1] };

  real_T *f2 { id->f[2] };

  real_T hB[3];
  int_T i;
  int_T nXc { 32 };

  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  // Save the state values at time t in y, we'll use x as ynew.
  (void) std::memcpy(y, x,
                     static_cast<uint_T>(nXc)*sizeof(real_T));

  // Assumes that rtsiSetT and ModelOutputs are up-to-date
  // f0 = f(t,y)
  rtsiSetdX(si, f0);
  Drone_basicdynamics_derivatives();

  // f(:,2) = feval(odefile, t + hA(1), y + f*hB(:,1), args(:)(*));
  hB[0] = h * rt_ODE3_B[0][0];
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[0]);
  rtsiSetdX(si, f1);
  this->step();
  Drone_basicdynamics_derivatives();

  // f(:,3) = feval(odefile, t + hA(2), y + f*hB(:,2), args(:)(*));
  for (i = 0; i <= 1; i++) {
    hB[i] = h * rt_ODE3_B[1][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[1]);
  rtsiSetdX(si, f2);
  this->step();
  Drone_basicdynamics_derivatives();

  // tnew = t + hA(3);
  // ynew = y + f*hB(:,3);
  for (i = 0; i <= 2; i++) {
    hB[i] = h * rt_ODE3_B[2][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1] + f2[i]*hB[2]);
  }

  rtsiSetT(si, tnew);
  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
}

// Model step function
void Drone_basicdynamics::step()
{
  if ((&rtM)->isMajorTimeStep()) {
    // set solver stop time
    rtsiSetSolverStopTime(&(&rtM)->solverInfo,(((&rtM)->Timing.clockTick0+1)*
      (&rtM)->Timing.stepSize0));
  }                                    // end MajorTimeStep

  // Update absolute time of base rate at minor time step
  if ((&rtM)->isMinorTimeStep()) {
    (&rtM)->Timing.t[0] = rtsiGetT(&(&rtM)->solverInfo);
  }

  {
    real_T rtb_MathFunction[9];
    real_T rtb_TmpSignalConversionAtRotati[3];
    real_T riseValLimit;
    real_T rtb_Cos1;
    real_T rtb_Gain6;
    real_T rtb_IntegralGain;
    real_T rtb_IntegralGain_d;
    real_T rtb_IntegralGain_e_tmp;
    real_T rtb_IntegralGain_k;
    real_T rtb_MotorDynamics;
    real_T rtb_MotorDynamics1;
    real_T rtb_MotorDynamics2;
    real_T rtb_MotorDynamics3;
    real_T rtb_Saturation;
    real_T rtb_SignPreSat;
    real_T rtb_SignPreSat_b;
    real_T rtb_SignPreSat_h;
    real_T rtb_SignPreSat_tmp;
    real_T rtb_Sin;
    real_T rtb_Sum3_g;
    real_T rtb_Sum3_i_tmp;
    real_T rtb_error_yaw;
    real_T rtb_x_ang_vel_Bp;
    real_T rtb_y_ang_vel_Bq;
    int32_T i;
    boolean_T limitedCache;

    // Angle2Dcm: '<Root>/Rotation Angles to Direction Cosine Matrix2' incorporates:
    //   Integrator: '<Root>/Integrator'
    //   Integrator: '<Root>/Integrator1'
    //   Integrator: '<Root>/Integrator2'
    //   Math: '<S11>/Math Function'
    //   Trigonometry: '<S1>/Cos'
    //   Trigonometry: '<S1>/Sin'
    //   Trigonometry: '<S1>/Sin1'

    rtb_SignPreSat_tmp = std::cos(rtX.Integrator_CSTATE);
    rtb_IntegralGain_e_tmp = std::sin(rtX.Integrator_CSTATE);
    rtb_Sum3_i_tmp = std::cos(rtX.Integrator1_CSTATE);
    rtb_Gain6 = std::sin(rtX.Integrator1_CSTATE);
    rtb_MotorDynamics = 0.0 * rtb_Gain6 + rtb_Sum3_i_tmp;
    rtb_Sum3_g = 0.0 * rtb_Sum3_i_tmp;
    rtb_MotorDynamics1 = rtb_Sum3_g - rtb_Gain6;
    rtb_SignPreSat_h = rtb_SignPreSat_tmp * 0.0;
    rtb_MotorDynamics2 = (rtb_Sum3_g + rtb_SignPreSat_h) +
      rtb_IntegralGain_e_tmp * rtb_Gain6;
    rtb_MotorDynamics3 = rtb_IntegralGain_e_tmp * 0.0 + rtb_SignPreSat_tmp;
    rtb_SignPreSat = 0.0 * -rtb_Gain6;
    rtb_IntegralGain_k = (rtb_SignPreSat + rtb_SignPreSat_h) +
      rtb_IntegralGain_e_tmp * rtb_Sum3_i_tmp;
    rtb_IntegralGain_d = -rtb_IntegralGain_e_tmp * 0.0;
    rtb_Gain6 = (rtb_Sum3_g + rtb_IntegralGain_d) + rtb_Gain6 *
      rtb_SignPreSat_tmp;
    rtb_SignPreSat_h -= rtb_IntegralGain_e_tmp;
    rtb_Sum3_g = (rtb_SignPreSat + rtb_IntegralGain_d) + rtb_SignPreSat_tmp *
      rtb_Sum3_i_tmp;
    rtb_SignPreSat = std::cos(rtX.Integrator2_CSTATE);
    rtb_IntegralGain_d = std::sin(rtX.Integrator2_CSTATE);
    rtb_error_yaw = rtb_MotorDynamics1 * 0.0;
    rtb_MathFunction[0] = (rtb_MotorDynamics * rtb_SignPreSat + 0.0 *
      -rtb_IntegralGain_d) + rtb_error_yaw;
    rtb_Cos1 = rtb_IntegralGain_k * 0.0;
    rtb_MathFunction[1] = (rtb_SignPreSat * rtb_MotorDynamics2 +
      -rtb_IntegralGain_d * rtb_MotorDynamics3) + rtb_Cos1;
    rtb_IntegralGain = rtb_Sum3_g * 0.0;
    rtb_MathFunction[2] = (rtb_SignPreSat * rtb_Gain6 + -rtb_IntegralGain_d *
      rtb_SignPreSat_h) + rtb_IntegralGain;
    rtb_MathFunction[3] = (rtb_MotorDynamics * rtb_IntegralGain_d + 0.0 *
      rtb_SignPreSat) + rtb_error_yaw;
    rtb_MathFunction[4] = (rtb_IntegralGain_d * rtb_MotorDynamics2 +
      rtb_MotorDynamics3 * rtb_SignPreSat) + rtb_Cos1;
    rtb_MathFunction[5] = (rtb_IntegralGain_d * rtb_Gain6 + rtb_SignPreSat *
      rtb_SignPreSat_h) + rtb_IntegralGain;
    rtb_MathFunction[6] = rtb_MotorDynamics * 0.0 + rtb_MotorDynamics1;
    rtb_MathFunction[7] = (rtb_MotorDynamics2 * 0.0 + rtb_MotorDynamics3 * 0.0)
      + rtb_IntegralGain_k;
    rtb_MathFunction[8] = (rtb_Gain6 * 0.0 + rtb_SignPreSat_h * 0.0) +
      rtb_Sum3_g;

    // TransferFcn: '<S3>/Motor Dynamics'
    rtb_MotorDynamics = 20.0 * rtX.MotorDynamics_CSTATE;

    // TransferFcn: '<S3>/Motor Dynamics1'
    rtb_MotorDynamics1 = 20.0 * rtX.MotorDynamics1_CSTATE;

    // TransferFcn: '<S3>/Motor Dynamics2'
    rtb_MotorDynamics2 = 20.0 * rtX.MotorDynamics2_CSTATE;

    // TransferFcn: '<S3>/Motor Dynamics3'
    rtb_MotorDynamics3 = 20.0 * rtX.MotorDynamics3_CSTATE;

    // SignalConversion generated from: '<Root>/cal_3axis_force_W' incorporates:
    //   Sum: '<S2>/Sum'

    rtb_SignPreSat = ((rtb_MotorDynamics + rtb_MotorDynamics1) +
                      rtb_MotorDynamics2) + rtb_MotorDynamics3;

    // Product: '<Root>/cal_3axis_force_W' incorporates:
    //   Math: '<S11>/Math Function'

    for (i = 0; i < 3; i++) {
      rtb_TmpSignalConversionAtRotati[i] = (rtb_MathFunction[3 * i + 1] * 0.0 +
        rtb_MathFunction[3 * i] * 0.0) + rtb_MathFunction[3 * i + 2] *
        rtb_SignPreSat;
    }

    // End of Product: '<Root>/cal_3axis_force_W'

    // Sum: '<Root>/error_z_pos' incorporates:
    //   Integrator: '<Root>/integrator10'
    //   TransferFcn: '<Root>/一階低通濾波_z_pos'

    rtb_IntegralGain_k = 0.5 * rtX._z_pos_CSTATE - rtX.integrator10_CSTATE;

    // Gain: '<S305>/Derivative Gain' incorporates:
    //   Gain: '<S317>/Proportional Gain'

    rtb_SignPreSat = 2.0 * rtb_IntegralGain_k;

    // Gain: '<S315>/Filter Coefficient' incorporates:
    //   Gain: '<S305>/Derivative Gain'
    //   Integrator: '<S307>/Filter'
    //   Sum: '<S307>/SumD'

    rtDW.FilterCoefficient = (rtb_SignPreSat - rtX.Filter_CSTATE) * 100.0;

    // Sum: '<S321>/Sum' incorporates:
    //   Integrator: '<S312>/Integrator'

    rtb_SignPreSat = (rtb_SignPreSat + rtX.Integrator_CSTATE_k) +
      rtDW.FilterCoefficient;

    // Saturate: '<S319>/Saturation'
    if (rtb_SignPreSat > 29.81) {
      rtb_Cos1 = 29.81;
    } else if (rtb_SignPreSat < -29.81) {
      rtb_Cos1 = -29.81;
    } else {
      rtb_Cos1 = rtb_SignPreSat;
    }

    // Gain: '<S3>/Gain' incorporates:
    //   Constant: '<Root>/hover_thrust'
    //   Saturate: '<S319>/Saturation'
    //   Sum: '<Root>/cal_total_thrust'

    rtb_Sum3_g = (rtb_Cos1 + 9.81) * 0.25;

    // Sum: '<Root>/error_y_pos' incorporates:
    //   Integrator: '<Root>/Integrator9'
    //   TransferFcn: '<Root>/一階低通濾波_y_pos'

    rtb_IntegralGain_d = 0.5 * rtX._y_pos_CSTATE - rtX.Integrator9_CSTATE;

    // Gain: '<S261>/Filter Coefficient' incorporates:
    //   Gain: '<S251>/Derivative Gain'
    //   Integrator: '<S253>/Filter'
    //   Sum: '<S253>/SumD'

    rtDW.FilterCoefficient_m = (0.1 * rtb_IntegralGain_d - rtX.Filter_CSTATE_g) *
      100.0;

    // Sum: '<S267>/Sum' incorporates:
    //   Gain: '<S263>/Proportional Gain'
    //   Integrator: '<S258>/Integrator'

    rtb_SignPreSat_h = (0.01 * rtb_IntegralGain_d + rtX.Integrator_CSTATE_m) +
      rtDW.FilterCoefficient_m;

    // Saturate: '<S265>/Saturation'
    if (rtb_SignPreSat_h > 0.2618) {
      rtb_Gain6 = 0.2618;
    } else if (rtb_SignPreSat_h < -0.2618) {
      rtb_Gain6 = -0.2618;
    } else {
      rtb_Gain6 = rtb_SignPreSat_h;
    }

    // End of Saturate: '<S265>/Saturation'

    // RateLimiter: '<Root>/Rate Limiter1' incorporates:
    //   Gain: '<Root>/Gain6'

    if (rtDW.LastMajorTime == (rtInf)) {
      // RateLimiter: '<Root>/Rate Limiter1' incorporates:
      //   Gain: '<Root>/Gain6'

      rtDW.RateLimiter1 = -rtb_Gain6;
    } else {
      rtb_y_ang_vel_Bq = (&rtM)->Timing.t[0];
      rtb_x_ang_vel_Bp = rtb_y_ang_vel_Bq - rtDW.LastMajorTime;
      if (rtDW.LastMajorTime == rtb_y_ang_vel_Bq) {
        if (rtDW.PrevLimited) {
          // RateLimiter: '<Root>/Rate Limiter1'
          rtDW.RateLimiter1 = rtDW.PrevY;
        } else {
          // RateLimiter: '<Root>/Rate Limiter1' incorporates:
          //   Gain: '<Root>/Gain6'

          rtDW.RateLimiter1 = -rtb_Gain6;
        }
      } else {
        riseValLimit = rtb_x_ang_vel_Bp * 0.5;
        rtb_y_ang_vel_Bq = -rtb_Gain6 - rtDW.PrevY;
        if (rtb_y_ang_vel_Bq > riseValLimit) {
          // RateLimiter: '<Root>/Rate Limiter1'
          rtDW.RateLimiter1 = rtDW.PrevY + riseValLimit;
          limitedCache = true;
        } else {
          rtb_x_ang_vel_Bp *= -0.5;
          if (rtb_y_ang_vel_Bq < rtb_x_ang_vel_Bp) {
            // RateLimiter: '<Root>/Rate Limiter1'
            rtDW.RateLimiter1 = rtDW.PrevY + rtb_x_ang_vel_Bp;
            limitedCache = true;
          } else {
            // RateLimiter: '<Root>/Rate Limiter1'
            rtDW.RateLimiter1 = -rtb_Gain6;
            limitedCache = false;
          }
        }

        if (rtsiIsModeUpdateTimeStep(&(&rtM)->solverInfo)) {
          rtDW.PrevLimited = limitedCache;
        }
      }
    }

    // End of RateLimiter: '<Root>/Rate Limiter1'

    // Sum: '<Root>/error_roll' incorporates:
    //   Integrator: '<Root>/Integrator'

    rtb_Gain6 = rtDW.RateLimiter1 - rtX.Integrator_CSTATE;

    // Gain: '<S153>/Filter Coefficient' incorporates:
    //   Integrator: '<S145>/Filter'
    //   Sum: '<S145>/SumD'

    rtDW.FilterCoefficient_g = (rtb_Gain6 - rtX.Filter_CSTATE_l) * 100.0;

    // Gain: '<S3>/Gain1' incorporates:
    //   Gain: '<S155>/Proportional Gain'
    //   Integrator: '<S150>/Integrator'
    //   Sum: '<S159>/Sum'

    rtb_Sin = ((2.0 * rtb_Gain6 + rtX.Integrator_CSTATE_p) +
               rtDW.FilterCoefficient_g) * 1.9641855032959654;

    // Sum: '<Root>/error_yaw' incorporates:
    //   Integrator: '<Root>/Integrator2'
    //   TransferFcn: '<Root>/一階低通濾波_yaw'

    rtb_error_yaw = 0.5 * rtX._yaw_CSTATE - rtX.Integrator2_CSTATE;

    // Gain: '<S49>/Filter Coefficient' incorporates:
    //   Integrator: '<S41>/Filter'
    //   Sum: '<S41>/SumD'

    rtDW.FilterCoefficient_c = (rtb_error_yaw - rtX.Filter_CSTATE_gc) * 100.0;

    // Gain: '<S3>/Gain2' incorporates:
    //   Gain: '<S51>/Proportional Gain'
    //   Integrator: '<S46>/Integrator'
    //   Sum: '<S55>/Sum'

    rtb_Cos1 = ((2.0 * rtb_error_yaw + rtX.Integrator_CSTATE_l) +
                rtDW.FilterCoefficient_c) * 12.5;

    // Sum: '<Root>/error_x_pos' incorporates:
    //   Integrator: '<Root>/Integrator7'
    //   TransferFcn: '<Root>/一階低通濾波_x_pos'

    rtb_IntegralGain = 0.5 * rtX._x_pos_CSTATE - rtX.Integrator7_CSTATE;

    // Gain: '<S207>/Filter Coefficient' incorporates:
    //   Gain: '<S197>/Derivative Gain'
    //   Integrator: '<S199>/Filter'
    //   Sum: '<S199>/SumD'

    rtDW.FilterCoefficient_p = (0.1 * rtb_IntegralGain - rtX.Filter_CSTATE_o) *
      100.0;

    // Sum: '<S213>/Sum' incorporates:
    //   Gain: '<S209>/Proportional Gain'
    //   Integrator: '<S204>/Integrator'

    rtb_SignPreSat_b = (0.01 * rtb_IntegralGain + rtX.Integrator_CSTATE_n) +
      rtDW.FilterCoefficient_p;

    // Saturate: '<S211>/Saturation'
    if (rtb_SignPreSat_b > 0.2618) {
      rtb_Saturation = 0.2618;
    } else if (rtb_SignPreSat_b < -0.2618) {
      rtb_Saturation = -0.2618;
    } else {
      rtb_Saturation = rtb_SignPreSat_b;
    }

    // End of Saturate: '<S211>/Saturation'

    // RateLimiter: '<Root>/Rate Limiter'
    if (rtDW.LastMajorTime_b == (rtInf)) {
      // RateLimiter: '<Root>/Rate Limiter'
      rtDW.RateLimiter = rtb_Saturation;
    } else {
      rtb_y_ang_vel_Bq = (&rtM)->Timing.t[0];
      rtb_x_ang_vel_Bp = rtb_y_ang_vel_Bq - rtDW.LastMajorTime_b;
      if (rtDW.LastMajorTime_b == rtb_y_ang_vel_Bq) {
        if (rtDW.PrevLimited_p) {
          // RateLimiter: '<Root>/Rate Limiter'
          rtDW.RateLimiter = rtDW.PrevY_j;
        } else {
          // RateLimiter: '<Root>/Rate Limiter'
          rtDW.RateLimiter = rtb_Saturation;
        }
      } else {
        riseValLimit = rtb_x_ang_vel_Bp * 0.5;
        rtb_y_ang_vel_Bq = rtb_Saturation - rtDW.PrevY_j;
        if (rtb_y_ang_vel_Bq > riseValLimit) {
          // RateLimiter: '<Root>/Rate Limiter'
          rtDW.RateLimiter = rtDW.PrevY_j + riseValLimit;
          limitedCache = true;
        } else {
          rtb_x_ang_vel_Bp *= -0.5;
          if (rtb_y_ang_vel_Bq < rtb_x_ang_vel_Bp) {
            // RateLimiter: '<Root>/Rate Limiter'
            rtDW.RateLimiter = rtDW.PrevY_j + rtb_x_ang_vel_Bp;
            limitedCache = true;
          } else {
            // RateLimiter: '<Root>/Rate Limiter'
            rtDW.RateLimiter = rtb_Saturation;
            limitedCache = false;
          }
        }

        if (rtsiIsModeUpdateTimeStep(&(&rtM)->solverInfo)) {
          rtDW.PrevLimited_p = limitedCache;
        }
      }
    }

    // End of RateLimiter: '<Root>/Rate Limiter'

    // Sum: '<Root>/error_pitch' incorporates:
    //   Integrator: '<Root>/Integrator1'

    rtb_x_ang_vel_Bp = rtDW.RateLimiter - rtX.Integrator1_CSTATE;

    // Gain: '<S101>/Filter Coefficient' incorporates:
    //   Integrator: '<S93>/Filter'
    //   Sum: '<S93>/SumD'

    rtDW.FilterCoefficient_c4 = (rtb_x_ang_vel_Bp - rtX.Filter_CSTATE_i) * 100.0;

    // Gain: '<S3>/Gain3' incorporates:
    //   Gain: '<S103>/Proportional Gain'
    //   Integrator: '<S98>/Integrator'
    //   Sum: '<S107>/Sum'

    rtb_y_ang_vel_Bq = ((2.0 * rtb_x_ang_vel_Bp + rtX.Integrator_CSTATE_f) +
                        rtDW.FilterCoefficient_c4) * 1.9641855032959654;

    // Sum: '<S3>/Sum' incorporates:
    //   Sum: '<S3>/Sum3'

    riseValLimit = rtb_Sum3_g - rtb_y_ang_vel_Bq;
    rtb_Saturation = (riseValLimit - rtb_Sin) - rtb_Cos1;

    // Saturate: '<S3>/Saturation'
    if (rtb_Saturation > 5.0) {
      // Saturate: '<S3>/Saturation'
      rtDW.Saturation = 5.0;
    } else if (rtb_Saturation < 0.0) {
      // Saturate: '<S3>/Saturation'
      rtDW.Saturation = 0.0;
    } else {
      // Saturate: '<S3>/Saturation'
      rtDW.Saturation = rtb_Saturation;
    }

    // End of Saturate: '<S3>/Saturation'

    // Sum: '<S3>/Sum1' incorporates:
    //   Sum: '<S3>/Sum2'

    rtb_Sum3_g += rtb_y_ang_vel_Bq;
    rtb_Saturation = (rtb_Sum3_g - rtb_Sin) + rtb_Cos1;

    // Saturate: '<S3>/Saturation1'
    if (rtb_Saturation > 5.0) {
      // Saturate: '<S3>/Saturation1'
      rtDW.Saturation1 = 5.0;
    } else if (rtb_Saturation < 0.0) {
      // Saturate: '<S3>/Saturation1'
      rtDW.Saturation1 = 0.0;
    } else {
      // Saturate: '<S3>/Saturation1'
      rtDW.Saturation1 = rtb_Saturation;
    }

    // End of Saturate: '<S3>/Saturation1'

    // Sum: '<S3>/Sum2'
    rtb_Saturation = (rtb_Sum3_g + rtb_Sin) - rtb_Cos1;

    // Saturate: '<S3>/Saturation2'
    if (rtb_Saturation > 5.0) {
      // Saturate: '<S3>/Saturation2'
      rtDW.Saturation2 = 5.0;
    } else if (rtb_Saturation < 0.0) {
      // Saturate: '<S3>/Saturation2'
      rtDW.Saturation2 = 0.0;
    } else {
      // Saturate: '<S3>/Saturation2'
      rtDW.Saturation2 = rtb_Saturation;
    }

    // End of Saturate: '<S3>/Saturation2'

    // Sum: '<S3>/Sum3'
    rtb_Saturation = (riseValLimit + rtb_Sin) + rtb_Cos1;

    // Saturate: '<S3>/Saturation3'
    if (rtb_Saturation > 5.0) {
      // Saturate: '<S3>/Saturation3'
      rtDW.Saturation3 = 5.0;
    } else if (rtb_Saturation < 0.0) {
      // Saturate: '<S3>/Saturation3'
      rtDW.Saturation3 = 0.0;
    } else {
      // Saturate: '<S3>/Saturation3'
      rtDW.Saturation3 = rtb_Saturation;
    }

    // End of Saturate: '<S3>/Saturation3'

    // Gain: '<S95>/Integral Gain'
    rtDW.IntegralGain = 0.05 * rtb_x_ang_vel_Bp;

    // Gain: '<S194>/ZeroGain'
    rtb_Sum3_g = 0.0 * rtb_SignPreSat_b;

    // DeadZone: '<S196>/DeadZone'
    if (rtb_SignPreSat_b > 0.2618) {
      rtb_SignPreSat_b -= 0.2618;
    } else if (rtb_SignPreSat_b >= -0.2618) {
      rtb_SignPreSat_b = 0.0;
    } else {
      rtb_SignPreSat_b -= -0.2618;
    }

    // End of DeadZone: '<S196>/DeadZone'

    // Gain: '<S201>/Integral Gain'
    rtb_IntegralGain *= 0.0001;

    // Signum: '<S194>/SignPreSat'
    if (std::isnan(rtb_SignPreSat_b)) {
      rtb_Cos1 = (rtNaN);
    } else if (rtb_SignPreSat_b < 0.0) {
      rtb_Cos1 = -1.0;
    } else {
      rtb_Cos1 = (rtb_SignPreSat_b > 0.0);
    }

    // Signum: '<S194>/SignPreIntegrator'
    if (std::isnan(rtb_IntegralGain)) {
      rtb_x_ang_vel_Bp = (rtNaN);
    } else if (rtb_IntegralGain < 0.0) {
      rtb_x_ang_vel_Bp = -1.0;
    } else {
      rtb_x_ang_vel_Bp = (rtb_IntegralGain > 0.0);
    }

    // Logic: '<S194>/AND3' incorporates:
    //   DataTypeConversion: '<S194>/DataTypeConv1'
    //   DataTypeConversion: '<S194>/DataTypeConv2'
    //   RelationalOperator: '<S194>/Equal1'
    //   RelationalOperator: '<S194>/NotEqual'
    //   Signum: '<S194>/SignPreIntegrator'
    //   Signum: '<S194>/SignPreSat'

    rtDW.AND3 = ((rtb_Sum3_g != rtb_SignPreSat_b) && (static_cast<int8_T>
      (rtb_Cos1) == static_cast<int8_T>(rtb_x_ang_vel_Bp)));
    limitedCache = ((&rtM)->isMajorTimeStep() &&
                    (&rtM)->Timing.TaskCounters.TID[1] == 0);
    if (limitedCache) {
      // Memory: '<S194>/Memory'
      rtDW.Memory = rtDW.Memory_PreviousInput;
    }

    // Switch: '<S194>/Switch'
    if (rtDW.Memory) {
      // Switch: '<S194>/Switch' incorporates:
      //   Constant: '<S194>/Constant1'

      rtDW.Switch = 0.0;
    } else {
      // Switch: '<S194>/Switch'
      rtDW.Switch = rtb_IntegralGain;
    }

    // End of Switch: '<S194>/Switch'

    // Gain: '<S43>/Integral Gain'
    rtDW.IntegralGain_h = 0.05 * rtb_error_yaw;

    // Gain: '<S147>/Integral Gain'
    rtDW.IntegralGain_f = 0.05 * rtb_Gain6;

    // Gain: '<S248>/ZeroGain'
    rtb_Sum3_g = 0.0 * rtb_SignPreSat_h;

    // DeadZone: '<S250>/DeadZone'
    if (rtb_SignPreSat_h > 0.2618) {
      rtb_SignPreSat_h -= 0.2618;
    } else if (rtb_SignPreSat_h >= -0.2618) {
      rtb_SignPreSat_h = 0.0;
    } else {
      rtb_SignPreSat_h -= -0.2618;
    }

    // End of DeadZone: '<S250>/DeadZone'

    // Gain: '<S255>/Integral Gain'
    rtb_IntegralGain_d *= 0.0001;

    // Signum: '<S248>/SignPreSat'
    if (std::isnan(rtb_SignPreSat_h)) {
      rtb_Cos1 = (rtNaN);
    } else if (rtb_SignPreSat_h < 0.0) {
      rtb_Cos1 = -1.0;
    } else {
      rtb_Cos1 = (rtb_SignPreSat_h > 0.0);
    }

    // Signum: '<S248>/SignPreIntegrator'
    if (std::isnan(rtb_IntegralGain_d)) {
      rtb_x_ang_vel_Bp = (rtNaN);
    } else if (rtb_IntegralGain_d < 0.0) {
      rtb_x_ang_vel_Bp = -1.0;
    } else {
      rtb_x_ang_vel_Bp = (rtb_IntegralGain_d > 0.0);
    }

    // Logic: '<S248>/AND3' incorporates:
    //   DataTypeConversion: '<S248>/DataTypeConv1'
    //   DataTypeConversion: '<S248>/DataTypeConv2'
    //   RelationalOperator: '<S248>/Equal1'
    //   RelationalOperator: '<S248>/NotEqual'
    //   Signum: '<S248>/SignPreIntegrator'
    //   Signum: '<S248>/SignPreSat'

    rtDW.AND3_n = ((rtb_Sum3_g != rtb_SignPreSat_h) && (static_cast<int8_T>
      (rtb_Cos1) == static_cast<int8_T>(rtb_x_ang_vel_Bp)));
    if (limitedCache) {
      // Memory: '<S248>/Memory'
      rtDW.Memory_m = rtDW.Memory_PreviousInput_k;
    }

    // Switch: '<S248>/Switch'
    if (rtDW.Memory_m) {
      // Switch: '<S248>/Switch' incorporates:
      //   Constant: '<S248>/Constant1'

      rtDW.Switch_j = 0.0;
    } else {
      // Switch: '<S248>/Switch'
      rtDW.Switch_j = rtb_IntegralGain_d;
    }

    // End of Switch: '<S248>/Switch'

    // Gain: '<S302>/ZeroGain'
    rtb_SignPreSat_h = 0.0 * rtb_SignPreSat;

    // DeadZone: '<S304>/DeadZone'
    if (rtb_SignPreSat > 29.81) {
      rtb_SignPreSat -= 29.81;
    } else if (rtb_SignPreSat >= -29.81) {
      rtb_SignPreSat = 0.0;
    } else {
      rtb_SignPreSat -= -29.81;
    }

    // End of DeadZone: '<S304>/DeadZone'

    // Gain: '<S309>/Integral Gain'
    rtb_IntegralGain_k *= 0.02;

    // Signum: '<S302>/SignPreSat'
    if (std::isnan(rtb_SignPreSat)) {
      rtb_Cos1 = (rtNaN);
    } else if (rtb_SignPreSat < 0.0) {
      rtb_Cos1 = -1.0;
    } else {
      rtb_Cos1 = (rtb_SignPreSat > 0.0);
    }

    // Signum: '<S302>/SignPreIntegrator'
    if (std::isnan(rtb_IntegralGain_k)) {
      rtb_x_ang_vel_Bp = (rtNaN);
    } else if (rtb_IntegralGain_k < 0.0) {
      rtb_x_ang_vel_Bp = -1.0;
    } else {
      rtb_x_ang_vel_Bp = (rtb_IntegralGain_k > 0.0);
    }

    // Logic: '<S302>/AND3' incorporates:
    //   DataTypeConversion: '<S302>/DataTypeConv1'
    //   DataTypeConversion: '<S302>/DataTypeConv2'
    //   RelationalOperator: '<S302>/Equal1'
    //   RelationalOperator: '<S302>/NotEqual'
    //   Signum: '<S302>/SignPreIntegrator'
    //   Signum: '<S302>/SignPreSat'

    rtDW.AND3_i = ((rtb_SignPreSat_h != rtb_SignPreSat) && (static_cast<int8_T>
      (rtb_Cos1) == static_cast<int8_T>(rtb_x_ang_vel_Bp)));
    if (limitedCache) {
      // Memory: '<S302>/Memory'
      rtDW.Memory_d = rtDW.Memory_PreviousInput_l;
    }

    // Switch: '<S302>/Switch'
    if (rtDW.Memory_d) {
      // Switch: '<S302>/Switch' incorporates:
      //   Constant: '<S302>/Constant1'

      rtDW.Switch_b = 0.0;
    } else {
      // Switch: '<S302>/Switch'
      rtDW.Switch_b = rtb_IntegralGain_k;
    }

    // End of Switch: '<S302>/Switch'

    // Integrator: '<Root>/integrator'
    rtDW.vel_z = rtX.integrator_CSTATE;

    // Sum: '<Root>/Done plant1' incorporates:
    //   Constant: '<Root>/gravity(mg)1'
    //   Gain: '<Root>/damping_z_pos'

    rtDW.Doneplant1 = (rtb_TmpSignalConversionAtRotati[2] - 9.81) + -0.2 *
      rtDW.vel_z;

    // Integrator: '<Root>/Integrator8'
    rtDW.vel_y = rtX.Integrator8_CSTATE;

    // Sum: '<Root>/Sum13' incorporates:
    //   Gain: '<Root>/damping_y_pos'

    rtDW.Sum13 = -0.2 * rtDW.vel_y + rtb_TmpSignalConversionAtRotati[1];

    // Integrator: '<Root>/Integrator6'
    rtDW.vel_x = rtX.Integrator6_CSTATE;

    // Sum: '<Root>/Sum7' incorporates:
    //   Gain: '<Root>/damping_x_pos'

    rtDW.Sum7 = -0.2 * rtDW.vel_x + rtb_TmpSignalConversionAtRotati[0];

    // Sum: '<S2>/Sum1' incorporates:
    //   Sum: '<S2>/Sum3'

    rtb_SignPreSat = rtb_MotorDynamics1 - rtb_MotorDynamics;

    // Gain: '<S10>/Gain(1//Iy Area Moment of Inertia)' incorporates:
    //   Constant: '<S10>/Constant4'
    //   Gain: '<S10>/damping_pitch'
    //   Gain: '<S2>/Gain'
    //   Integrator: '<S10>/integrator'
    //   Integrator: '<S10>/integrator2'
    //   Integrator: '<S10>/integrator4'
    //   Product: '<S10>/Product1'
    //   Sum: '<S10>/Sum8'
    //   Sum: '<S2>/Sum1'

    rtDW.ang_accl_pitch_B = ((((rtb_SignPreSat + rtb_MotorDynamics2) -
      rtb_MotorDynamics3) * 0.12727922061357855 + -0.2 * rtX.integrator_CSTATE_e)
      + 0.0 * rtX.integrator2_CSTATE * rtX.integrator4_CSTATE) * 50.0;

    // Gain: '<S10>/Gain(1//Ix Area Moment of Inertia)' incorporates:
    //   Constant: '<S10>/Constant3'
    //   Gain: '<S10>/damping_roll'
    //   Gain: '<S2>/Gain1'
    //   Integrator: '<S10>/integrator'
    //   Integrator: '<S10>/integrator2'
    //   Integrator: '<S10>/integrator4'
    //   Product: '<S10>/Product'
    //   Sum: '<S10>/Sum10'
    //   Sum: '<S2>/Sum2'

    rtDW.ang_accl_roll_B = (((((rtb_MotorDynamics2 - rtb_MotorDynamics) -
      rtb_MotorDynamics1) + rtb_MotorDynamics3) * 0.12727922061357855 + 0.0 *
      rtX.integrator_CSTATE_e * rtX.integrator4_CSTATE) + -0.2 *
      rtX.integrator2_CSTATE) * 50.0;

    // Gain: '<S10>/Gain(1//Iz Area Moment of Inertia)' incorporates:
    //   Constant: '<S10>/Constant7'
    //   Gain: '<S10>/damping_yaw'
    //   Gain: '<S2>/Gain2'
    //   Integrator: '<S10>/integrator'
    //   Integrator: '<S10>/integrator2'
    //   Integrator: '<S10>/integrator4'
    //   Product: '<S10>/Product2'
    //   Sum: '<S10>/Sum'
    //   Sum: '<S2>/Sum3'

    rtDW.ang_accl_yaw_B = ((((rtb_SignPreSat - rtb_MotorDynamics2) +
      rtb_MotorDynamics3) * 0.02 + rtX.integrator2_CSTATE *
      rtX.integrator_CSTATE_e * 0.0) + -0.2 * rtX.integrator4_CSTATE) * 50.0;

    // Trigonometry: '<S1>/Cos1' incorporates:
    //   Integrator: '<Root>/Integrator1'

    rtb_Cos1 = std::tan(rtX.Integrator1_CSTATE);

    // Product: '<S1>/Product' incorporates:
    //   Integrator: '<S10>/integrator'
    //   Product: '<S1>/Product4'

    rtb_SignPreSat = rtX.integrator_CSTATE_e * rtb_IntegralGain_e_tmp;

    // Product: '<S1>/Product1' incorporates:
    //   Integrator: '<S10>/integrator4'
    //   Product: '<S1>/Product5'

    rtb_IntegralGain_d = rtX.integrator4_CSTATE * rtb_SignPreSat_tmp;

    // Sum: '<S1>/Sum' incorporates:
    //   Integrator: '<S10>/integrator2'
    //   Product: '<S1>/Product'
    //   Product: '<S1>/Product1'

    rtDW.Sum = (rtb_SignPreSat * rtb_Cos1 + rtX.integrator2_CSTATE) +
      rtb_IntegralGain_d * rtb_Cos1;

    // Product: '<S1>/Divide' incorporates:
    //   Sum: '<S1>/Sum2'

    rtDW.Divide = (rtb_SignPreSat + rtb_IntegralGain_d) / rtb_Sum3_i_tmp;

    // Sum: '<S1>/Sum1' incorporates:
    //   Integrator: '<S10>/integrator'
    //   Integrator: '<S10>/integrator4'
    //   Product: '<S1>/Product2'
    //   Product: '<S1>/Product3'

    rtDW.Sum1 = rtX.integrator_CSTATE_e * rtb_SignPreSat_tmp -
      rtX.integrator4_CSTATE * rtb_IntegralGain_e_tmp;
  }

  if ((&rtM)->isMajorTimeStep()) {
    real_T LastMajorTime_tmp;

    // Update for RateLimiter: '<Root>/Rate Limiter1' incorporates:
    //   RateLimiter: '<Root>/Rate Limiter'

    rtDW.PrevY = rtDW.RateLimiter1;
    LastMajorTime_tmp = (&rtM)->Timing.t[0];
    rtDW.LastMajorTime = LastMajorTime_tmp;

    // Update for RateLimiter: '<Root>/Rate Limiter'
    rtDW.PrevY_j = rtDW.RateLimiter;
    rtDW.LastMajorTime_b = LastMajorTime_tmp;
    if ((&rtM)->isMajorTimeStep() &&
        (&rtM)->Timing.TaskCounters.TID[1] == 0) {
      // Update for Memory: '<S194>/Memory'
      rtDW.Memory_PreviousInput = rtDW.AND3;

      // Update for Memory: '<S248>/Memory'
      rtDW.Memory_PreviousInput_k = rtDW.AND3_n;

      // Update for Memory: '<S302>/Memory'
      rtDW.Memory_PreviousInput_l = rtDW.AND3_i;
    }
  }                                    // end MajorTimeStep

  if ((&rtM)->isMajorTimeStep()) {
    rt_ertODEUpdateContinuousStates(&(&rtM)->solverInfo);

    // Update absolute time for base rate
    // The "clockTick0" counts the number of times the code of this task has
    //  been executed. The absolute time is the multiplication of "clockTick0"
    //  and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
    //  overflow during the application lifespan selected.

    ++(&rtM)->Timing.clockTick0;
    (&rtM)->Timing.t[0] = rtsiGetSolverStopTime(&(&rtM)->solverInfo);

    {
      // Update absolute timer for sample time: [0.4s, 0.0s]
      // The "clockTick1" counts the number of times the code of this task has
      //  been executed. The resolution of this integer timer is 0.4, which is the step size
      //  of the task. Size of "clockTick1" ensures timer will not overflow during the
      //  application lifespan selected.

      (&rtM)->Timing.clockTick1++;
    }
  }                                    // end MajorTimeStep
}

// Derivatives for root system: '<Root>'
void Drone_basicdynamics::Drone_basicdynamics_derivatives()
{
  Drone_basicdynamics::XDot *_rtXdot;
  _rtXdot = ((XDot *) (&rtM)->derivs);

  // Derivatives for Integrator: '<Root>/Integrator2'
  _rtXdot->Integrator2_CSTATE = rtDW.Divide;

  // Derivatives for Integrator: '<Root>/Integrator1'
  _rtXdot->Integrator1_CSTATE = rtDW.Sum1;

  // Derivatives for Integrator: '<Root>/Integrator'
  _rtXdot->Integrator_CSTATE = rtDW.Sum;

  // Derivatives for TransferFcn: '<S3>/Motor Dynamics'
  _rtXdot->MotorDynamics_CSTATE = -20.0 * rtX.MotorDynamics_CSTATE;
  _rtXdot->MotorDynamics_CSTATE += rtDW.Saturation;

  // Derivatives for TransferFcn: '<S3>/Motor Dynamics1'
  _rtXdot->MotorDynamics1_CSTATE = -20.0 * rtX.MotorDynamics1_CSTATE;
  _rtXdot->MotorDynamics1_CSTATE += rtDW.Saturation1;

  // Derivatives for TransferFcn: '<S3>/Motor Dynamics2'
  _rtXdot->MotorDynamics2_CSTATE = -20.0 * rtX.MotorDynamics2_CSTATE;
  _rtXdot->MotorDynamics2_CSTATE += rtDW.Saturation2;

  // Derivatives for TransferFcn: '<S3>/Motor Dynamics3'
  _rtXdot->MotorDynamics3_CSTATE = -20.0 * rtX.MotorDynamics3_CSTATE;
  _rtXdot->MotorDynamics3_CSTATE += rtDW.Saturation3;

  // Derivatives for Integrator: '<Root>/Integrator7'
  _rtXdot->Integrator7_CSTATE = rtDW.vel_x;

  // Derivatives for Integrator: '<Root>/Integrator9'
  _rtXdot->Integrator9_CSTATE = rtDW.vel_y;

  // Derivatives for Integrator: '<Root>/integrator10'
  _rtXdot->integrator10_CSTATE = rtDW.vel_z;

  // Derivatives for TransferFcn: '<Root>/一階低通濾波_z_pos' incorporates:
  //   Constant: '<Root>/target_position_w'

  _rtXdot->_z_pos_CSTATE = -0.5 * rtX._z_pos_CSTATE;
  _rtXdot->_z_pos_CSTATE += 10.0;

  // Derivatives for Integrator: '<S312>/Integrator'
  _rtXdot->Integrator_CSTATE_k = rtDW.Switch_b;

  // Derivatives for Integrator: '<S307>/Filter'
  _rtXdot->Filter_CSTATE = rtDW.FilterCoefficient;

  // Derivatives for TransferFcn: '<Root>/一階低通濾波_y_pos' incorporates:
  //   Constant: '<Root>/target_position_w'

  _rtXdot->_y_pos_CSTATE = -0.5 * rtX._y_pos_CSTATE;
  _rtXdot->_y_pos_CSTATE += 5.0;

  // Derivatives for Integrator: '<S258>/Integrator'
  _rtXdot->Integrator_CSTATE_m = rtDW.Switch_j;

  // Derivatives for Integrator: '<S253>/Filter'
  _rtXdot->Filter_CSTATE_g = rtDW.FilterCoefficient_m;

  // Derivatives for Integrator: '<S150>/Integrator'
  _rtXdot->Integrator_CSTATE_p = rtDW.IntegralGain_f;

  // Derivatives for Integrator: '<S145>/Filter'
  _rtXdot->Filter_CSTATE_l = rtDW.FilterCoefficient_g;

  // Derivatives for TransferFcn: '<Root>/一階低通濾波_yaw'
  _rtXdot->_yaw_CSTATE = -0.5 * rtX._yaw_CSTATE;
  _rtXdot->_yaw_CSTATE += 0.4363323129985824;

  // Derivatives for Integrator: '<S46>/Integrator'
  _rtXdot->Integrator_CSTATE_l = rtDW.IntegralGain_h;

  // Derivatives for Integrator: '<S41>/Filter'
  _rtXdot->Filter_CSTATE_gc = rtDW.FilterCoefficient_c;

  // Derivatives for TransferFcn: '<Root>/一階低通濾波_x_pos' incorporates:
  //   Constant: '<Root>/target_position_w'

  _rtXdot->_x_pos_CSTATE = -0.5 * rtX._x_pos_CSTATE;
  _rtXdot->_x_pos_CSTATE += 3.0;

  // Derivatives for Integrator: '<S204>/Integrator'
  _rtXdot->Integrator_CSTATE_n = rtDW.Switch;

  // Derivatives for Integrator: '<S199>/Filter'
  _rtXdot->Filter_CSTATE_o = rtDW.FilterCoefficient_p;

  // Derivatives for Integrator: '<S98>/Integrator'
  _rtXdot->Integrator_CSTATE_f = rtDW.IntegralGain;

  // Derivatives for Integrator: '<S93>/Filter'
  _rtXdot->Filter_CSTATE_i = rtDW.FilterCoefficient_c4;

  // Derivatives for Integrator: '<Root>/integrator'
  _rtXdot->integrator_CSTATE = rtDW.Doneplant1;

  // Derivatives for Integrator: '<Root>/Integrator8'
  _rtXdot->Integrator8_CSTATE = rtDW.Sum13;

  // Derivatives for Integrator: '<Root>/Integrator6'
  _rtXdot->Integrator6_CSTATE = rtDW.Sum7;

  // Derivatives for Integrator: '<S10>/integrator'
  _rtXdot->integrator_CSTATE_e = rtDW.ang_accl_pitch_B;

  // Derivatives for Integrator: '<S10>/integrator4'
  _rtXdot->integrator4_CSTATE = rtDW.ang_accl_yaw_B;

  // Derivatives for Integrator: '<S10>/integrator2'
  _rtXdot->integrator2_CSTATE = rtDW.ang_accl_roll_B;
}

// Model initialize function
void Drone_basicdynamics::initialize()
{
  // Registration code
  {
    // Setup solver object
    rtsiSetSimTimeStepPtr(&(&rtM)->solverInfo, &(&rtM)->Timing.simTimeStep);
    rtsiSetTPtr(&(&rtM)->solverInfo, (&rtM)->getTPtrPtr());
    rtsiSetStepSizePtr(&(&rtM)->solverInfo, &(&rtM)->Timing.stepSize0);
    rtsiSetdXPtr(&(&rtM)->solverInfo, &(&rtM)->derivs);
    rtsiSetContStatesPtr(&(&rtM)->solverInfo, (real_T **) &(&rtM)->contStates);
    rtsiSetNumContStatesPtr(&(&rtM)->solverInfo, &(&rtM)->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&(&rtM)->solverInfo, &(&rtM)
      ->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&(&rtM)->solverInfo, &(&rtM)
      ->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&(&rtM)->solverInfo, &(&rtM)
      ->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&(&rtM)->solverInfo, (boolean_T**) &(&rtM)
      ->contStateDisabled);
    rtsiSetErrorStatusPtr(&(&rtM)->solverInfo, (&rtM)->getErrorStatusPtr());
    rtsiSetRTModelPtr(&(&rtM)->solverInfo, (&rtM));
  }

  rtsiSetSimTimeStep(&(&rtM)->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&(&rtM)->solverInfo, false);
  rtsiSetIsContModeFrozen(&(&rtM)->solverInfo, false);
  (&rtM)->intgData.y = (&rtM)->odeY;
  (&rtM)->intgData.f[0] = (&rtM)->odeF[0];
  (&rtM)->intgData.f[1] = (&rtM)->odeF[1];
  (&rtM)->intgData.f[2] = (&rtM)->odeF[2];
  (&rtM)->contStates = ((X *) &rtX);
  (&rtM)->contStateDisabled = ((XDis *) &rtXDis);
  (&rtM)->Timing.tStart = (0.0);
  rtsiSetSolverData(&(&rtM)->solverInfo, static_cast<void *>(&(&rtM)->intgData));
  rtsiSetSolverName(&(&rtM)->solverInfo,"ode3");
  (&rtM)->setTPtr(&(&rtM)->Timing.tArray[0]);
  (&rtM)->Timing.stepSize0 = 0.4;

  // InitializeConditions for Integrator: '<Root>/Integrator2'
  rtX.Integrator2_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator1'
  rtX.Integrator1_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator'
  rtX.Integrator_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<S3>/Motor Dynamics'
  rtX.MotorDynamics_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<S3>/Motor Dynamics1'
  rtX.MotorDynamics1_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<S3>/Motor Dynamics2'
  rtX.MotorDynamics2_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<S3>/Motor Dynamics3'
  rtX.MotorDynamics3_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator7'
  rtX.Integrator7_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator9'
  rtX.Integrator9_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/integrator10'
  rtX.integrator10_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<Root>/一階低通濾波_z_pos'
  rtX._z_pos_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S312>/Integrator'
  rtX.Integrator_CSTATE_k = 0.0;

  // InitializeConditions for Integrator: '<S307>/Filter'
  rtX.Filter_CSTATE = 0.0;

  // InitializeConditions for TransferFcn: '<Root>/一階低通濾波_y_pos'
  rtX._y_pos_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S258>/Integrator'
  rtX.Integrator_CSTATE_m = 0.0;

  // InitializeConditions for Integrator: '<S253>/Filter'
  rtX.Filter_CSTATE_g = 0.0;

  // InitializeConditions for RateLimiter: '<Root>/Rate Limiter1'
  rtDW.LastMajorTime = (rtInf);

  // InitializeConditions for Integrator: '<S150>/Integrator'
  rtX.Integrator_CSTATE_p = 0.0;

  // InitializeConditions for Integrator: '<S145>/Filter'
  rtX.Filter_CSTATE_l = 0.0;

  // InitializeConditions for TransferFcn: '<Root>/一階低通濾波_yaw'
  rtX._yaw_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S46>/Integrator'
  rtX.Integrator_CSTATE_l = 0.0;

  // InitializeConditions for Integrator: '<S41>/Filter'
  rtX.Filter_CSTATE_gc = 0.0;

  // InitializeConditions for TransferFcn: '<Root>/一階低通濾波_x_pos'
  rtX._x_pos_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S204>/Integrator'
  rtX.Integrator_CSTATE_n = 0.0;

  // InitializeConditions for Integrator: '<S199>/Filter'
  rtX.Filter_CSTATE_o = 0.0;

  // InitializeConditions for RateLimiter: '<Root>/Rate Limiter'
  rtDW.LastMajorTime_b = (rtInf);

  // InitializeConditions for Integrator: '<S98>/Integrator'
  rtX.Integrator_CSTATE_f = 0.0;

  // InitializeConditions for Integrator: '<S93>/Filter'
  rtX.Filter_CSTATE_i = 0.0;

  // InitializeConditions for Integrator: '<Root>/integrator'
  rtX.integrator_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator8'
  rtX.Integrator8_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<Root>/Integrator6'
  rtX.Integrator6_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S10>/integrator'
  rtX.integrator_CSTATE_e = 0.0;

  // InitializeConditions for Integrator: '<S10>/integrator4'
  rtX.integrator4_CSTATE = 0.0;

  // InitializeConditions for Integrator: '<S10>/integrator2'
  rtX.integrator2_CSTATE = 0.0;
}

time_T** Drone_basicdynamics::RT_MODEL::getTPtrPtr()
{
  return &(Timing.t);
}

time_T* Drone_basicdynamics::RT_MODEL::getTPtr() const
{
  return (Timing.t);
}

void Drone_basicdynamics::RT_MODEL::setTPtr(time_T* aTPtr)
{
  (Timing.t = aTPtr);
}

boolean_T Drone_basicdynamics::RT_MODEL::isMinorTimeStep() const
{
  return ((Timing.simTimeStep) == MINOR_TIME_STEP);
}

boolean_T Drone_basicdynamics::RT_MODEL::getStopRequested() const
{
  return (Timing.stopRequestedFlag);
}

void Drone_basicdynamics::RT_MODEL::setStopRequested(boolean_T aStopRequested)
{
  (Timing.stopRequestedFlag = aStopRequested);
}

boolean_T Drone_basicdynamics::RT_MODEL::isMajorTimeStep() const
{
  return ((Timing.simTimeStep) == MAJOR_TIME_STEP);
}

boolean_T* Drone_basicdynamics::RT_MODEL::getStopRequestedPtr()
{
  return (&(Timing.stopRequestedFlag));
}

const char_T** Drone_basicdynamics::RT_MODEL::getErrorStatusPtr()
{
  return &errorStatus;
}

time_T Drone_basicdynamics::RT_MODEL::getTStart() const
{
  return (Timing.tStart);
}

const char_T* Drone_basicdynamics::RT_MODEL::getErrorStatus() const
{
  return (errorStatus);
}

void Drone_basicdynamics::RT_MODEL::setErrorStatus(const char_T* const
  aErrorStatus)
{
  (errorStatus = aErrorStatus);
}

// Constructor
Drone_basicdynamics::Drone_basicdynamics() :
  rtDW(),
  rtX(),
  rtXDis(),
  rtM()
{
  // Currently there is no constructor body generated.
}

// Destructor
// Currently there is no destructor body generated.
Drone_basicdynamics::~Drone_basicdynamics() = default;

// Real-Time Model get method
Drone_basicdynamics::RT_MODEL * Drone_basicdynamics::getRTM()
{
  return (&rtM);
}

//
// File trailer for generated code.
//
// [EOF]
//
