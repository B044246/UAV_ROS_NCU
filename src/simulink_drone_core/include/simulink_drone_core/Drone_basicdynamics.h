//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: Drone_basicdynamics.h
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
#ifndef DRONE_BASICDYNAMICS_H_
#define DRONE_BASICDYNAMICS_H_
#include <cmath>
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include <cstring>
#ifndef STRUCT_E_ROBOTICS_SLCORE_INTERNAL_BLOC
#define STRUCT_E_ROBOTICS_SLCORE_INTERNAL_BLOC

struct e_robotics_slcore_internal_bloc
{
  boolean_T SampleTimeSpecTypeMask[4];
};

#endif                                // STRUCT_E_ROBOTICS_SLCORE_INTERNAL_BLOC

#ifndef STRUCT_UAV_SLUAV_INTERNAL_SYSTEM_UAVAN
#define STRUCT_UAV_SLUAV_INTERNAL_SYSTEM_UAVAN

struct uav_sluav_internal_system_UAVAn
{
  int32_T isInitialized;
  e_robotics_slcore_internal_bloc SampleTimeHandler;
};

#endif                                // STRUCT_UAV_SLUAV_INTERNAL_SYSTEM_UAVAN

#ifndef ODE3_INTG
#define ODE3_INTG

// ODE3 Integration Data
struct ODE3_IntgData {
  real_T *y;                           // output
  real_T *f[3];                        // derivatives
};

#endif

extern "C"
{
  static real_T rtGetInf(void);
  static real32_T rtGetInfF(void);
  static real_T rtGetMinusInf(void);
  static real32_T rtGetMinusInfF(void);
}                                      // extern "C"

extern "C"
{
  static real_T rtGetNaN(void);
  static real32_T rtGetNaNF(void);
}                                      // extern "C"

extern "C"
{
  extern real_T rtInf;
  extern real_T rtMinusInf;
  extern real_T rtNaN;
  extern real32_T rtInfF;
  extern real32_T rtMinusInfF;
  extern real32_T rtNaNF;
  static boolean_T rtIsInf(real_T value);
  static boolean_T rtIsInfF(real32_T value);
  static boolean_T rtIsNaN(real_T value);
  static boolean_T rtIsNaNF(real32_T value);
}                                      // extern "C"

// Class declaration for model Drone_basicdynamics
class Drone_basicdynamics final
{
  // public data and function members
 public:
  // Block signals and states (default storage) for system '<Root>'
  struct DW {
    real_T FilterCoefficient;          // '<S315>/Filter Coefficient'
    real_T FilterCoefficient_m;        // '<S261>/Filter Coefficient'
    real_T RateLimiter1;               // '<Root>/Rate Limiter1'
    real_T FilterCoefficient_g;        // '<S153>/Filter Coefficient'
    real_T FilterCoefficient_c;        // '<S49>/Filter Coefficient'
    real_T FilterCoefficient_p;        // '<S207>/Filter Coefficient'
    real_T RateLimiter;                // '<Root>/Rate Limiter'
    real_T FilterCoefficient_c4;       // '<S101>/Filter Coefficient'
    real_T Saturation;                 // '<S3>/Saturation'
    real_T Saturation1;                // '<S3>/Saturation1'
    real_T Saturation2;                // '<S3>/Saturation2'
    real_T Saturation3;                // '<S3>/Saturation3'
    real_T IntegralGain;               // '<S95>/Integral Gain'
    real_T Switch;                     // '<S194>/Switch'
    real_T IntegralGain_h;             // '<S43>/Integral Gain'
    real_T IntegralGain_f;             // '<S147>/Integral Gain'
    real_T Switch_j;                   // '<S248>/Switch'
    real_T Switch_b;                   // '<S302>/Switch'
    real_T vel_z;                      // '<Root>/integrator'
    real_T Doneplant1;                 // '<Root>/Done plant1'
    real_T vel_y;                      // '<Root>/Integrator8'
    real_T Sum13;                      // '<Root>/Sum13'
    real_T vel_x;                      // '<Root>/Integrator6'
    real_T Sum7;                       // '<Root>/Sum7'
    real_T ang_accl_pitch_B;      // '<S10>/Gain(1//Iy Area Moment of Inertia)'
    real_T ang_accl_roll_B;       // '<S10>/Gain(1//Ix Area Moment of Inertia)'
    real_T ang_accl_yaw_B;        // '<S10>/Gain(1//Iz Area Moment of Inertia)'
    real_T Sum;                        // '<S1>/Sum'
    real_T Divide;                     // '<S1>/Divide'
    real_T Sum1;                       // '<S1>/Sum1'
    real_T PrevY;                      // '<Root>/Rate Limiter1'
    real_T LastMajorTime;              // '<Root>/Rate Limiter1'
    real_T PrevY_j;                    // '<Root>/Rate Limiter'
    real_T LastMajorTime_b;            // '<Root>/Rate Limiter'
    boolean_T AND3;                    // '<S194>/AND3'
    boolean_T Memory;                  // '<S194>/Memory'
    boolean_T AND3_n;                  // '<S248>/AND3'
    boolean_T Memory_m;                // '<S248>/Memory'
    boolean_T AND3_i;                  // '<S302>/AND3'
    boolean_T Memory_d;                // '<S302>/Memory'
    boolean_T PrevLimited;             // '<Root>/Rate Limiter1'
    boolean_T PrevLimited_p;           // '<Root>/Rate Limiter'
    boolean_T Memory_PreviousInput;    // '<S194>/Memory'
    boolean_T Memory_PreviousInput_k;  // '<S248>/Memory'
    boolean_T Memory_PreviousInput_l;  // '<S302>/Memory'
  };

  // Continuous states (default storage)
  struct X {
    real_T Integrator2_CSTATE;         // '<Root>/Integrator2'
    real_T Integrator1_CSTATE;         // '<Root>/Integrator1'
    real_T Integrator_CSTATE;          // '<Root>/Integrator'
    real_T MotorDynamics_CSTATE;       // '<S3>/Motor Dynamics'
    real_T MotorDynamics1_CSTATE;      // '<S3>/Motor Dynamics1'
    real_T MotorDynamics2_CSTATE;      // '<S3>/Motor Dynamics2'
    real_T MotorDynamics3_CSTATE;      // '<S3>/Motor Dynamics3'
    real_T Integrator7_CSTATE;         // '<Root>/Integrator7'
    real_T Integrator9_CSTATE;         // '<Root>/Integrator9'
    real_T integrator10_CSTATE;        // '<Root>/integrator10'
    real_T _z_pos_CSTATE;              // '<Root>/一階低通濾波_z_pos'
    real_T Integrator_CSTATE_k;        // '<S312>/Integrator'
    real_T Filter_CSTATE;              // '<S307>/Filter'
    real_T _y_pos_CSTATE;              // '<Root>/一階低通濾波_y_pos'
    real_T Integrator_CSTATE_m;        // '<S258>/Integrator'
    real_T Filter_CSTATE_g;            // '<S253>/Filter'
    real_T Integrator_CSTATE_p;        // '<S150>/Integrator'
    real_T Filter_CSTATE_l;            // '<S145>/Filter'
    real_T _yaw_CSTATE;                // '<Root>/一階低通濾波_yaw'
    real_T Integrator_CSTATE_l;        // '<S46>/Integrator'
    real_T Filter_CSTATE_gc;           // '<S41>/Filter'
    real_T _x_pos_CSTATE;              // '<Root>/一階低通濾波_x_pos'
    real_T Integrator_CSTATE_n;        // '<S204>/Integrator'
    real_T Filter_CSTATE_o;            // '<S199>/Filter'
    real_T Integrator_CSTATE_f;        // '<S98>/Integrator'
    real_T Filter_CSTATE_i;            // '<S93>/Filter'
    real_T integrator_CSTATE;          // '<Root>/integrator'
    real_T Integrator8_CSTATE;         // '<Root>/Integrator8'
    real_T Integrator6_CSTATE;         // '<Root>/Integrator6'
    real_T integrator_CSTATE_e;        // '<S10>/integrator'
    real_T integrator4_CSTATE;         // '<S10>/integrator4'
    real_T integrator2_CSTATE;         // '<S10>/integrator2'
  };

  // State derivatives (default storage)
  struct XDot {
    real_T Integrator2_CSTATE;         // '<Root>/Integrator2'
    real_T Integrator1_CSTATE;         // '<Root>/Integrator1'
    real_T Integrator_CSTATE;          // '<Root>/Integrator'
    real_T MotorDynamics_CSTATE;       // '<S3>/Motor Dynamics'
    real_T MotorDynamics1_CSTATE;      // '<S3>/Motor Dynamics1'
    real_T MotorDynamics2_CSTATE;      // '<S3>/Motor Dynamics2'
    real_T MotorDynamics3_CSTATE;      // '<S3>/Motor Dynamics3'
    real_T Integrator7_CSTATE;         // '<Root>/Integrator7'
    real_T Integrator9_CSTATE;         // '<Root>/Integrator9'
    real_T integrator10_CSTATE;        // '<Root>/integrator10'
    real_T _z_pos_CSTATE;              // '<Root>/一階低通濾波_z_pos'
    real_T Integrator_CSTATE_k;        // '<S312>/Integrator'
    real_T Filter_CSTATE;              // '<S307>/Filter'
    real_T _y_pos_CSTATE;              // '<Root>/一階低通濾波_y_pos'
    real_T Integrator_CSTATE_m;        // '<S258>/Integrator'
    real_T Filter_CSTATE_g;            // '<S253>/Filter'
    real_T Integrator_CSTATE_p;        // '<S150>/Integrator'
    real_T Filter_CSTATE_l;            // '<S145>/Filter'
    real_T _yaw_CSTATE;                // '<Root>/一階低通濾波_yaw'
    real_T Integrator_CSTATE_l;        // '<S46>/Integrator'
    real_T Filter_CSTATE_gc;           // '<S41>/Filter'
    real_T _x_pos_CSTATE;              // '<Root>/一階低通濾波_x_pos'
    real_T Integrator_CSTATE_n;        // '<S204>/Integrator'
    real_T Filter_CSTATE_o;            // '<S199>/Filter'
    real_T Integrator_CSTATE_f;        // '<S98>/Integrator'
    real_T Filter_CSTATE_i;            // '<S93>/Filter'
    real_T integrator_CSTATE;          // '<Root>/integrator'
    real_T Integrator8_CSTATE;         // '<Root>/Integrator8'
    real_T Integrator6_CSTATE;         // '<Root>/Integrator6'
    real_T integrator_CSTATE_e;        // '<S10>/integrator'
    real_T integrator4_CSTATE;         // '<S10>/integrator4'
    real_T integrator2_CSTATE;         // '<S10>/integrator2'
  };

  // State disabled
  struct XDis {
    boolean_T Integrator2_CSTATE;      // '<Root>/Integrator2'
    boolean_T Integrator1_CSTATE;      // '<Root>/Integrator1'
    boolean_T Integrator_CSTATE;       // '<Root>/Integrator'
    boolean_T MotorDynamics_CSTATE;    // '<S3>/Motor Dynamics'
    boolean_T MotorDynamics1_CSTATE;   // '<S3>/Motor Dynamics1'
    boolean_T MotorDynamics2_CSTATE;   // '<S3>/Motor Dynamics2'
    boolean_T MotorDynamics3_CSTATE;   // '<S3>/Motor Dynamics3'
    boolean_T Integrator7_CSTATE;      // '<Root>/Integrator7'
    boolean_T Integrator9_CSTATE;      // '<Root>/Integrator9'
    boolean_T integrator10_CSTATE;     // '<Root>/integrator10'
    boolean_T _z_pos_CSTATE;           // '<Root>/一階低通濾波_z_pos'
    boolean_T Integrator_CSTATE_k;     // '<S312>/Integrator'
    boolean_T Filter_CSTATE;           // '<S307>/Filter'
    boolean_T _y_pos_CSTATE;           // '<Root>/一階低通濾波_y_pos'
    boolean_T Integrator_CSTATE_m;     // '<S258>/Integrator'
    boolean_T Filter_CSTATE_g;         // '<S253>/Filter'
    boolean_T Integrator_CSTATE_p;     // '<S150>/Integrator'
    boolean_T Filter_CSTATE_l;         // '<S145>/Filter'
    boolean_T _yaw_CSTATE;             // '<Root>/一階低通濾波_yaw'
    boolean_T Integrator_CSTATE_l;     // '<S46>/Integrator'
    boolean_T Filter_CSTATE_gc;        // '<S41>/Filter'
    boolean_T _x_pos_CSTATE;           // '<Root>/一階低通濾波_x_pos'
    boolean_T Integrator_CSTATE_n;     // '<S204>/Integrator'
    boolean_T Filter_CSTATE_o;         // '<S199>/Filter'
    boolean_T Integrator_CSTATE_f;     // '<S98>/Integrator'
    boolean_T Filter_CSTATE_i;         // '<S93>/Filter'
    boolean_T integrator_CSTATE;       // '<Root>/integrator'
    boolean_T Integrator8_CSTATE;      // '<Root>/Integrator8'
    boolean_T Integrator6_CSTATE;      // '<Root>/Integrator6'
    boolean_T integrator_CSTATE_e;     // '<S10>/integrator'
    boolean_T integrator4_CSTATE;      // '<S10>/integrator4'
    boolean_T integrator2_CSTATE;      // '<S10>/integrator2'
  };

  // Real-time Model Data Structure
  using odeFSubArray = real_T[32];
  struct RT_MODEL {
    const char_T *errorStatus;
    RTWSolverInfo solverInfo;
    X *contStates;
    int_T *periodicContStateIndices;
    real_T *periodicContStateRanges;
    real_T *derivs;
    XDis *contStateDisabled;
    boolean_T zCCacheNeedsReset;
    boolean_T derivCacheNeedsReset;
    boolean_T CTOutputIncnstWithState;
    real_T odeY[32];
    real_T odeF[3][32];
    ODE3_IntgData intgData;

    //
    //  Sizes:
    //  The following substructure contains sizes information
    //  for many of the model attributes such as inputs, outputs,
    //  dwork, sample times, etc.

    struct {
      int_T numContStates;
      int_T numPeriodicContStates;
      int_T numSampTimes;
    } Sizes;

    //
    //  Timing:
    //  The following substructure contains information regarding
    //  the timing information for the model.

    struct {
      uint32_T clockTick0;
      time_T stepSize0;
      uint32_T clockTick1;
      struct {
        uint8_T TID[2];
      } TaskCounters;

      time_T tStart;
      SimTimeStep simTimeStep;
      boolean_T stopRequestedFlag;
      time_T *t;
      time_T tArray[2];
    } Timing;

    time_T** getTPtrPtr();
    time_T* getTPtr() const;
    void setTPtr(time_T* aTPtr);
    boolean_T isMinorTimeStep() const;
    boolean_T getStopRequested() const;
    void setStopRequested(boolean_T aStopRequested);
    boolean_T isMajorTimeStep() const;
    boolean_T* getStopRequestedPtr();
    const char_T** getErrorStatusPtr();
    time_T getTStart() const;
    const char_T* getErrorStatus() const;
    void setErrorStatus(const char_T* const aErrorStatus);
  };

  // Copy Constructor
  Drone_basicdynamics(Drone_basicdynamics const&) = delete;

  // Assignment Operator
  Drone_basicdynamics& operator= (Drone_basicdynamics const&) & = delete;

  // Move Constructor
  Drone_basicdynamics(Drone_basicdynamics &&) = delete;

  // Move Assignment Operator
  Drone_basicdynamics& operator= (Drone_basicdynamics &&) = delete;

  // Real-Time Model get method
  Drone_basicdynamics::RT_MODEL * getRTM();

  // model initialize function
  void initialize();

  // model step function
  void step();

  // Constructor
  Drone_basicdynamics();

  // Destructor
  ~Drone_basicdynamics();

  // private data and function members
 private:
  // Block states
  DW rtDW;

  // Block continuous states
  X rtX;

  // Block Continuous state disabled vector
  XDis rtXDis;

  // Global mass matrix

  // Continuous states update member function
  void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si );

  // Derivatives member function
  void Drone_basicdynamics_derivatives();

  // Real-Time Model
  RT_MODEL rtM;
};

//-
//  These blocks were eliminated from the model due to optimizations:
//
//  Block '<Root>/Height Scope' : Unused code path elimination
//  Block '<Root>/Scope' : Unused code path elimination
//  Block '<Root>/pitch_scope' : Unused code path elimination
//  Block '<Root>/rad to deg3' : Unused code path elimination
//  Block '<Root>/rad to deg4' : Unused code path elimination
//  Block '<Root>/rad to deg5' : Unused code path elimination
//  Block '<Root>/roll_scope' : Unused code path elimination
//  Block '<Root>/x position scope' : Unused code path elimination
//  Block '<Root>/y position scope' : Unused code path elimination
//  Block '<Root>/yaw scope' : Unused code path elimination
//  Block '<Root>/yaw_scope' : Unused code path elimination
//  Block '<Root>/1//m(1)' : Eliminated nontunable gain of 1
//  Block '<Root>/1//m(2)' : Eliminated nontunable gain of 1
//  Block '<Root>/Gain(1//m m=1kg)1' : Eliminated nontunable gain of 1
//  Block '<S39>/Derivative Gain' : Eliminated nontunable gain of 1
//  Block '<S91>/Derivative Gain' : Eliminated nontunable gain of 1
//  Block '<S143>/Derivative Gain' : Eliminated nontunable gain of 1


//-
//  The generated code includes comments that allow you to trace directly
//  back to the appropriate location in the model.  The basic format
//  is <system>/block_name, where system is the system number (uniquely
//  assigned by Simulink) and block_name is the name of the block.
//
//  Use the MATLAB hilite_system command to trace the generated code back
//  to the model.  For example,
//
//  hilite_system('<S3>')    - opens system 3
//  hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
//
//  Here is the system hierarchy for this model
//
//  '<Root>' : 'Drone_basicdynamics'
//  '<S1>'   : 'Drone_basicdynamics/Eule r angle rate transformation'
//  '<S2>'   : 'Drone_basicdynamics/Motor Dynamics'
//  '<S3>'   : 'Drone_basicdynamics/Motor Mixer'
//  '<S4>'   : 'Drone_basicdynamics/PID_ yaw'
//  '<S5>'   : 'Drone_basicdynamics/PID_pitch'
//  '<S6>'   : 'Drone_basicdynamics/PID_roll'
//  '<S7>'   : 'Drone_basicdynamics/PID_x_pos'
//  '<S8>'   : 'Drone_basicdynamics/PID_y_pos'
//  '<S9>'   : 'Drone_basicdynamics/PID_z_pos'
//  '<S10>'  : 'Drone_basicdynamics/Rigid body rotational dynamics'
//  '<S11>'  : 'Drone_basicdynamics/Transpose'
//  '<S12>'  : 'Drone_basicdynamics/PID_ yaw/Anti-windup'
//  '<S13>'  : 'Drone_basicdynamics/PID_ yaw/D Gain'
//  '<S14>'  : 'Drone_basicdynamics/PID_ yaw/External Derivative'
//  '<S15>'  : 'Drone_basicdynamics/PID_ yaw/Filter'
//  '<S16>'  : 'Drone_basicdynamics/PID_ yaw/Filter ICs'
//  '<S17>'  : 'Drone_basicdynamics/PID_ yaw/I Gain'
//  '<S18>'  : 'Drone_basicdynamics/PID_ yaw/Ideal P Gain'
//  '<S19>'  : 'Drone_basicdynamics/PID_ yaw/Ideal P Gain Fdbk'
//  '<S20>'  : 'Drone_basicdynamics/PID_ yaw/Integrator'
//  '<S21>'  : 'Drone_basicdynamics/PID_ yaw/Integrator ICs'
//  '<S22>'  : 'Drone_basicdynamics/PID_ yaw/N Copy'
//  '<S23>'  : 'Drone_basicdynamics/PID_ yaw/N Gain'
//  '<S24>'  : 'Drone_basicdynamics/PID_ yaw/P Copy'
//  '<S25>'  : 'Drone_basicdynamics/PID_ yaw/Parallel P Gain'
//  '<S26>'  : 'Drone_basicdynamics/PID_ yaw/Reset Signal'
//  '<S27>'  : 'Drone_basicdynamics/PID_ yaw/Saturation'
//  '<S28>'  : 'Drone_basicdynamics/PID_ yaw/Saturation Fdbk'
//  '<S29>'  : 'Drone_basicdynamics/PID_ yaw/Sum'
//  '<S30>'  : 'Drone_basicdynamics/PID_ yaw/Sum Fdbk'
//  '<S31>'  : 'Drone_basicdynamics/PID_ yaw/Tracking Mode'
//  '<S32>'  : 'Drone_basicdynamics/PID_ yaw/Tracking Mode Sum'
//  '<S33>'  : 'Drone_basicdynamics/PID_ yaw/Tsamp - Integral'
//  '<S34>'  : 'Drone_basicdynamics/PID_ yaw/Tsamp - Ngain'
//  '<S35>'  : 'Drone_basicdynamics/PID_ yaw/postSat Signal'
//  '<S36>'  : 'Drone_basicdynamics/PID_ yaw/preInt Signal'
//  '<S37>'  : 'Drone_basicdynamics/PID_ yaw/preSat Signal'
//  '<S38>'  : 'Drone_basicdynamics/PID_ yaw/Anti-windup/Passthrough'
//  '<S39>'  : 'Drone_basicdynamics/PID_ yaw/D Gain/Internal Parameters'
//  '<S40>'  : 'Drone_basicdynamics/PID_ yaw/External Derivative/Error'
//  '<S41>'  : 'Drone_basicdynamics/PID_ yaw/Filter/Cont. Filter'
//  '<S42>'  : 'Drone_basicdynamics/PID_ yaw/Filter ICs/Internal IC - Filter'
//  '<S43>'  : 'Drone_basicdynamics/PID_ yaw/I Gain/Internal Parameters'
//  '<S44>'  : 'Drone_basicdynamics/PID_ yaw/Ideal P Gain/Passthrough'
//  '<S45>'  : 'Drone_basicdynamics/PID_ yaw/Ideal P Gain Fdbk/Disabled'
//  '<S46>'  : 'Drone_basicdynamics/PID_ yaw/Integrator/Continuous'
//  '<S47>'  : 'Drone_basicdynamics/PID_ yaw/Integrator ICs/Internal IC'
//  '<S48>'  : 'Drone_basicdynamics/PID_ yaw/N Copy/Disabled'
//  '<S49>'  : 'Drone_basicdynamics/PID_ yaw/N Gain/Internal Parameters'
//  '<S50>'  : 'Drone_basicdynamics/PID_ yaw/P Copy/Disabled'
//  '<S51>'  : 'Drone_basicdynamics/PID_ yaw/Parallel P Gain/Internal Parameters'
//  '<S52>'  : 'Drone_basicdynamics/PID_ yaw/Reset Signal/Disabled'
//  '<S53>'  : 'Drone_basicdynamics/PID_ yaw/Saturation/Passthrough'
//  '<S54>'  : 'Drone_basicdynamics/PID_ yaw/Saturation Fdbk/Disabled'
//  '<S55>'  : 'Drone_basicdynamics/PID_ yaw/Sum/Sum_PID'
//  '<S56>'  : 'Drone_basicdynamics/PID_ yaw/Sum Fdbk/Disabled'
//  '<S57>'  : 'Drone_basicdynamics/PID_ yaw/Tracking Mode/Disabled'
//  '<S58>'  : 'Drone_basicdynamics/PID_ yaw/Tracking Mode Sum/Passthrough'
//  '<S59>'  : 'Drone_basicdynamics/PID_ yaw/Tsamp - Integral/TsSignalSpecification'
//  '<S60>'  : 'Drone_basicdynamics/PID_ yaw/Tsamp - Ngain/Passthrough'
//  '<S61>'  : 'Drone_basicdynamics/PID_ yaw/postSat Signal/Forward_Path'
//  '<S62>'  : 'Drone_basicdynamics/PID_ yaw/preInt Signal/Internal PreInt'
//  '<S63>'  : 'Drone_basicdynamics/PID_ yaw/preSat Signal/Forward_Path'
//  '<S64>'  : 'Drone_basicdynamics/PID_pitch/Anti-windup'
//  '<S65>'  : 'Drone_basicdynamics/PID_pitch/D Gain'
//  '<S66>'  : 'Drone_basicdynamics/PID_pitch/External Derivative'
//  '<S67>'  : 'Drone_basicdynamics/PID_pitch/Filter'
//  '<S68>'  : 'Drone_basicdynamics/PID_pitch/Filter ICs'
//  '<S69>'  : 'Drone_basicdynamics/PID_pitch/I Gain'
//  '<S70>'  : 'Drone_basicdynamics/PID_pitch/Ideal P Gain'
//  '<S71>'  : 'Drone_basicdynamics/PID_pitch/Ideal P Gain Fdbk'
//  '<S72>'  : 'Drone_basicdynamics/PID_pitch/Integrator'
//  '<S73>'  : 'Drone_basicdynamics/PID_pitch/Integrator ICs'
//  '<S74>'  : 'Drone_basicdynamics/PID_pitch/N Copy'
//  '<S75>'  : 'Drone_basicdynamics/PID_pitch/N Gain'
//  '<S76>'  : 'Drone_basicdynamics/PID_pitch/P Copy'
//  '<S77>'  : 'Drone_basicdynamics/PID_pitch/Parallel P Gain'
//  '<S78>'  : 'Drone_basicdynamics/PID_pitch/Reset Signal'
//  '<S79>'  : 'Drone_basicdynamics/PID_pitch/Saturation'
//  '<S80>'  : 'Drone_basicdynamics/PID_pitch/Saturation Fdbk'
//  '<S81>'  : 'Drone_basicdynamics/PID_pitch/Sum'
//  '<S82>'  : 'Drone_basicdynamics/PID_pitch/Sum Fdbk'
//  '<S83>'  : 'Drone_basicdynamics/PID_pitch/Tracking Mode'
//  '<S84>'  : 'Drone_basicdynamics/PID_pitch/Tracking Mode Sum'
//  '<S85>'  : 'Drone_basicdynamics/PID_pitch/Tsamp - Integral'
//  '<S86>'  : 'Drone_basicdynamics/PID_pitch/Tsamp - Ngain'
//  '<S87>'  : 'Drone_basicdynamics/PID_pitch/postSat Signal'
//  '<S88>'  : 'Drone_basicdynamics/PID_pitch/preInt Signal'
//  '<S89>'  : 'Drone_basicdynamics/PID_pitch/preSat Signal'
//  '<S90>'  : 'Drone_basicdynamics/PID_pitch/Anti-windup/Passthrough'
//  '<S91>'  : 'Drone_basicdynamics/PID_pitch/D Gain/Internal Parameters'
//  '<S92>'  : 'Drone_basicdynamics/PID_pitch/External Derivative/Error'
//  '<S93>'  : 'Drone_basicdynamics/PID_pitch/Filter/Cont. Filter'
//  '<S94>'  : 'Drone_basicdynamics/PID_pitch/Filter ICs/Internal IC - Filter'
//  '<S95>'  : 'Drone_basicdynamics/PID_pitch/I Gain/Internal Parameters'
//  '<S96>'  : 'Drone_basicdynamics/PID_pitch/Ideal P Gain/Passthrough'
//  '<S97>'  : 'Drone_basicdynamics/PID_pitch/Ideal P Gain Fdbk/Disabled'
//  '<S98>'  : 'Drone_basicdynamics/PID_pitch/Integrator/Continuous'
//  '<S99>'  : 'Drone_basicdynamics/PID_pitch/Integrator ICs/Internal IC'
//  '<S100>' : 'Drone_basicdynamics/PID_pitch/N Copy/Disabled'
//  '<S101>' : 'Drone_basicdynamics/PID_pitch/N Gain/Internal Parameters'
//  '<S102>' : 'Drone_basicdynamics/PID_pitch/P Copy/Disabled'
//  '<S103>' : 'Drone_basicdynamics/PID_pitch/Parallel P Gain/Internal Parameters'
//  '<S104>' : 'Drone_basicdynamics/PID_pitch/Reset Signal/Disabled'
//  '<S105>' : 'Drone_basicdynamics/PID_pitch/Saturation/Passthrough'
//  '<S106>' : 'Drone_basicdynamics/PID_pitch/Saturation Fdbk/Disabled'
//  '<S107>' : 'Drone_basicdynamics/PID_pitch/Sum/Sum_PID'
//  '<S108>' : 'Drone_basicdynamics/PID_pitch/Sum Fdbk/Disabled'
//  '<S109>' : 'Drone_basicdynamics/PID_pitch/Tracking Mode/Disabled'
//  '<S110>' : 'Drone_basicdynamics/PID_pitch/Tracking Mode Sum/Passthrough'
//  '<S111>' : 'Drone_basicdynamics/PID_pitch/Tsamp - Integral/TsSignalSpecification'
//  '<S112>' : 'Drone_basicdynamics/PID_pitch/Tsamp - Ngain/Passthrough'
//  '<S113>' : 'Drone_basicdynamics/PID_pitch/postSat Signal/Forward_Path'
//  '<S114>' : 'Drone_basicdynamics/PID_pitch/preInt Signal/Internal PreInt'
//  '<S115>' : 'Drone_basicdynamics/PID_pitch/preSat Signal/Forward_Path'
//  '<S116>' : 'Drone_basicdynamics/PID_roll/Anti-windup'
//  '<S117>' : 'Drone_basicdynamics/PID_roll/D Gain'
//  '<S118>' : 'Drone_basicdynamics/PID_roll/External Derivative'
//  '<S119>' : 'Drone_basicdynamics/PID_roll/Filter'
//  '<S120>' : 'Drone_basicdynamics/PID_roll/Filter ICs'
//  '<S121>' : 'Drone_basicdynamics/PID_roll/I Gain'
//  '<S122>' : 'Drone_basicdynamics/PID_roll/Ideal P Gain'
//  '<S123>' : 'Drone_basicdynamics/PID_roll/Ideal P Gain Fdbk'
//  '<S124>' : 'Drone_basicdynamics/PID_roll/Integrator'
//  '<S125>' : 'Drone_basicdynamics/PID_roll/Integrator ICs'
//  '<S126>' : 'Drone_basicdynamics/PID_roll/N Copy'
//  '<S127>' : 'Drone_basicdynamics/PID_roll/N Gain'
//  '<S128>' : 'Drone_basicdynamics/PID_roll/P Copy'
//  '<S129>' : 'Drone_basicdynamics/PID_roll/Parallel P Gain'
//  '<S130>' : 'Drone_basicdynamics/PID_roll/Reset Signal'
//  '<S131>' : 'Drone_basicdynamics/PID_roll/Saturation'
//  '<S132>' : 'Drone_basicdynamics/PID_roll/Saturation Fdbk'
//  '<S133>' : 'Drone_basicdynamics/PID_roll/Sum'
//  '<S134>' : 'Drone_basicdynamics/PID_roll/Sum Fdbk'
//  '<S135>' : 'Drone_basicdynamics/PID_roll/Tracking Mode'
//  '<S136>' : 'Drone_basicdynamics/PID_roll/Tracking Mode Sum'
//  '<S137>' : 'Drone_basicdynamics/PID_roll/Tsamp - Integral'
//  '<S138>' : 'Drone_basicdynamics/PID_roll/Tsamp - Ngain'
//  '<S139>' : 'Drone_basicdynamics/PID_roll/postSat Signal'
//  '<S140>' : 'Drone_basicdynamics/PID_roll/preInt Signal'
//  '<S141>' : 'Drone_basicdynamics/PID_roll/preSat Signal'
//  '<S142>' : 'Drone_basicdynamics/PID_roll/Anti-windup/Passthrough'
//  '<S143>' : 'Drone_basicdynamics/PID_roll/D Gain/Internal Parameters'
//  '<S144>' : 'Drone_basicdynamics/PID_roll/External Derivative/Error'
//  '<S145>' : 'Drone_basicdynamics/PID_roll/Filter/Cont. Filter'
//  '<S146>' : 'Drone_basicdynamics/PID_roll/Filter ICs/Internal IC - Filter'
//  '<S147>' : 'Drone_basicdynamics/PID_roll/I Gain/Internal Parameters'
//  '<S148>' : 'Drone_basicdynamics/PID_roll/Ideal P Gain/Passthrough'
//  '<S149>' : 'Drone_basicdynamics/PID_roll/Ideal P Gain Fdbk/Disabled'
//  '<S150>' : 'Drone_basicdynamics/PID_roll/Integrator/Continuous'
//  '<S151>' : 'Drone_basicdynamics/PID_roll/Integrator ICs/Internal IC'
//  '<S152>' : 'Drone_basicdynamics/PID_roll/N Copy/Disabled'
//  '<S153>' : 'Drone_basicdynamics/PID_roll/N Gain/Internal Parameters'
//  '<S154>' : 'Drone_basicdynamics/PID_roll/P Copy/Disabled'
//  '<S155>' : 'Drone_basicdynamics/PID_roll/Parallel P Gain/Internal Parameters'
//  '<S156>' : 'Drone_basicdynamics/PID_roll/Reset Signal/Disabled'
//  '<S157>' : 'Drone_basicdynamics/PID_roll/Saturation/Passthrough'
//  '<S158>' : 'Drone_basicdynamics/PID_roll/Saturation Fdbk/Disabled'
//  '<S159>' : 'Drone_basicdynamics/PID_roll/Sum/Sum_PID'
//  '<S160>' : 'Drone_basicdynamics/PID_roll/Sum Fdbk/Disabled'
//  '<S161>' : 'Drone_basicdynamics/PID_roll/Tracking Mode/Disabled'
//  '<S162>' : 'Drone_basicdynamics/PID_roll/Tracking Mode Sum/Passthrough'
//  '<S163>' : 'Drone_basicdynamics/PID_roll/Tsamp - Integral/TsSignalSpecification'
//  '<S164>' : 'Drone_basicdynamics/PID_roll/Tsamp - Ngain/Passthrough'
//  '<S165>' : 'Drone_basicdynamics/PID_roll/postSat Signal/Forward_Path'
//  '<S166>' : 'Drone_basicdynamics/PID_roll/preInt Signal/Internal PreInt'
//  '<S167>' : 'Drone_basicdynamics/PID_roll/preSat Signal/Forward_Path'
//  '<S168>' : 'Drone_basicdynamics/PID_x_pos/Anti-windup'
//  '<S169>' : 'Drone_basicdynamics/PID_x_pos/D Gain'
//  '<S170>' : 'Drone_basicdynamics/PID_x_pos/External Derivative'
//  '<S171>' : 'Drone_basicdynamics/PID_x_pos/Filter'
//  '<S172>' : 'Drone_basicdynamics/PID_x_pos/Filter ICs'
//  '<S173>' : 'Drone_basicdynamics/PID_x_pos/I Gain'
//  '<S174>' : 'Drone_basicdynamics/PID_x_pos/Ideal P Gain'
//  '<S175>' : 'Drone_basicdynamics/PID_x_pos/Ideal P Gain Fdbk'
//  '<S176>' : 'Drone_basicdynamics/PID_x_pos/Integrator'
//  '<S177>' : 'Drone_basicdynamics/PID_x_pos/Integrator ICs'
//  '<S178>' : 'Drone_basicdynamics/PID_x_pos/N Copy'
//  '<S179>' : 'Drone_basicdynamics/PID_x_pos/N Gain'
//  '<S180>' : 'Drone_basicdynamics/PID_x_pos/P Copy'
//  '<S181>' : 'Drone_basicdynamics/PID_x_pos/Parallel P Gain'
//  '<S182>' : 'Drone_basicdynamics/PID_x_pos/Reset Signal'
//  '<S183>' : 'Drone_basicdynamics/PID_x_pos/Saturation'
//  '<S184>' : 'Drone_basicdynamics/PID_x_pos/Saturation Fdbk'
//  '<S185>' : 'Drone_basicdynamics/PID_x_pos/Sum'
//  '<S186>' : 'Drone_basicdynamics/PID_x_pos/Sum Fdbk'
//  '<S187>' : 'Drone_basicdynamics/PID_x_pos/Tracking Mode'
//  '<S188>' : 'Drone_basicdynamics/PID_x_pos/Tracking Mode Sum'
//  '<S189>' : 'Drone_basicdynamics/PID_x_pos/Tsamp - Integral'
//  '<S190>' : 'Drone_basicdynamics/PID_x_pos/Tsamp - Ngain'
//  '<S191>' : 'Drone_basicdynamics/PID_x_pos/postSat Signal'
//  '<S192>' : 'Drone_basicdynamics/PID_x_pos/preInt Signal'
//  '<S193>' : 'Drone_basicdynamics/PID_x_pos/preSat Signal'
//  '<S194>' : 'Drone_basicdynamics/PID_x_pos/Anti-windup/Cont. Clamping Parallel'
//  '<S195>' : 'Drone_basicdynamics/PID_x_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone'
//  '<S196>' : 'Drone_basicdynamics/PID_x_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone/Enabled'
//  '<S197>' : 'Drone_basicdynamics/PID_x_pos/D Gain/Internal Parameters'
//  '<S198>' : 'Drone_basicdynamics/PID_x_pos/External Derivative/Error'
//  '<S199>' : 'Drone_basicdynamics/PID_x_pos/Filter/Cont. Filter'
//  '<S200>' : 'Drone_basicdynamics/PID_x_pos/Filter ICs/Internal IC - Filter'
//  '<S201>' : 'Drone_basicdynamics/PID_x_pos/I Gain/Internal Parameters'
//  '<S202>' : 'Drone_basicdynamics/PID_x_pos/Ideal P Gain/Passthrough'
//  '<S203>' : 'Drone_basicdynamics/PID_x_pos/Ideal P Gain Fdbk/Disabled'
//  '<S204>' : 'Drone_basicdynamics/PID_x_pos/Integrator/Continuous'
//  '<S205>' : 'Drone_basicdynamics/PID_x_pos/Integrator ICs/Internal IC'
//  '<S206>' : 'Drone_basicdynamics/PID_x_pos/N Copy/Disabled'
//  '<S207>' : 'Drone_basicdynamics/PID_x_pos/N Gain/Internal Parameters'
//  '<S208>' : 'Drone_basicdynamics/PID_x_pos/P Copy/Disabled'
//  '<S209>' : 'Drone_basicdynamics/PID_x_pos/Parallel P Gain/Internal Parameters'
//  '<S210>' : 'Drone_basicdynamics/PID_x_pos/Reset Signal/Disabled'
//  '<S211>' : 'Drone_basicdynamics/PID_x_pos/Saturation/Enabled'
//  '<S212>' : 'Drone_basicdynamics/PID_x_pos/Saturation Fdbk/Disabled'
//  '<S213>' : 'Drone_basicdynamics/PID_x_pos/Sum/Sum_PID'
//  '<S214>' : 'Drone_basicdynamics/PID_x_pos/Sum Fdbk/Disabled'
//  '<S215>' : 'Drone_basicdynamics/PID_x_pos/Tracking Mode/Disabled'
//  '<S216>' : 'Drone_basicdynamics/PID_x_pos/Tracking Mode Sum/Passthrough'
//  '<S217>' : 'Drone_basicdynamics/PID_x_pos/Tsamp - Integral/TsSignalSpecification'
//  '<S218>' : 'Drone_basicdynamics/PID_x_pos/Tsamp - Ngain/Passthrough'
//  '<S219>' : 'Drone_basicdynamics/PID_x_pos/postSat Signal/Forward_Path'
//  '<S220>' : 'Drone_basicdynamics/PID_x_pos/preInt Signal/Internal PreInt'
//  '<S221>' : 'Drone_basicdynamics/PID_x_pos/preSat Signal/Forward_Path'
//  '<S222>' : 'Drone_basicdynamics/PID_y_pos/Anti-windup'
//  '<S223>' : 'Drone_basicdynamics/PID_y_pos/D Gain'
//  '<S224>' : 'Drone_basicdynamics/PID_y_pos/External Derivative'
//  '<S225>' : 'Drone_basicdynamics/PID_y_pos/Filter'
//  '<S226>' : 'Drone_basicdynamics/PID_y_pos/Filter ICs'
//  '<S227>' : 'Drone_basicdynamics/PID_y_pos/I Gain'
//  '<S228>' : 'Drone_basicdynamics/PID_y_pos/Ideal P Gain'
//  '<S229>' : 'Drone_basicdynamics/PID_y_pos/Ideal P Gain Fdbk'
//  '<S230>' : 'Drone_basicdynamics/PID_y_pos/Integrator'
//  '<S231>' : 'Drone_basicdynamics/PID_y_pos/Integrator ICs'
//  '<S232>' : 'Drone_basicdynamics/PID_y_pos/N Copy'
//  '<S233>' : 'Drone_basicdynamics/PID_y_pos/N Gain'
//  '<S234>' : 'Drone_basicdynamics/PID_y_pos/P Copy'
//  '<S235>' : 'Drone_basicdynamics/PID_y_pos/Parallel P Gain'
//  '<S236>' : 'Drone_basicdynamics/PID_y_pos/Reset Signal'
//  '<S237>' : 'Drone_basicdynamics/PID_y_pos/Saturation'
//  '<S238>' : 'Drone_basicdynamics/PID_y_pos/Saturation Fdbk'
//  '<S239>' : 'Drone_basicdynamics/PID_y_pos/Sum'
//  '<S240>' : 'Drone_basicdynamics/PID_y_pos/Sum Fdbk'
//  '<S241>' : 'Drone_basicdynamics/PID_y_pos/Tracking Mode'
//  '<S242>' : 'Drone_basicdynamics/PID_y_pos/Tracking Mode Sum'
//  '<S243>' : 'Drone_basicdynamics/PID_y_pos/Tsamp - Integral'
//  '<S244>' : 'Drone_basicdynamics/PID_y_pos/Tsamp - Ngain'
//  '<S245>' : 'Drone_basicdynamics/PID_y_pos/postSat Signal'
//  '<S246>' : 'Drone_basicdynamics/PID_y_pos/preInt Signal'
//  '<S247>' : 'Drone_basicdynamics/PID_y_pos/preSat Signal'
//  '<S248>' : 'Drone_basicdynamics/PID_y_pos/Anti-windup/Cont. Clamping Parallel'
//  '<S249>' : 'Drone_basicdynamics/PID_y_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone'
//  '<S250>' : 'Drone_basicdynamics/PID_y_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone/Enabled'
//  '<S251>' : 'Drone_basicdynamics/PID_y_pos/D Gain/Internal Parameters'
//  '<S252>' : 'Drone_basicdynamics/PID_y_pos/External Derivative/Error'
//  '<S253>' : 'Drone_basicdynamics/PID_y_pos/Filter/Cont. Filter'
//  '<S254>' : 'Drone_basicdynamics/PID_y_pos/Filter ICs/Internal IC - Filter'
//  '<S255>' : 'Drone_basicdynamics/PID_y_pos/I Gain/Internal Parameters'
//  '<S256>' : 'Drone_basicdynamics/PID_y_pos/Ideal P Gain/Passthrough'
//  '<S257>' : 'Drone_basicdynamics/PID_y_pos/Ideal P Gain Fdbk/Disabled'
//  '<S258>' : 'Drone_basicdynamics/PID_y_pos/Integrator/Continuous'
//  '<S259>' : 'Drone_basicdynamics/PID_y_pos/Integrator ICs/Internal IC'
//  '<S260>' : 'Drone_basicdynamics/PID_y_pos/N Copy/Disabled'
//  '<S261>' : 'Drone_basicdynamics/PID_y_pos/N Gain/Internal Parameters'
//  '<S262>' : 'Drone_basicdynamics/PID_y_pos/P Copy/Disabled'
//  '<S263>' : 'Drone_basicdynamics/PID_y_pos/Parallel P Gain/Internal Parameters'
//  '<S264>' : 'Drone_basicdynamics/PID_y_pos/Reset Signal/Disabled'
//  '<S265>' : 'Drone_basicdynamics/PID_y_pos/Saturation/Enabled'
//  '<S266>' : 'Drone_basicdynamics/PID_y_pos/Saturation Fdbk/Disabled'
//  '<S267>' : 'Drone_basicdynamics/PID_y_pos/Sum/Sum_PID'
//  '<S268>' : 'Drone_basicdynamics/PID_y_pos/Sum Fdbk/Disabled'
//  '<S269>' : 'Drone_basicdynamics/PID_y_pos/Tracking Mode/Disabled'
//  '<S270>' : 'Drone_basicdynamics/PID_y_pos/Tracking Mode Sum/Passthrough'
//  '<S271>' : 'Drone_basicdynamics/PID_y_pos/Tsamp - Integral/TsSignalSpecification'
//  '<S272>' : 'Drone_basicdynamics/PID_y_pos/Tsamp - Ngain/Passthrough'
//  '<S273>' : 'Drone_basicdynamics/PID_y_pos/postSat Signal/Forward_Path'
//  '<S274>' : 'Drone_basicdynamics/PID_y_pos/preInt Signal/Internal PreInt'
//  '<S275>' : 'Drone_basicdynamics/PID_y_pos/preSat Signal/Forward_Path'
//  '<S276>' : 'Drone_basicdynamics/PID_z_pos/Anti-windup'
//  '<S277>' : 'Drone_basicdynamics/PID_z_pos/D Gain'
//  '<S278>' : 'Drone_basicdynamics/PID_z_pos/External Derivative'
//  '<S279>' : 'Drone_basicdynamics/PID_z_pos/Filter'
//  '<S280>' : 'Drone_basicdynamics/PID_z_pos/Filter ICs'
//  '<S281>' : 'Drone_basicdynamics/PID_z_pos/I Gain'
//  '<S282>' : 'Drone_basicdynamics/PID_z_pos/Ideal P Gain'
//  '<S283>' : 'Drone_basicdynamics/PID_z_pos/Ideal P Gain Fdbk'
//  '<S284>' : 'Drone_basicdynamics/PID_z_pos/Integrator'
//  '<S285>' : 'Drone_basicdynamics/PID_z_pos/Integrator ICs'
//  '<S286>' : 'Drone_basicdynamics/PID_z_pos/N Copy'
//  '<S287>' : 'Drone_basicdynamics/PID_z_pos/N Gain'
//  '<S288>' : 'Drone_basicdynamics/PID_z_pos/P Copy'
//  '<S289>' : 'Drone_basicdynamics/PID_z_pos/Parallel P Gain'
//  '<S290>' : 'Drone_basicdynamics/PID_z_pos/Reset Signal'
//  '<S291>' : 'Drone_basicdynamics/PID_z_pos/Saturation'
//  '<S292>' : 'Drone_basicdynamics/PID_z_pos/Saturation Fdbk'
//  '<S293>' : 'Drone_basicdynamics/PID_z_pos/Sum'
//  '<S294>' : 'Drone_basicdynamics/PID_z_pos/Sum Fdbk'
//  '<S295>' : 'Drone_basicdynamics/PID_z_pos/Tracking Mode'
//  '<S296>' : 'Drone_basicdynamics/PID_z_pos/Tracking Mode Sum'
//  '<S297>' : 'Drone_basicdynamics/PID_z_pos/Tsamp - Integral'
//  '<S298>' : 'Drone_basicdynamics/PID_z_pos/Tsamp - Ngain'
//  '<S299>' : 'Drone_basicdynamics/PID_z_pos/postSat Signal'
//  '<S300>' : 'Drone_basicdynamics/PID_z_pos/preInt Signal'
//  '<S301>' : 'Drone_basicdynamics/PID_z_pos/preSat Signal'
//  '<S302>' : 'Drone_basicdynamics/PID_z_pos/Anti-windup/Cont. Clamping Parallel'
//  '<S303>' : 'Drone_basicdynamics/PID_z_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone'
//  '<S304>' : 'Drone_basicdynamics/PID_z_pos/Anti-windup/Cont. Clamping Parallel/Dead Zone/Enabled'
//  '<S305>' : 'Drone_basicdynamics/PID_z_pos/D Gain/Internal Parameters'
//  '<S306>' : 'Drone_basicdynamics/PID_z_pos/External Derivative/Error'
//  '<S307>' : 'Drone_basicdynamics/PID_z_pos/Filter/Cont. Filter'
//  '<S308>' : 'Drone_basicdynamics/PID_z_pos/Filter ICs/Internal IC - Filter'
//  '<S309>' : 'Drone_basicdynamics/PID_z_pos/I Gain/Internal Parameters'
//  '<S310>' : 'Drone_basicdynamics/PID_z_pos/Ideal P Gain/Passthrough'
//  '<S311>' : 'Drone_basicdynamics/PID_z_pos/Ideal P Gain Fdbk/Disabled'
//  '<S312>' : 'Drone_basicdynamics/PID_z_pos/Integrator/Continuous'
//  '<S313>' : 'Drone_basicdynamics/PID_z_pos/Integrator ICs/Internal IC'
//  '<S314>' : 'Drone_basicdynamics/PID_z_pos/N Copy/Disabled'
//  '<S315>' : 'Drone_basicdynamics/PID_z_pos/N Gain/Internal Parameters'
//  '<S316>' : 'Drone_basicdynamics/PID_z_pos/P Copy/Disabled'
//  '<S317>' : 'Drone_basicdynamics/PID_z_pos/Parallel P Gain/Internal Parameters'
//  '<S318>' : 'Drone_basicdynamics/PID_z_pos/Reset Signal/Disabled'
//  '<S319>' : 'Drone_basicdynamics/PID_z_pos/Saturation/Enabled'
//  '<S320>' : 'Drone_basicdynamics/PID_z_pos/Saturation Fdbk/Disabled'
//  '<S321>' : 'Drone_basicdynamics/PID_z_pos/Sum/Sum_PID'
//  '<S322>' : 'Drone_basicdynamics/PID_z_pos/Sum Fdbk/Disabled'
//  '<S323>' : 'Drone_basicdynamics/PID_z_pos/Tracking Mode/Disabled'
//  '<S324>' : 'Drone_basicdynamics/PID_z_pos/Tracking Mode Sum/Passthrough'
//  '<S325>' : 'Drone_basicdynamics/PID_z_pos/Tsamp - Integral/TsSignalSpecification'
//  '<S326>' : 'Drone_basicdynamics/PID_z_pos/Tsamp - Ngain/Passthrough'
//  '<S327>' : 'Drone_basicdynamics/PID_z_pos/postSat Signal/Forward_Path'
//  '<S328>' : 'Drone_basicdynamics/PID_z_pos/preInt Signal/Internal PreInt'
//  '<S329>' : 'Drone_basicdynamics/PID_z_pos/preSat Signal/Forward_Path'

#endif                                 // DRONE_BASICDYNAMICS_H_

//
// File trailer for generated code.
//
// [EOF]
//
