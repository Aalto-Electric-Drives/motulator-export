/*
 * Current-vector control of induction machine drives, ported from motulator.
 *
 * Python counterparts:
 *   motulator/drive/utils/_parameters.py          InductionMachinePars,
 *                                                 InductionMachineInvGammaPars,
 *                                                 inv_gamma_pars
 *   motulator/drive/control/_im_observers.py      FluxObserver, SpeedFluxObserver,
 *                                                 create_speed_flux_observer
 *   motulator/drive/control/_im_current_vector.py CurrentReferenceGenerator,
 *                                                 CurrentVectorController
 *   motulator/drive/control/_base.py              DriveControlSystem,
 *                                                 VectorControlSystem
 *   motulator/drive/control/_common.py            SpeedController, SpeedObserver
 *   motulator/common/control/_controllers.py      ComplexPIController,
 *                                                 DiscreteComplexController
 *
 * The machine model parameters are the constant Γ-model parameters with a resistive
 * cage, and the default observer gains k_o of motulator are used. The control loop
 * follows motulator: the output function is free of side effects (apart from
 * workspace variables) and all states are updated in the update function, in the
 * same order as in motulator.
 */

#ifndef MOTULATOR_IM_CURRENT_VECTOR_H
#define MOTULATOR_IM_CURRENT_VECTOR_H

#include "common.h"

/* Constant Γ-model parameters (InductionMachinePars, gamma_pars of the control
 * systems) */
typedef struct {
    double n_p;
    double R_s;
    double R_r;
    double L_ell;
    double L_s;
} InductionMachinePars;

/* Inverse-Γ model parameters at the operating point (inv_gamma_pars), constant for
 * constant Γ-model parameters */
typedef struct {
    double n_p;
    double R_s;
    double R_R;
    double L_sgm;
    double L_M;
} InductionMachineInvGammaPars;

/* Stator flux linkage as a function of the stator current and the rotor flux
 * (InductionMachinePars.psi_s) */
static double complex im_psi_s(const InductionMachinePars *par, double complex i_s,
                               double complex psi_r);
/* Rotor flux linkage as a function of the stator current and the stator flux
 * (InductionMachinePars.psi_r) */
static double complex im_psi_r(const InductionMachinePars *par, double complex i_s,
                               double complex psi_s);
/* Inverse-Γ model parameters at the operating point (inv_gamma_pars) */
static InductionMachineInvGammaPars im_inv_gamma_pars(const InductionMachinePars *par);

/* Feedback signals for the control system (ObserverOutputs) */
typedef struct {
    double u_dc;          /* DC-bus voltage */
    double complex i_s;   /* Stator current */
    double complex u_s;   /* Stator voltage (previous and ongoing periods), set by
                           * the control system for the control laws */
    double complex u_s_zoh; /* Stator voltage (ongoing period) */
    double complex psi_s; /* Stator flux estimate */
    double complex psi_r; /* Rotor flux estimate of the Γ model */
    double tau_M;         /* Electromagnetic torque estimate */
    double tau_L;         /* Load torque estimate */
    double w_c;           /* Angular speed of the coordinate system */
    double w_s;           /* Stator angular frequency, w_s = w_m + w_r */
    double w_r;           /* Slip angular frequency estimate */
    double w_m;           /* Electrical angular rotor speed estimate */
    double w_M;           /* Mechanical angular rotor speed estimate */
    double theta_c;       /* Coordinate system angle */
    double complex e_o;   /* Estimation error of the rotor flux rate */
    double eps;           /* Rotor speed error signal */
    double h;             /* Weight of the external speed error signal */
    double R_s;           /* Stator resistance estimate */
} IMObserverOutputs;

/* Reduced-order flux observer in synchronous coordinates (FluxObserver) */
typedef struct {
    InductionMachinePars par;
    int sensorless; /* Selects the default observer gain k_o(w_m, alpha) */
    /* States */
    double complex psi_s;
    double theta_c;
    /* Other memory variables */
    double T_s_old;
    double complex psi_r_pred; /* Rotor flux predicted by the current model */
    int u_s_known;             /* Voltage known over the previous sampling period */
    /* Workspace variables for the update function */
    int u_s_known_next;  /* Voltage known over the ongoing sampling period */
    double complex i_r;  /* Corrected rotor current */
} IMFluxObserver;

typedef struct {
    SpeedObserver speed_observer;
    IMFluxObserver flux_observer;
} IMSpeedFluxObserver;

/* Current reference generator with field weakening (CurrentReferenceGenerator),
 * with the inverse-Γ parameters at the operating point */
typedef struct {
    InductionMachineInvGammaPars op_par;
    double i_s_max;
    double k_u;
    double i_sd_nom;
    double k_fw;
    double i_sd_ref; /* Integral state */
} IMCurrentReferenceGenerator;

/* Current-vector controller configuration (CurrentVectorControllerCfg). As in
 * motulator, the optional parameters default to None, represented here by NAN. The
 * observer gain k_o is the default of motulator. */
typedef struct {
    double psi_s_nom;
    double i_s_max;
    double alpha_c;
    double alpha_i;
    double alpha_o;
    double w_s_nom;
    double k_u;
    double k_fw;
    double J;
    int sensorless;
    double T_s;
    int discrete;
} IMCurrentVectorControllerCfg;

/* Current controller (current_ctrl of CurrentVectorController): the currents are
 * mapped at the rotor flux estimate to the stator flux linkages relative to that at
 * zero current, which are controlled by the 2DOF PI controller (ComplexPIController)
 * or, if discrete is nonzero, by the direct discrete-time controller
 * (DiscreteComplexController) */
typedef struct {
    InductionMachinePars par;
    int discrete;
    ComplexPIController pi;
    DiscreteComplexController dc;
} IMCurrentController;

static void im_current_ctrl_init(IMCurrentController *self,
                                 const InductionMachinePars *par, double alpha_c,
                                 double alpha_i, int discrete, double T_s);
static double complex im_current_ctrl_compute_output(IMCurrentController *self,
                                                     double complex i_ref,
                                                     const IMObserverOutputs *fbk);
static void im_current_ctrl_update(IMCurrentController *self, double T_s,
                                   double complex u, double w_c);

typedef struct {
    double T_s;
    int sensorless;
    IMCurrentReferenceGenerator reference_gen;
    IMCurrentController current_ctrl;
    IMSpeedFluxObserver observer;
} IMCurrentVectorController;

/* Reference signals */
typedef struct {
    double T_s;
    double d_abc[3];
    double w_M;
    double tau_M;
    double complex i_s;
    double complex u_s;
    double complex u_s_lim; /* Limited voltage reference (PWM.limited_voltage),
                             * excluding the compensation and the angle advance */
    int enabled;            /* Gate enable */
} IMReferences;

/* Measured signals */
typedef struct {
    double complex i_c_ab; /* Converter current in stationary coordinates */
    double u_dc;
    double w_M; /* Mechanical rotor speed, used only in the sensored mode */
} IMMeasurements;

/* Vector control system (VectorControlSystem), with the gate enable and the standby
 * as in sm_flux_vector.h. The observer does not catch the machine, since the rotor
 * flux has decayed. */
typedef struct {
    PWM pwm;
    double k_comp; /* Angle-advance factor of the voltage reference (k_comp) */
    IMCurrentVectorController vector_ctrl;
    PIController speed_ctrl;
    int torque_mode; /* Torque-control mode (speed_ctrl = None): the external
                      * reference is the torque reference */
    /* Workspace variables passed from the output to the update function */
    int enabled; /* Gate enable */
    IMObserverOutputs fbk;
    IMReferences ref;
    int release_step; /* First sampling instant after the release */
} IMVectorControlSystem;

static IMCurrentVectorControllerCfg im_current_vector_controller_cfg(double psi_s_nom,
                                                                     double i_s_max);

static void im_vector_control_system_init(IMVectorControlSystem *self,
                                          InductionMachinePars par,
                                          const IMCurrentVectorControllerCfg *cfg,
                                          PIController speed_ctrl);
/* Output of the control loop with the external reference (the speed reference,
 * or the torque reference in torque-control mode) and the gate enable at the
 * sampling instant */
static void im_vector_control_system_compute_output(IMVectorControlSystem *self,
                                                    const IMMeasurements *meas,
                                                    double ext_ref, int enabled);
static void im_vector_control_system_update(IMVectorControlSystem *self);

/* Signal vectors of the modular control system (see sm_flux_vector.h): the
 * measurements (meas), the feedback signals (fbk) without u_dc and tau_L, and the
 * references (ref) tau_M, i_s, and u_s */
#define MEAS_i_c_ab 0
#define MEAS_u_dc 2
#define MEAS_w_M 3
#define MEAS_WIDTH 4

#define FBK_i_s 0
#define FBK_u_s 2
#define FBK_u_s_zoh 4
#define FBK_psi_s 6
#define FBK_psi_r 8
#define FBK_tau_M 10
#define FBK_w_c 11
#define FBK_w_s 12
#define FBK_w_r 13
#define FBK_w_m 14
#define FBK_w_M 15
#define FBK_theta_c 16
#define FBK_e_o 17
#define FBK_eps 19
#define FBK_h 20
#define FBK_R_s 21
#define FBK_WIDTH 22

#define REF_tau_M 0
#define REF_i_s 1
#define REF_u_s 3
#define REF_WIDTH 5

static void im_measurements_pack(const IMMeasurements *meas, double y[MEAS_WIDTH]);
static void im_measurements_unpack(const double u[MEAS_WIDTH], IMMeasurements *meas);
static void im_observer_outputs_pack(const IMObserverOutputs *fbk, double y[FBK_WIDTH]);
/* The fields u_dc and tau_L are zero */
static void im_observer_outputs_unpack(const double u[FBK_WIDTH],
                                       IMObserverOutputs *fbk);
/* The fields tau_M, i_s, and u_s, the others are zero */
static void im_references_unpack(const double u[REF_WIDTH], IMReferences *ref);

#endif
