/*
 * Native simulation of synchronous machine drives with flux-vector control,
 * current-vector control, or observer-based V/Hz control: the translation unit of
 * the shared library of motulator_export.native, with its API for Python (ctypes).
 *
 * The system (System) consists of the simulation (sim.h), the drive model (drive.h)
 * with a synchronous machine, and the control system with the speed reference:
 * VectorControlSystem with FluxVectorController (sm_flux_vector.h) or
 * CurrentVectorController (sm_current_vector.h) and a speed controller, or
 * VHzControlSystem with ObserverBasedVHzController (sm_flux_vector.h). The API
 * functions mirror the constructors of motulator; those of the model are in sim.c
 * and drive.c. The control system is constructed from its parameters when the
 * simulation starts (start), after which sim_run of sim.c runs the simulation.
 */

#include "common.c"
#include "gradnet.c"
#include "sm_parameters.c"
#include "sm_control_loci.c"
#include "sm_flux_vector.c"
#include "sm_current_vector.c"
#include "sim.c"
#include "drive.c"
#include "native.c"

/* Signals logged at each step (the signal groups of ControlSystem.save), see
 * log_fields_width. Both control systems have the references and the feedback
 * signals of flux-vector control. */
#define FVC_FIELDS_REF "ref.T_s ref.tau_M ref.psi_s ref.i_s:c ref.u_s:c ref.u_s_lim:c "
#define FVC_FIELDS FVC_FIELDS_REF "ref.w_M " FVC_FIELDS_REST
/* In torque-control mode, the speed reference is None, which is not logged */
#define FVC_TORQUE_FIELDS FVC_FIELDS_REF "ref.w_M:n " FVC_FIELDS_REST
#define FVC_FIELDS_REST                                                                \
    "ref.d_abc:3 ref.enabled:b fbk.u_dc fbk.i_s:c fbk.u_s:c fbk.u_s_zoh:c "            \
    "fbk.psi_s:c fbk.e_o:c fbk.eps fbk.eps_f fbk.psi_a:c fbk.tau_M fbk.tau_L fbk.w_c " \
    "fbk.w_m fbk.w_M fbk.theta_c fbk.theta_m fbk.psi_f fbk.h fbk.caught:b"

/* Vector control system or V/Hz control system with the speed reference (or the
 * torque reference in torque-control mode) */
typedef struct {
    ControlSystem base;
    int vhz; /* VHzControlSystem (else VectorControlSystem) */
    int cvc; /* VectorControlSystem with CurrentVectorController */
    int torque_mode; /* Torque-control mode of VectorControlSystem (no speed
                      * controller): w_M_ref is the torque reference */
    VectorControlSystem ctrl;
    SMVHzControlSystem vhz_ctrl;
    SMCVCControlSystem cvc_ctrl;
    Signal w_M_ref;
    double t; /* Controller time */
    Signal enable; /* Gate enable (ControlSystem.set_enable) */
    int enabled;   /* Gate enable of the latest step */
} FluxVectorControlSystem;

/* Save the signals of the step (FVC_FIELDS) */
static int fvc_save(FluxVectorControlSystem *self)
{
    const References *ref;
    const ObserverOutputs *fbk;
    if (self->vhz) {
        ref = &self->vhz_ctrl.ref;
        fbk = &self->vhz_ctrl.fbk;
    } else if (self->cvc) {
        ref = &self->cvc_ctrl.ref;
        fbk = &self->cvc_ctrl.fbk;
    } else {
        ref = &self->ctrl.ref;
        fbk = &self->ctrl.fbk;
    }
    double *p = log_append(&self->base.log);
    if (p == NULL) {
        return SIM_ERROR_MEMORY;
    }
    log_put(&p, self->t);
    log_put(&p, ref->T_s);
    log_put(&p, ref->tau_M);
    log_put(&p, ref->psi_s);
    log_put_complex(&p, ref->i_s); /* Zero except in current-vector control */
    log_put_complex(&p, ref->u_s);
    log_put_complex(&p, ref->u_s_lim);
    if (!self->torque_mode) {
        log_put(&p, ref->w_M);
    }
    for (int k = 0; k < 3; k++) {
        log_put(&p, ref->d_abc[k]);
    }
    log_put(&p, self->enabled); /* Gate enable */
    log_put(&p, fbk->u_dc);
    log_put_complex(&p, fbk->i_s);
    log_put_complex(&p, fbk->u_s);
    log_put_complex(&p, fbk->u_s_zoh);
    log_put_complex(&p, fbk->psi_s);
    log_put_complex(&p, fbk->e_o);
    log_put(&p, fbk->eps);
    log_put(&p, fbk->eps_f);
    log_put_complex(&p, fbk->psi_a);
    log_put(&p, fbk->tau_M);
    log_put(&p, fbk->tau_L);
    log_put(&p, fbk->w_c);
    log_put(&p, fbk->w_m);
    log_put(&p, fbk->w_M);
    log_put(&p, fbk->theta_c);
    log_put(&p, fbk->theta_m);
    log_put(&p, fbk->psi_f);
    log_put(&p, fbk->h);
    log_put(&p, fbk->caught);
    return SIM_OK;
}

/* Gate enable at the controller time (ControlSystem.get_enable) */
static int fvc_get_enable(const ControlSystem *base)
{
    const FluxVectorControlSystem *self = (const FluxVectorControlSystem *)base;
    return signal_value(&self->enable, self->t) != 0.0;
}

/* Control step (ControlSystem.run_control_loop with the measurements of
 * VectorControlSystem.get_measurement or VHzControlSystem.get_measurement) */
static int fvc_run(ControlSystem *base, const Model *mdl, double t,
                   const double complex *x, int enabled, double *T_s,
                   double d_abc[3])
{
    FluxVectorControlSystem *self = (FluxVectorControlSystem *)base;
    self->enabled = enabled;
    (void)t;
    const Drive *drive = (const Drive *)mdl;
    Measurements meas;
    meas.i_c_ab = drive_meas_current(drive, x);
    meas.u_dc = model_dc_voltage(mdl, x);
    double w_M_ref = signal_value(&self->w_M_ref, self->t);
    if (!isfinite(w_M_ref)) {
        return SIM_ERROR_SIGNAL;
    }
    if (self->vhz) {
        meas.theta_M = 0.0; /* Not measured */
        sm_vhz_control_system_compute_output(&self->vhz_ctrl, &meas, w_M_ref,
                                             enabled);
    } else if (self->cvc) {
        meas.theta_M = drive_meas_position(drive, x);
        sm_cvc_control_system_compute_output(&self->cvc_ctrl, &meas, w_M_ref,
                                             enabled);
    } else {
        meas.theta_M = drive_meas_position(drive, x);
        vector_control_system_compute_output(&self->ctrl, &meas, w_M_ref, enabled);
    }
    int status = fvc_save(self);
    if (status != SIM_OK) {
        return status;
    }
    const References *ref;
    if (self->vhz) {
        sm_vhz_control_system_update(&self->vhz_ctrl);
        ref = &self->vhz_ctrl.ref;
    } else if (self->cvc) {
        sm_cvc_control_system_update(&self->cvc_ctrl);
        ref = &self->cvc_ctrl.ref;
    } else {
        vector_control_system_update(&self->ctrl);
        ref = &self->ctrl.ref;
    }
    *T_s = ref->T_s;
    self->t = fmod(self->t + *T_s, 1e9); /* Avoid overflow, as ControlSystem.update */
    for (int k = 0; k < 3; k++) {
        d_abc[k] = ref->d_abc[k];
    }
    return SIM_OK;
}

/* System ------------------------------------------------------------------- */

typedef struct {
    Simulation sim; /* First member, see the API of sim.c */
    Drive mdl;
    FluxVectorControlSystem ctrl;
    /* Parameters of the control system, from which it is constructed at the start */
    SynchronousMachinePars est_par;
    FluxVectorControllerCfg cfg;
    PIController speed_ctrl;
    double w_M0; /* Initial speed estimate of the observer */
    SMCurrentVectorControllerCfg cvc_cfg;
    SMVHzControllerCfg vhz_cfg;
    double slew_rate;
    PWM pwm; /* Settings of the PWM */
} System;

/* API for Python (motulator_export.native._sm) ----------------------------- */

System *system_new(void)
{
    System *self = calloc(1, sizeof(System));
    if (self == NULL) {
        return NULL;
    }
    drive_init(&self->mdl);
    modulator_init(&self->mdl.base.modulator, 0, 0.0, 0.0, 1, 0);
    self->sim.mdl = &self->mdl.base;
    self->sim.ctrl = &self->ctrl.base;
    FluxVectorControlSystem *ctrl = &self->ctrl;
    ctrl->base.run = fvc_run;
    ctrl->base.get_enable = fvc_get_enable;
    signal_constant(&ctrl->enable, 1.0);
    ctrl->base.fields = FVC_FIELDS;
    log_init(&ctrl->base.log, log_fields_width(FVC_FIELDS));
    signal_constant(&ctrl->w_M_ref, 0.0);
    pwm_init(&self->pwm, 1.5);
    return self;
}

void system_free(System *self)
{
    if (self != NULL) {
        simulation_free(&self->sim);
        log_free(&self->ctrl.base.log);
        free(self);
    }
}

/* Machine model of the control system: SynchronousMachinePars */
void set_control_machine(System *self, double n_p, double R_s, double L_d, double L_q,
                         double psi_f)
{
    self->est_par = synchronous_machine_pars(n_p, R_s, L_d, L_q, psi_f);
}

/* GradNet flux map of the control system, set by gradnet_set */
GradNet *control_flux_map(System *self)
{
    return &self->est_par.flux_map;
}

/* Machine model of the control system: SaturatedSynchronousMachinePars with the flux
 * map (control_flux_map) */
void set_control_machine_flux_map(System *self, double n_p, double R_s)
{
    GradNet flux_map = self->est_par.flux_map;
    self->est_par = saturated_synchronous_machine_pars(n_p, R_s, &flux_map);
}

/* FluxVectorControllerCfg, NAN for None, in the order of CFG_FIELDS of
 * plecs/_sm_control.py; the observer gain is k_o0 + k_o1*abs(w_m) */
void set_flux_vector_controller(System *self, double i_s_max, double alpha_tau,
                                double alpha_psi, double alpha_i, double alpha_o,
                                double k_o0, double k_o1, double c_q, double psi_s_min,
                                double psi_s_max, double k_u, double k_mtpv, double J,
                                int sensorless, double T_s)
{
    FluxVectorControllerCfg *cfg = &self->cfg;
    *cfg = flux_vector_controller_cfg(i_s_max);
    cfg->alpha_tau = alpha_tau;
    cfg->alpha_psi = alpha_psi;
    cfg->alpha_i = alpha_i;
    cfg->alpha_o = alpha_o;
    cfg->k_o[0] = k_o0;
    cfg->k_o[1] = k_o1;
    cfg->c_q = c_q;
    cfg->psi_s_min = psi_s_min;
    cfg->psi_s_max = psi_s_max;
    cfg->k_u = k_u;
    cfg->k_mtpv = k_mtpv;
    cfg->J = J;
    cfg->T_s = T_s;
    cfg->sensorless = sensorless;
    self->ctrl.vhz = 0;
    self->ctrl.cvc = 0;
}

/* CurrentVectorControllerCfg (of synchronous machines), NAN for None, in the order
 * of CFG_FIELDS of plecs/_sm_cvc_control.py; the observer gain is k_o0 +
 * k_o1*abs(w_m) */
void set_current_vector_controller(System *self, double i_s_max, double alpha_c,
                                   double alpha_i, double alpha_o, double alpha_ref,
                                   double k_o0, double k_o1, double c_q,
                                   double psi_s_min, double psi_s_max, double k_u,
                                   double k_mtpv, double J, int sensorless, double T_s,
                                   int discrete)
{
    SMCurrentVectorControllerCfg *cfg = &self->cvc_cfg;
    *cfg = sm_current_vector_controller_cfg(i_s_max);
    cfg->alpha_c = alpha_c;
    cfg->alpha_i = alpha_i;
    cfg->alpha_o = alpha_o;
    cfg->alpha_ref = alpha_ref;
    cfg->k_o[0] = k_o0;
    cfg->k_o[1] = k_o1;
    cfg->c_q = c_q;
    cfg->psi_s_min = psi_s_min;
    cfg->psi_s_max = psi_s_max;
    cfg->k_u = k_u;
    cfg->k_mtpv = k_mtpv;
    cfg->J = J;
    cfg->T_s = T_s;
    cfg->sensorless = sensorless;
    cfg->discrete = discrete;
    self->ctrl.vhz = 0;
    self->ctrl.cvc = 1;
}

/* Initial speed estimate of the observer of the vector controller
 * (SpeedFluxObserver.w_M) */
void set_observer_speed(System *self, double w_M)
{
    self->w_M0 = w_M;
}

/* Speed controller (PIController, e.g., SpeedController) by its gains */
void set_speed_controller(System *self, double k_p, double k_t, double alpha_i,
                          double u_max)
{
    pi_init(&self->speed_ctrl, k_p, k_t, alpha_i, u_max);
}

/* ObserverBasedVHzControllerCfg in VHzControlSystem with the slew rate (mechanical
 * rad/s^2), NAN for None, in the order of CFG_FIELDS of plecs/_sm_vhz_control.py;
 * the observer gain is k_o0 + k_o1*abs(w_m) */
void set_vhz_controller(System *self, double i_s_max, double alpha_psi,
                        double alpha_tau, double alpha_f, double alpha_o, double k_o0,
                        double k_o1, double k_u, double k_mtpv, double psi_s_min,
                        double psi_s_max, double T_s, double slew_rate)
{
    SMVHzControllerCfg *cfg = &self->vhz_cfg;
    *cfg = sm_vhz_controller_cfg(i_s_max);
    cfg->alpha_psi = alpha_psi;
    cfg->alpha_tau = alpha_tau;
    cfg->alpha_f = alpha_f;
    cfg->alpha_o = alpha_o;
    cfg->k_o[0] = k_o0;
    cfg->k_o[1] = k_o1;
    cfg->k_u = k_u;
    cfg->k_mtpv = k_mtpv;
    cfg->psi_s_min = psi_s_min;
    cfg->psi_s_max = psi_s_max;
    cfg->T_s = T_s;
    self->slew_rate = slew_rate;
    self->ctrl.vhz = 1;
    self->ctrl.cvc = 0;
}

/* PWM of the control system, see native_pwm_settings */
void set_pwm(System *self, int mme, double t_d, double u_th, double i_0,
             int feedforward, double d_min, int single_update)
{
    native_pwm_settings(&self->pwm, mme, t_d, u_th, i_0, feedforward, d_min,
                        single_update);
}

/* Speed reference, or the torque reference in torque-control mode, set by
 * signal_steps or signal_function */
Signal *speed_reference(System *self)
{
    return &self->ctrl.w_M_ref;
}

/* Torque-control mode of VectorControlSystem (speed_ctrl = None): the reference of
 * speed_reference is the torque reference */
void set_torque_control(System *self)
{
    FluxVectorControlSystem *ctrl = &self->ctrl;
    ctrl->torque_mode = 1;
    ctrl->base.fields = FVC_TORQUE_FIELDS;
    log_free(&ctrl->base.log);
    log_init(&ctrl->base.log, log_fields_width(FVC_TORQUE_FIELDS));
}

/* Gate enable of the control system (ControlSystem.set_enable), set by signal_steps
 * or signal_function */
Signal *enable_signal(System *self)
{
    return &self->ctrl.enable;
}

/* Construct the control system and start the simulation at the time t0 with the
 * states x0 (real and imaginary parts) of the model, the first sampling instant
 * t_start, and the controller time t_ctrl */
void start(System *self, double t0, const double *x0, double t_start, double t_ctrl,
           double max_step, double rtol, double atol)
{
    FluxVectorControlSystem *ctrl = &self->ctrl;
    if (ctrl->vhz) {
        sm_vhz_control_system_init(&ctrl->vhz_ctrl, self->est_par, &self->vhz_cfg,
                                   self->slew_rate);
        native_pwm_copy_settings(&ctrl->vhz_ctrl.pwm, &self->pwm);
    } else if (ctrl->cvc) {
        sm_cvc_control_system_init(&ctrl->cvc_ctrl, self->est_par, &self->cvc_cfg,
                                   self->speed_ctrl);
        ctrl->cvc_ctrl.torque_mode = ctrl->torque_mode;
        ctrl->cvc_ctrl.vector_ctrl.observer.speed_observer.w_M = self->w_M0;
        native_pwm_copy_settings(&ctrl->cvc_ctrl.pwm, &self->pwm);
    } else {
        vector_control_system_init(&ctrl->ctrl, self->est_par, &self->cfg,
                                   self->speed_ctrl);
        ctrl->ctrl.torque_mode = ctrl->torque_mode;
        ctrl->ctrl.vector_ctrl.observer.speed_observer.w_M = self->w_M0;
        native_pwm_copy_settings(&ctrl->ctrl.pwm, &self->pwm);
    }
    ctrl->t = t_ctrl;

    double complex x[SIM_MAX_STATES];
    for (int i = 0; i < self->mdl.base.n; i++) {
        x[i] = complex_from(x0[2 * i], x0[2 * i + 1]);
    }
    SolverCfg cfg = {max_step, rtol, atol};
    simulation_init(&self->sim, &self->mdl.base, &ctrl->base, &cfg, t0, x, t_start);
}
