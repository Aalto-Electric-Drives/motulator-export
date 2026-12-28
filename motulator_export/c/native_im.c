/*
 * Native simulation of induction machine drives with current-vector control,
 * flux-vector control, or observer-based or open-loop V/Hz control: the translation
 * unit of the shared library of motulator_export.native, with its API for Python
 * (ctypes).
 *
 * The system (System) consists of the simulation (sim.h), the drive model (drive.h)
 * with an induction machine, and the control system with the speed reference:
 * VectorControlSystem with CurrentVectorController (im_current_vector.h) or
 * FluxVectorController (im_flux_vector.h) and a speed controller, or
 * VHzControlSystem with ObserverBasedVHzController (im_flux_vector.h) or
 * OpenLoopVHzController (im_open_loop_vhz.h). The API functions mirror the
 * constructors of motulator, and those of the model are in sim.c and drive.c. The
 * control system is constructed from its parameters when the simulation starts
 * (start), after which sim_run of sim.c runs the simulation.
 */

#include "common.c"
#include "gradnet.c"
#include "im_current_vector.c"
#include "im_flux_vector.c"
#include "im_open_loop_vhz.c"
#include "sim.c"
#include "drive.c"
#include "native.c"

/* Signals logged at each step (the signal groups of ControlSystem.save), see
 * log_fields_width. The control systems have the feedback signals of the flux
 * observer, except open-loop V/Hz control. */
#define IM_FIELDS_REF                                                                  \
    "ref.T_s ref.tau_M ref.psi_s ref.i_s:c ref.u_s:c ref.u_s_lim:c ref.w_M "           \
    "ref.d_abc:3 ref.enabled:b "
#define IM_FIELDS                                                                      \
    IM_FIELDS_REF "fbk.u_dc fbk.i_s:c fbk.u_s:c fbk.u_s_zoh:c fbk.psi_s:c "            \
                  "fbk.psi_r:c fbk.tau_M fbk.tau_L fbk.w_c fbk.w_s fbk.w_r fbk.w_m "   \
                  "fbk.w_M fbk.theta_c fbk.e_o:c fbk.eps fbk.h fbk.R_s"
#define OLVHZ_FIELDS                                                                   \
    IM_FIELDS_REF "fbk.u_dc fbk.i_s:c fbk.u_s:c fbk.u_s_zoh:c fbk.w_M fbk.w_s "        \
                  "fbk.w_c fbk.theta_c"

/* Vector control system or V/Hz control system with the speed reference (or the
 * torque reference in torque-control mode) */
typedef struct {
    ControlSystem base;
    int vhz;       /* VHzControlSystem (else VectorControlSystem) */
    int open_loop; /* OpenLoopVHzController (else ObserverBasedVHzController) */
    int fvc; /* Flux-vector control (else current-vector control) */
    int torque_mode; /* Torque-control mode of VectorControlSystem (no speed
                      * controller): w_M_ref is the torque reference */
    IMVectorControlSystem cvc;
    IMFVCControlSystem fvc_ctrl;
    IMVHzControlSystem vhz_ctrl;
    IMOpenLoopVHzControlSystem olvhz_ctrl;
    Signal w_M_ref;
    double t; /* Controller time */
    Signal enable; /* Gate enable (ControlSystem.set_enable) */
    int enabled;   /* Gate enable of the latest step */
} IMControlSystem;

/* Save the signals of the step (IM_FIELDS) */
static int im_save(IMControlSystem *self)
{
    const IMObserverOutputs *fbk;
    double T_s, tau_M, psi_s, w_M;
    const double *d_abc;
    double complex i_s, u_s, u_s_lim;
    if (self->vhz || self->fvc) {
        /* The references of V/Hz control, also of flux-vector control */
        const IMVHzReferences *ref = self->vhz ? &self->vhz_ctrl.ref : &self->fvc_ctrl.ref;
        fbk = self->vhz ? &self->vhz_ctrl.fbk : &self->fvc_ctrl.fbk;
        T_s = ref->T_s;
        tau_M = ref->tau_M;
        psi_s = ref->psi_s;
        i_s = complex_from(NAN, NAN); /* Current reference, not used */
        u_s = ref->u_s;
        w_M = ref->w_M;
        d_abc = ref->d_abc;
        u_s_lim = ref->u_s_lim;
    } else {
        const IMVectorControlSystem *ctrl = &self->cvc;
        const IMReferences *ref = &ctrl->ref;
        fbk = &ctrl->fbk;
        T_s = ref->T_s;
        tau_M = ref->tau_M;
        psi_s = NAN; /* Flux reference, not used */
        i_s = ref->i_s;
        u_s = ref->u_s;
        w_M = ref->w_M;
        d_abc = ref->d_abc;
        u_s_lim = ref->u_s_lim;
    }
    double *p = log_append(&self->base.log);
    if (p == NULL) {
        return SIM_ERROR_MEMORY;
    }
    log_put(&p, self->t);
    log_put(&p, T_s);
    log_put(&p, tau_M);
    log_put(&p, psi_s);
    log_put_complex(&p, i_s);
    log_put_complex(&p, u_s);
    log_put_complex(&p, u_s_lim);
    log_put(&p, w_M);
    for (int k = 0; k < 3; k++) {
        log_put(&p, d_abc[k]);
    }
    log_put(&p, self->enabled); /* Gate enable */
    log_put(&p, fbk->u_dc);
    log_put_complex(&p, fbk->i_s);
    log_put_complex(&p, fbk->u_s);
    log_put_complex(&p, fbk->u_s_zoh);
    log_put_complex(&p, fbk->psi_s);
    log_put_complex(&p, fbk->psi_r);
    log_put(&p, fbk->tau_M);
    log_put(&p, fbk->tau_L);
    log_put(&p, fbk->w_c);
    log_put(&p, fbk->w_s);
    log_put(&p, fbk->w_r);
    log_put(&p, fbk->w_m);
    log_put(&p, fbk->w_M);
    log_put(&p, fbk->theta_c);
    log_put_complex(&p, fbk->e_o);
    log_put(&p, fbk->eps);
    log_put(&p, fbk->h);
    log_put(&p, fbk->R_s);
    return SIM_OK;
}

/* Save the signals of the step of open-loop V/Hz control (OLVHZ_FIELDS) */
static int im_save_open_loop(IMControlSystem *self)
{
    const IMOpenLoopVHzReferences *ref = &self->olvhz_ctrl.ref;
    const IMOpenLoopVHzFeedbacks *fbk = &self->olvhz_ctrl.fbk;
    double *p = log_append(&self->base.log);
    if (p == NULL) {
        return SIM_ERROR_MEMORY;
    }
    log_put(&p, self->t);
    log_put(&p, ref->T_s);
    log_put(&p, NAN); /* Torque reference, not used */
    log_put(&p, NAN); /* Flux reference, not used */
    log_put_complex(&p, complex_from(NAN, NAN)); /* Current reference, not used */
    log_put_complex(&p, ref->u_s);
    log_put_complex(&p, ref->u_s_lim);
    log_put(&p, ref->w_M);
    for (int k = 0; k < 3; k++) {
        log_put(&p, ref->d_abc[k]);
    }
    log_put(&p, self->enabled); /* Gate enable */
    log_put(&p, fbk->u_dc);
    log_put_complex(&p, fbk->i_s);
    log_put_complex(&p, fbk->u_s);
    log_put_complex(&p, fbk->u_s_zoh);
    log_put(&p, fbk->w_M);
    log_put(&p, fbk->w_s);
    log_put(&p, fbk->w_c);
    log_put(&p, fbk->theta_c);
    return SIM_OK;
}

/* Gate enable at the controller time (ControlSystem.get_enable) */
static int im_get_enable(const ControlSystem *base)
{
    const IMControlSystem *self = (const IMControlSystem *)base;
    return signal_value(&self->enable, self->t) != 0.0;
}

/* Control step (ControlSystem.run_control_loop with the measurements of
 * VectorControlSystem.get_measurement or VHzControlSystem.get_measurement) */
static int im_run(ControlSystem *base, const Model *mdl, double t,
                  const double complex *x, int enabled, double *T_s,
                  double d_abc[3])
{
    IMControlSystem *self = (IMControlSystem *)base;
    self->enabled = enabled;
    const Drive *drive = (const Drive *)mdl;
    double w_M_ref = signal_value(&self->w_M_ref, self->t);
    if (!isfinite(w_M_ref)) {
        return SIM_ERROR_SIGNAL;
    }
    double complex i_c_ab = drive_meas_current(drive, x);
    double u_dc = model_dc_voltage(mdl, x);
    if (self->open_loop) {
        IMOpenLoopVHzMeasurements meas = {i_c_ab, u_dc};
        im_open_loop_vhz_control_system_compute_output(&self->olvhz_ctrl, &meas,
                                                       w_M_ref, enabled);
    } else if (self->vhz) {
        IMVHzMeasurements meas = {i_c_ab, u_dc};
        im_vhz_control_system_compute_output(&self->vhz_ctrl, &meas, w_M_ref, enabled);
    } else {
        /* The measured speed is used only in the sensored mode */
        IMMeasurements meas = {i_c_ab, u_dc, drive_meas_speed(drive, t, x)};
        if (self->fvc) {
            im_fvc_control_system_compute_output(&self->fvc_ctrl, &meas, w_M_ref,
                                                 enabled);
        } else {
            im_vector_control_system_compute_output(&self->cvc, &meas, w_M_ref,
                                                    enabled);
        }
    }
    int status = self->open_loop ? im_save_open_loop(self) : im_save(self);
    if (status != SIM_OK) {
        return status;
    }
    const double *d;
    if (self->open_loop) {
        im_open_loop_vhz_control_system_update(&self->olvhz_ctrl);
        *T_s = self->olvhz_ctrl.ref.T_s;
        d = self->olvhz_ctrl.ref.d_abc;
    } else if (self->vhz) {
        im_vhz_control_system_update(&self->vhz_ctrl);
        *T_s = self->vhz_ctrl.ref.T_s;
        d = self->vhz_ctrl.ref.d_abc;
    } else if (self->fvc) {
        im_fvc_control_system_update(&self->fvc_ctrl);
        *T_s = self->fvc_ctrl.ref.T_s;
        d = self->fvc_ctrl.ref.d_abc;
    } else {
        im_vector_control_system_update(&self->cvc);
        *T_s = self->cvc.ref.T_s;
        d = self->cvc.ref.d_abc;
    }
    self->t += *T_s;
    for (int k = 0; k < 3; k++) {
        d_abc[k] = d[k];
    }
    return SIM_OK;
}

/* System ------------------------------------------------------------------- */

typedef struct {
    Simulation sim; /* First member, see the API of sim.c */
    Drive mdl;
    IMControlSystem ctrl;
    /* Parameters of the control system, from which it is constructed at the start */
    InductionMachinePars par;
    IMCurrentVectorControllerCfg cvc_cfg;
    IMFluxVectorControllerCfg fvc_cfg;
    PIController speed_ctrl;
    double w_M0; /* Initial speed estimate of the observer */
    IMVHzControllerCfg vhz_cfg;
    IMOpenLoopVHzController olvhz_ctrl;
    double slew_rate;
    PWM pwm; /* PWM of the control system */
} System;

/* API for Python (motulator_export.native._im) ----------------------------- */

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
    IMControlSystem *ctrl = &self->ctrl;
    ctrl->base.run = im_run;
    ctrl->base.get_enable = im_get_enable;
    signal_constant(&ctrl->enable, 1.0);
    ctrl->base.fields = IM_FIELDS;
    log_init(&ctrl->base.log, log_fields_width(IM_FIELDS));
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

/* Machine model of the control system: InductionMachinePars */
void set_control_machine(System *self, double n_p, double R_s, double R_r,
                         double L_ell, double L_s)
{
    InductionMachinePars par = {n_p, R_s, R_r, L_ell, L_s};
    self->par = par;
}

/* CurrentVectorController by the arguments of its parts (CurrentReferenceGenerator,
 * CurrentController, or DiscreteCurrentController if discrete is nonzero, and
 * SpeedFluxObserver with the initial speed estimate w_M), NAN for None */
void set_current_vector_controller(System *self, double psi_s_nom, double i_s_max,
                                   double w_s_nom, double k_u, double k_fw,
                                   double alpha_c, double alpha_i, int discrete,
                                   int sensorless, double alpha_o, double J, double w_M,
                                   double T_s)
{
    IMCurrentVectorControllerCfg *cfg = &self->cvc_cfg;
    cfg->psi_s_nom = psi_s_nom;
    cfg->i_s_max = i_s_max;
    cfg->w_s_nom = w_s_nom;
    cfg->k_u = k_u;
    cfg->k_fw = k_fw;
    cfg->alpha_c = alpha_c;
    cfg->alpha_i = alpha_i;
    cfg->discrete = discrete;
    cfg->sensorless = sensorless;
    cfg->alpha_o = alpha_o;
    cfg->J = J;
    cfg->T_s = T_s;
    self->w_M0 = w_M;
    self->ctrl.vhz = 0;
    self->ctrl.fvc = 0;
}

/* FluxVectorController by the arguments of its parts (FluxReferenceGenerator,
 * FluxTorqueController, and SpeedFluxObserver as above), NAN for None */
void set_flux_vector_controller(System *self, double psi_s_nom, double i_s_max,
                                double tau_M_max, double k_u, double k_b,
                                double alpha_tau, double alpha_psi, double alpha_i,
                                int sensorless, double alpha_o, double J, double w_M,
                                double T_s)
{
    IMFluxVectorControllerCfg *cfg = &self->fvc_cfg;
    cfg->psi_s_nom = psi_s_nom;
    cfg->i_s_max = i_s_max;
    cfg->tau_M_max = tau_M_max;
    cfg->k_u = k_u;
    cfg->k_b = k_b;
    cfg->alpha_tau = alpha_tau;
    cfg->alpha_psi = alpha_psi;
    cfg->alpha_i = alpha_i;
    cfg->sensorless = sensorless;
    cfg->alpha_o = alpha_o;
    cfg->J = J;
    cfg->T_s = T_s;
    self->w_M0 = w_M;
    self->ctrl.vhz = 0;
    self->ctrl.fvc = 1;
}

/* Speed controller (PIController, e.g., SpeedController) by its gains */
void set_speed_controller(System *self, double k_p, double k_t, double alpha_i,
                          double u_max)
{
    pi_init(&self->speed_ctrl, k_p, k_t, alpha_i, u_max);
}

/* ObserverBasedVHzController by the arguments of its reference generator and its own
 * arguments, and the slew rate (mechanical rad/s^2) of VHzControlSystem */
void set_vhz_controller(System *self, double psi_s_nom, double i_s_max,
                        double tau_M_max, double k_u, double k_b, double alpha_tau,
                        double alpha_psi, double alpha_f, double T_s, double slew_rate)
{
    IMVHzControllerCfg *cfg = &self->vhz_cfg;
    cfg->psi_s_nom = psi_s_nom;
    cfg->i_s_max = i_s_max;
    cfg->tau_M_max = tau_M_max;
    cfg->k_u = k_u;
    cfg->k_b = k_b;
    cfg->alpha_tau = alpha_tau;
    cfg->alpha_psi = alpha_psi;
    cfg->alpha_f = alpha_f;
    cfg->T_s = T_s;
    self->slew_rate = slew_rate;
    self->ctrl.vhz = 1;
    self->ctrl.fvc = 0;
}

/* OpenLoopVHzController with the V/Hz curve u_0 + k*w_s (real and imaginary parts
 * of u_0 and k) in VHzControlSystem with the slew rate (mechanical rad/s^2) of the
 * speed reference */
void set_open_loop_vhz_controller(System *self, double n_p, double u_0_re,
                                  double u_0_im, double k_re, double k_im, double T_s,
                                  double slew_rate)
{
    im_open_loop_vhz_ctrl_init(&self->olvhz_ctrl, n_p, complex_from(u_0_re, u_0_im),
                               complex_from(k_re, k_im), T_s);
    self->slew_rate = slew_rate;
    IMControlSystem *ctrl = &self->ctrl;
    ctrl->vhz = 1;
    ctrl->open_loop = 1;
    ctrl->fvc = 0;
    ctrl->base.fields = OLVHZ_FIELDS;
    log_free(&ctrl->base.log);
    log_init(&ctrl->base.log, log_fields_width(OLVHZ_FIELDS));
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
    self->ctrl.torque_mode = 1;
}

/* Gate enable of the control system (ControlSystem.set_enable), set by signal_steps
 * or signal_function */
Signal *enable_signal(System *self)
{
    return &self->ctrl.enable;
}

/* Construct the control system and start the simulation at the time t0 with the
 * states x0 (real and imaginary parts) of the model and the first sampling instant
 * t_start */
void start(System *self, double t0, const double *x0, double t_start, double max_step,
           double rtol, double atol)
{
    IMControlSystem *ctrl = &self->ctrl;
    if (ctrl->open_loop) {
        im_open_loop_vhz_control_system_init(&ctrl->olvhz_ctrl, &self->olvhz_ctrl,
                                             self->slew_rate);
        ctrl->olvhz_ctrl.pwm = self->pwm;
    } else if (ctrl->vhz) {
        im_vhz_control_system_init(&ctrl->vhz_ctrl, self->par, &self->vhz_cfg,
                                   self->slew_rate);
        ctrl->vhz_ctrl.pwm = self->pwm;
    } else if (ctrl->fvc) {
        im_fvc_control_system_init(&ctrl->fvc_ctrl, self->par, &self->fvc_cfg,
                                   self->speed_ctrl);
        ctrl->fvc_ctrl.torque_mode = ctrl->torque_mode;
        ctrl->fvc_ctrl.vector_ctrl.observer.speed_observer.w_M = self->w_M0;
        ctrl->fvc_ctrl.pwm = self->pwm;
    } else {
        im_vector_control_system_init(&ctrl->cvc, self->par, &self->cvc_cfg,
                                      self->speed_ctrl);
        ctrl->cvc.torque_mode = ctrl->torque_mode;
        ctrl->cvc.vector_ctrl.observer.speed_observer.w_M = self->w_M0;
        ctrl->cvc.pwm = self->pwm;
    }
    ctrl->t = t_start;

    double complex x[SIM_MAX_STATES];
    for (int i = 0; i < self->mdl.base.n; i++) {
        x[i] = complex_from(x0[2 * i], x0[2 * i + 1]);
    }
    SolverCfg cfg = {max_step, rtol, atol};
    simulation_init(&self->sim, &self->mdl.base, &ctrl->base, &cfg, t0, x, t_start);
}
