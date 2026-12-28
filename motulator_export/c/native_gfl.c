/*
 * Native simulation of grid converter systems with grid-following current-vector
 * control: the translation unit of the shared library of motulator_export.native,
 * with its API for Python (ctypes).
 *
 * The system (System) consists of the simulation (sim.h), the model of the grid
 * converter system (grid.h), and the control system: GridConverterControlSystem with
 * CurrentVectorController (gfl_current_vector.h) in the power-control mode, with the
 * active and reactive power references. The API functions mirror the constructors of
 * motulator, and those of the model are in sim.c and grid.c. The control system is
 * constructed from its parameters when the simulation starts (start), after which
 * sim_run of sim.c runs the simulation.
 */

#include "common.c"
#include "gfl_current_vector.c"
#include "sim.c"
#include "grid.c"
#include "native.c"

/* Signals logged at each step (the signal groups of ControlSystem.save), see
 * log_fields_width */
#define GFL_FIELDS                                                                     \
    "ref.T_s ref.p_g ref.q_g ref.v_c ref.u_c:c ref.i_c:c ref.u_dc ref.d_abc:3 "        \
    "ref.enabled:b fbk.i_c:c fbk.u_c:c fbk.u_g fbk.u_g_meas:c fbk.theta_c fbk.w_g "    \
    "fbk.w_c fbk.p_g fbk.q_g fbk.eps fbk.u_dc"

/* Control system with the power references */
typedef struct {
    ControlSystem base;
    GFLControlSystem ctrl;
    Signal p_g_ref;
    Signal q_g_ref;
    double t; /* Controller time */
    Signal enable; /* Gate enable (ControlSystem.set_enable) */
    int enabled;   /* Gate enable of the latest step */
} GFLSystemControl;

/* Save the signals of the step (GFL_FIELDS) */
static int gfl_save(GFLSystemControl *self)
{
    const GFLReferences *ref = &self->ctrl.ref;
    const GFLFeedbacks *fbk = &self->ctrl.fbk;
    double *p = log_append(&self->base.log);
    if (p == NULL) {
        return SIM_ERROR_MEMORY;
    }
    log_put(&p, self->t);
    log_put(&p, ref->T_s);
    log_put(&p, ref->p_g);
    log_put(&p, ref->q_g);
    log_put(&p, NAN); /* Converter voltage magnitude reference, not used */
    log_put_complex(&p, ref->u_c);
    log_put_complex(&p, ref->i_c);
    log_put(&p, NAN); /* DC-bus voltage reference, not used */
    for (int k = 0; k < 3; k++) {
        log_put(&p, ref->d_abc[k]);
    }
    log_put(&p, self->enabled); /* Gate enable */
    log_put_complex(&p, fbk->i_c);
    log_put_complex(&p, fbk->u_c);
    log_put(&p, fbk->u_g);
    log_put_complex(&p, fbk->u_g_meas);
    log_put(&p, fbk->theta_c);
    log_put(&p, fbk->w_g);
    log_put(&p, fbk->w_c);
    log_put(&p, fbk->p_g);
    log_put(&p, fbk->q_g);
    log_put(&p, fbk->eps);
    log_put(&p, fbk->u_dc);
    return SIM_OK;
}

/* Gate enable at the controller time (ControlSystem.get_enable) */
static int gfl_get_enable(const ControlSystem *base)
{
    const GFLSystemControl *self = (const GFLSystemControl *)base;
    return signal_value(&self->enable, self->t) != 0.0;
}

/* Control step (ControlSystem.run_control_loop with the measurements of
 * GridConverterControlSystem.get_measurement) */
static int gfl_run(ControlSystem *base, const Model *mdl, double t,
                   const double complex *x, int enabled, double *T_s,
                   double d_abc[3])
{
    GFLSystemControl *self = (GFLSystemControl *)base;
    self->enabled = enabled;
    const GridConverterSystem *grid = (const GridConverterSystem *)mdl;
    double p_g_ref = signal_value(&self->p_g_ref, self->t);
    double q_g_ref = signal_value(&self->q_g_ref, self->t);
    if (!isfinite(p_g_ref) || !isfinite(q_g_ref)) {
        return SIM_ERROR_SIGNAL;
    }
    GridMeasurements meas;
    meas.i_c_ab = grid_meas_current(grid, x);
    meas.u_g_ab = grid_meas_pcc_voltage(grid, t, x);
    meas.u_dc = model_dc_voltage(mdl, x);
    gfl_control_system_compute_output(&self->ctrl, &meas, p_g_ref, q_g_ref, enabled);
    int status = gfl_save(self);
    if (status != SIM_OK) {
        return status;
    }
    gfl_control_system_update(&self->ctrl);
    *T_s = self->ctrl.ref.T_s;
    self->t += *T_s;
    for (int k = 0; k < 3; k++) {
        d_abc[k] = self->ctrl.ref.d_abc[k];
    }
    return SIM_OK;
}

/* System ------------------------------------------------------------------- */

typedef struct {
    Simulation sim; /* First member, see the API of sim.c */
    GridConverterSystem mdl;
    GFLSystemControl ctrl;
    /* Parameters of the control system, from which it is constructed at the start */
    GFLControllerCfg cfg;
    PWM pwm; /* PWM of the control system */
} System;

/* API for Python (motulator_export.native._grid) --------------------------- */

System *system_new(void)
{
    System *self = calloc(1, sizeof(System));
    if (self == NULL) {
        return NULL;
    }
    grid_init(&self->mdl);
    modulator_init(&self->mdl.base.modulator, 0, 0.0, 0.0, 1, 0);
    self->sim.mdl = &self->mdl.base;
    self->sim.ctrl = &self->ctrl.base;
    GFLSystemControl *ctrl = &self->ctrl;
    ctrl->base.run = gfl_run;
    ctrl->base.get_enable = gfl_get_enable;
    signal_constant(&ctrl->enable, 1.0);
    ctrl->base.fields = GFL_FIELDS;
    log_init(&ctrl->base.log, log_fields_width(GFL_FIELDS));
    signal_constant(&ctrl->p_g_ref, 0.0);
    signal_constant(&ctrl->q_g_ref, 0.0);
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

/* CurrentVectorController by the arguments of its parts (CurrentReferenceGenerator,
 * CurrentController, and PLL), NAN for None */
void set_controller(System *self, double i_max, double L, double alpha_c,
                    double alpha_i, double u_nom, double w_nom, double alpha_pll,
                    double T_s)
{
    GFLControllerCfg *cfg = &self->cfg;
    cfg->i_max = i_max;
    cfg->L = L;
    cfg->alpha_c = alpha_c;
    cfg->alpha_i = alpha_i;
    cfg->u_nom = u_nom;
    cfg->w_nom = w_nom;
    cfg->alpha_pll = alpha_pll;
    cfg->T_s = T_s;
}

/* PWM of the control system, see native_pwm_settings */
void set_pwm(System *self, int mme, double t_d, double u_th, double i_0,
             int feedforward, double d_min, int single_update)
{
    native_pwm_settings(&self->pwm, mme, t_d, u_th, i_0, feedforward, d_min,
                        single_update);
}

/* Active power reference, set by signal_steps or signal_function */
Signal *power_reference(System *self)
{
    return &self->ctrl.p_g_ref;
}

/* Reactive power reference, set by signal_steps or signal_function */
Signal *reactive_power_reference(System *self)
{
    return &self->ctrl.q_g_ref;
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
    GFLSystemControl *ctrl = &self->ctrl;
    gfl_control_system_init(&ctrl->ctrl, &self->cfg);
    ctrl->ctrl.pwm = self->pwm;
    ctrl->t = t_start;

    double complex x[SIM_MAX_STATES];
    for (int i = 0; i < self->mdl.base.n; i++) {
        x[i] = complex_from(x0[2 * i], x0[2 * i + 1]);
    }
    SolverCfg cfg = {max_step, rtol, atol};
    simulation_init(&self->sim, &self->mdl.base, &ctrl->base, &cfg, t0, x, t_start);
}
