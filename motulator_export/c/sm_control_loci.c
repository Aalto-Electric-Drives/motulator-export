/*
 * Optimal control loci of synchronous machines, ported from motulator. See
 * sm_control_loci.h.
 */

#include "sm_control_loci.h"

static double linspace(double start, double stop, int num, int k)
{
    /* Element k of numpy.linspace(start, stop, num) */
    if (k == num - 1) {
        return stop;
    }
    return k * ((stop - start) / (num - 1)) + start;
}

/* Conditions for the root finding ------------------------------------------- */

typedef struct {
    const SynchronousMachinePars *par;
    double magnitude;
} LocusData;

static double mtpa_cond(double gamma, void *data)
{
    LocusData *d = (LocusData *)data;
    double complex i_s = d->magnitude * cexp(I * gamma);
    double complex psi_s = psi_s_dq(d->par, i_s);
    IncrIndMat L = incr_ind_mat(d->par, i_s);
    double complex psi_a = aux_flux(&L, i_s, psi_s);
    return creal(psi_a * conj(i_s));
}

static double mtpv_current_cond(double gamma, void *data)
{
    LocusData *d = (LocusData *)data;
    double complex i_s = d->magnitude * cexp(I * gamma);
    double complex psi_s = psi_s_dq(d->par, i_s);
    IncrIndMat L = incr_ind_mat(d->par, i_s);
    double complex i_a = aux_current(&L, psi_s, i_s);
    return creal(i_a * conj(psi_s));
}

static double d_axis_flux(double i_s_abs, void *data)
{
    /* d-axis flux linkage at the current -i_s_abs, zero at the characteristic
     * current */
    LocusData *d = (LocusData *)data;
    return creal(psi_s_dq(d->par, -i_s_abs));
}

static void angle_range(const SynchronousMachinePars *par, double range[2])
{
    range[0] = (par->psi_f == 0.0) ? 0.0 : 0.5 * M_PI;
    range[1] = (par->psi_f == 0.0) ? 0.5 * M_PI : M_PI;
}

/* ControlLoci -------------------------------------------------------------- */

static double compute_mtpa_current_angle(const SynchronousMachinePars *par,
                                         double i_s_abs)
{
    LocusData d = {par, i_s_abs};
    double r[2];
    angle_range(par, r);
    if (mtpa_cond(r[0], &d) * mtpa_cond(r[1], &d) > 0.0) {
        return NAN; /* No root in the range, an error in motulator */
    }
    return brentq(mtpa_cond, r[0], r[1], &d);
}

static double complex compute_mtpv_current(const SynchronousMachinePars *par,
                                           double i_s_abs)
{
    LocusData d = {par, i_s_abs};
    double r[2];
    angle_range(par, r);
    if (!(mtpv_current_cond(r[0], &d) * mtpv_current_cond(r[1], &d) < 0.0)) {
        return NAN; /* No MTPV for this current */
    }
    double gamma = brentq(mtpv_current_cond, r[0], r[1], &d);
    return i_s_abs * cexp(I * gamma);
}

/* Lookup tables as in ReferenceGenerator ------------------------------------ */

static double torque(const SynchronousMachinePars *par, double complex i_s,
                     double complex psi_s)
{
    return 1.5 * par->n_p * cimag(i_s * conj(psi_s));
}

/* MTPV torque vs. flux magnitude up to at least the flux magnitude psi_s_max, from zero
 * flux along the MTPV locus up to the current limit (compute_mtpv_locus) and in steps
 * of about 5 % up to 100 times the current limit. The last point, at the same flux as
 * the previous one, gives the torque beyond the table (right of numpy.interp in
 * motulator): no limit, or if the steps end first, the torque of the last step. */
static void compute_mtpv_table(const SynchronousMachinePars *par, double i_s_max,
                               double psi_s_max, LUT *mtpv)
{
    /* The MTPV exists at the current limit: start from zero flux, i.e., from zero
     * current or, with PMs, from the characteristic current */
    int within = !isnan(creal(compute_mtpv_current(par, i_s_max)));
    double i_s_min = 0.0;
    if (within && par->psi_f > 0.0) {
        LocusData d = {par, 0.0};
        i_s_min = brentq(d_axis_flux, 0.0, i_s_max, &d);
    }
    mtpv->n = 1;
    mtpv->x[0] = 0.0;
    mtpv->y[0] = 0.0;
    if (isnan(i_s_min)) {
        mtpv->x[0] = NAN; /* Characteristic current not found, an error in motulator */
        return;
    }
    int k;
    for (k = within ? 1 : NUM_LOCUS; k < NUM_LOCUS + NUM_BEYOND; k++) {
        double i_s_abs = (k < NUM_LOCUS)
                             ? linspace(i_s_min, i_s_max, NUM_LOCUS, k)
                             : i_s_max * pow(100.0, (k - NUM_LOCUS + 1.0) / NUM_BEYOND);
        double complex i_s = compute_mtpv_current(par, i_s_abs);
        if (isnan(creal(i_s))) {
            if (mtpv->n == 1) {
                continue; /* No MTPV below the characteristic current */
            }
            break;
        }
        double complex psi_s = psi_s_dq(par, i_s);
        if (!(cabs(psi_s) > mtpv->x[mtpv->n - 1])) {
            break;
        }
        mtpv->x[mtpv->n] = cabs(psi_s);
        mtpv->y[mtpv->n] = torque(par, i_s, psi_s);
        mtpv->n++;
        if (cabs(psi_s) >= psi_s_max) {
            break;
        }
    }
    int n = mtpv->n++;
    mtpv->x[n] = mtpv->x[n - 1];
    mtpv->y[n] = (k == NUM_LOCUS + NUM_BEYOND) ? mtpv->y[n - 1] : INFINITY;
    if (n == 1) { /* No MTPV */
        mtpv->y[0] = INFINITY;
        mtpv->y[1] = INFINITY;
    }
}

static void compute_reference_luts(const SynchronousMachinePars *par, double i_s_max,
                                   ReferenceLUTs *luts)
{
    int num = NUM_LOCUS;
    double complex i_s, psi_s, i_s_mtpa_max = 0.0, psi_s_mtpa_max = 0.0;

    /* MTPA locus */
    luts->psi_s_mtpa.n = num;
    for (int k = 0; k < num; k++) {
        double i_s_abs = linspace(0.0, i_s_max, num, k);
        double gamma = compute_mtpa_current_angle(par, i_s_abs);
        i_s = i_s_abs * cexp(I * gamma);
        psi_s = psi_s_dq(par, i_s);
        luts->psi_s_mtpa.x[k] = torque(par, i_s, psi_s);
        luts->psi_s_mtpa.y[k] = cabs(psi_s);
        i_s_mtpa_max = i_s;
        psi_s_mtpa_max = psi_s;
    }

    /* MTPV limit up to the MTPA flux at the current limit */
    compute_mtpv_table(par, i_s_max, cabs(psi_s_mtpa_max), &luts->tau_M_mtpv);

    /* Current limit, from the MTPV current angle (or, if no MTPV, from pi for PM
     * machines and pi/2 for machines without PMs) to the MTPA current angle */
    double gamma1 = carg(compute_mtpv_current(par, i_s_max));
    double gamma2 = carg(i_s_mtpa_max);
    if (isnan(gamma1)) {
        gamma1 = (par->psi_f == 0.0) ? 0.5 * M_PI : M_PI;
    }
    luts->tau_M_cl.n = num;
    for (int k = 0; k < num; k++) {
        double gamma = linspace(gamma1, gamma2, num, k);
        i_s = i_s_max * cexp(I * gamma);
        psi_s = psi_s_dq(par, i_s);
        luts->tau_M_cl.x[k] = cabs(psi_s);
        luts->tau_M_cl.y[k] = torque(par, i_s, psi_s);
    }
}
