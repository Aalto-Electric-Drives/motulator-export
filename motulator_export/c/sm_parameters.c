/*
 * Synchronous machine model parameters, ported from motulator. See sm_parameters.h.
 */

#include "sm_parameters.h"

#define PSI_F_MIN 1e-3 /* As PSI_F_MIN in motulator/drive/utils/_parameters.py */

static SynchronousMachinePars synchronous_machine_pars(double n_p, double R_s,
                                                       double L_d, double L_q,
                                                       double psi_f)
{
    SynchronousMachinePars par = {0};
    par.n_p = n_p;
    par.R_s = R_s;
    par.L_d = L_d;
    par.L_q = L_q;
    par.psi_f = psi_f;
    par.saturated = 0;
    return par;
}

static SynchronousMachinePars saturated_synchronous_machine_pars(
    double n_p, double R_s, const GradNet *flux_map)
{
    SynchronousMachinePars par = {0};
    par.n_p = n_p;
    par.R_s = R_s;
    par.saturated = 1;
    par.flux_map = *flux_map;
    /* As in SaturatedSynchronousMachinePars.__post_init__ */
    par.psi_f = creal(psi_s_dq(&par, 0.0));
    if (par.psi_f < PSI_F_MIN) {
        par.psi_f = 0.0; /* No permanent magnets */
    }
    return par;
}

static double complex psi_s_dq(const SynchronousMachinePars *par, double complex i_s)
{
    if (par->saturated) {
        return gradnet_map(&par->flux_map, i_s);
    }
    return par->L_d * creal(i_s) + par->psi_f + I * par->L_q * cimag(i_s);
}

static IncrIndMat incr_ind_mat(const SynchronousMachinePars *par, double complex i_s)
{
    IncrIndMat L;
    if (!par->saturated) {
        L.L_dd = par->L_d;
        L.L_dq = 0.0;
        L.L_qq = par->L_q;
        return L;
    }
    double jac[2][2];
    gradnet_map_jacobian(&par->flux_map, i_s, jac);
    L.L_dd = jac[0][0];
    L.L_dq = jac[0][1];
    L.L_qq = jac[1][1];
    return L;
}

static double complex mat_vec(const IncrIndMat *L, double complex x)
{
    return L->L_dd * creal(x) + I * L->L_qq * cimag(x) + I * L->L_dq * conj(x);
}

static double complex aux_flux(const IncrIndMat *L, double complex i_s,
                               double complex psi_s)
{
    return psi_s - L->L_qq * creal(i_s) - I * L->L_dd * cimag(i_s)
           + I * L->L_dq * conj(i_s);
}

static double complex aux_current(const IncrIndMat *L, double complex psi_s,
                                  double complex i_s)
{
    double det_L = L->L_dd * L->L_qq - L->L_dq * L->L_dq;
    return (L->L_dd * creal(psi_s) + I * L->L_qq * cimag(psi_s)
            + I * L->L_dq * conj(psi_s))
               / det_L
           - i_s;
}
