/*
 * Optimal control loci of synchronous machines, ported from motulator.
 *
 * Python counterpart:
 *   motulator/drive/utils/_sm_control_loci.py  ControlLoci
 *
 * Both SynchronousMachinePars and SaturatedSynchronousMachinePars (with a flux
 * map) are supported, see sm_parameters.h. The loci are computed at NUM_LOCUS
 * points, the MTPV locus also at up to NUM_BEYOND points beyond the current limit, and
 * stored as lookup tables, as in ReferenceGenerator of motulator.
 */

#ifndef MOTULATOR_SM_CONTROL_LOCI_H
#define MOTULATOR_SM_CONTROL_LOCI_H

#include "common.h"
#include "sm_parameters.h"

#define NUM_LOCUS 16
#define NUM_BEYOND 94
/* Maximum number of the points of a table, with the point giving the MTPV torque beyond
 * its table (see compute_mtpv_table) */
#define NUM_LUT (NUM_LOCUS + NUM_BEYOND + 1)

static double compute_mtpa_current_angle(const SynchronousMachinePars *par,
                                         double i_s_abs);
static double complex compute_mtpv_current(const SynchronousMachinePars *par,
                                           double i_s_abs);

/* Lookup tables of the ReferenceGenerator */
typedef struct {
    LUT psi_s_mtpa; /* MTPA flux magnitude vs. torque */
    LUT tau_M_cl;   /* Current-limit torque vs. flux magnitude */
    LUT tau_M_mtpv; /* MTPV torque vs. flux magnitude */
} ReferenceLUTs;

static void compute_reference_luts(const SynchronousMachinePars *par, double i_s_max,
                                   ReferenceLUTs *luts);

#endif
