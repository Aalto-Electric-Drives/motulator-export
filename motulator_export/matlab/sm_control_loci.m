% Optimal control loci of synchronous machines, ported from motulator (MATLAB port of
% ../c/sm_control_loci.c). The functions are copied into the MATLAB functions of the
% blocks (mfun_*.m) by motulator_export.simulink.
%
% Python counterpart:
%   motulator/drive/utils/_sm_control_loci.py  ControlLoci
%
% Both SynchronousMachinePars and SaturatedSynchronousMachinePars (with a flux map)
% are supported, see sm_parameters.m. The loci are computed at 16 points, the MTPV
% locus also at up to 94 points beyond the current limit, and stored as lookup
% tables, as in ReferenceGenerator of motulator. The tables are computed by the
% function sm_reference_luts.m next to the Simulink model (written by
% motulator_export.simulink), which the mask initialization of the block
% ReferenceGenerator calls, so that the block does not compute them at its start.

function y = mtpa_cond(gamma, d)
%MTPA_COND Condition of the MTPA current angle gamma, d.magnitude being the current
%   magnitude.
i_s = d.magnitude*exp(1i*gamma);
psi_s = psi_s_dq(d.par, i_s);
L = incr_ind_mat(d.par, i_s);
psi_a = aux_flux(L, i_s, psi_s);
y = real(psi_a*conj(i_s));
end

function y = mtpv_current_cond(gamma, d)
%MTPV_CURRENT_COND Condition of the MTPV current angle gamma, d.magnitude being the
%   current magnitude.
i_s = d.magnitude*exp(1i*gamma);
psi_s = psi_s_dq(d.par, i_s);
L = incr_ind_mat(d.par, i_s);
i_a = aux_current(L, psi_s, i_s);
y = real(i_a*conj(psi_s));
end

function y = d_axis_flux(i_s_abs, d)
%D_AXIS_FLUX d-axis flux linkage at the current -i_s_abs, zero at the characteristic
%   current.
y = real(psi_s_dq(d.par, complex(-i_s_abs)));
end

function r = angle_range(par)
%ANGLE_RANGE Range of the current or flux angle of the loci.
if par.psi_f == 0
    r = [0, 0.5*pi];
else
    r = [0.5*pi, pi];
end
end

function gamma = compute_mtpa_current_angle(par, i_s_abs)
%COMPUTE_MTPA_CURRENT_ANGLE MTPA current angle at the current magnitude.
d = struct('par', par, 'magnitude', i_s_abs);
r = angle_range(par);
if mtpa_cond(r(1), d)*mtpa_cond(r(2), d) > 0
    gamma = NaN; % No root in the range, an error in motulator
    return
end
gamma = brentq(@mtpa_cond, r(1), r(2), d);
end

function i_s = compute_mtpv_current(par, i_s_abs)
%COMPUTE_MTPV_CURRENT MTPV current at the current magnitude, NaN if no MTPV.
d = struct('par', par, 'magnitude', i_s_abs);
r = angle_range(par);
if ~(mtpv_current_cond(r(1), d)*mtpv_current_cond(r(2), d) < 0)
    i_s = complex(NaN); % No MTPV for this current
    return
end
gamma = brentq(@mtpv_current_cond, r(1), r(2), d);
i_s = i_s_abs*exp(1i*gamma);
end

function tau = locus_torque(par, i_s, psi_s)
%LOCUS_TORQUE Electromagnetic torque.
tau = 1.5*par.n_p*imag(i_s*conj(psi_s));
end

function lut = compute_mtpv_table(par, i_s_max, psi_s_max, num, num_beyond)
%COMPUTE_MTPV_TABLE MTPV torque (the second column) vs. the flux magnitude (the first
%   column) up to at least the flux magnitude psi_s_max, from zero flux along the MTPV
%   locus of num points up to the current limit (compute_mtpv_locus) and in num_beyond
%   steps of about 5 % up to 100 times the current limit. The last point, at the same
%   flux as the previous one, gives the torque beyond the table (right of numpy.interp
%   in motulator): no limit, or if the steps end first, the torque of the last step.
%   It also pads the table to its num + num_beyond + 1 rows.
% The MTPV exists at the current limit: start from zero flux, i.e., from zero current
% or, with PMs, from the characteristic current
within = ~isnan(compute_mtpv_current(par, i_s_max));
i_s_min = 0;
if within && par.psi_f > 0
    d = struct('par', par, 'magnitude', 0);
    i_s_min = brentq(@d_axis_flux, 0, i_s_max, d);
end
i_s_abs = [linspace(i_s_min, i_s_max, num), i_s_max*100.^((1:num_beyond)/num_beyond)];
lut = zeros(num + num_beyond + 1, 2);
if isnan(i_s_min)
    lut(:) = NaN; % Characteristic current not found, an error in motulator
    return
end
n = 1;
tau_M_end = Inf;
k = num + 1;
if within
    k = 2;
end
while k <= num + num_beyond
    i_s = compute_mtpv_current(par, i_s_abs(k));
    if ~isnan(i_s)
        psi_s = psi_s_dq(par, i_s);
        if ~(abs(psi_s) > lut(n, 1))
            break
        end
        n = n + 1;
        lut(n, :) = [abs(psi_s), locus_torque(par, i_s, psi_s)];
        if abs(psi_s) >= psi_s_max
            break
        end
    elseif n > 1
        break % NaN at n = 1: no MTPV below the characteristic current
    end
    k = k + 1;
end
if n == 1
    lut(1, 2) = Inf; % No MTPV
elseif k > num + num_beyond
    tau_M_end = lut(n, 2);
end
lut(n+1:end, 1) = lut(n, 1);
lut(n+1:end, 2) = tau_M_end;
end

function luts = compute_reference_luts(par, i_s_max)
%COMPUTE_REFERENCE_LUTS Lookup tables of the ReferenceGenerator as the columns of a
%   111-by-6 matrix (the sample points and the values of each table): the MTPA flux
%   magnitude vs. the torque, the current-limit torque vs. the flux magnitude, and
%   the MTPV torque vs. the flux magnitude. The tables are padded with their last
%   points.
num = 16;
num_beyond = 94;
luts = zeros(num + num_beyond + 1, 6);
% MTPA locus
i_s_abs = linspace(0, i_s_max, num);
i_s = complex(0);
psi_s = complex(0);
for k = 1:num
    gamma = compute_mtpa_current_angle(par, i_s_abs(k));
    i_s = i_s_abs(k)*exp(1i*gamma);
    psi_s = psi_s_dq(par, i_s);
    luts(k, 1:2) = [locus_torque(par, i_s, psi_s), abs(psi_s)];
end
i_s_mtpa_max = i_s;
% MTPV limit up to the MTPA flux at the current limit
luts(:, 5:6) = compute_mtpv_table(par, i_s_max, abs(psi_s), num, num_beyond);
% Current limit, from the MTPV current angle (or, if no MTPV, from pi for PM
% machines and pi/2 for machines without PMs) to the MTPA current angle
gamma1 = angle(compute_mtpv_current(par, i_s_max));
gamma2 = angle(i_s_mtpa_max);
if isnan(gamma1)
    if par.psi_f == 0
        gamma1 = 0.5*pi;
    else
        gamma1 = pi;
    end
end
gamma = linspace(gamma1, gamma2, num);
for k = 1:num
    i_s = i_s_max*exp(1i*gamma(k));
    psi_s = psi_s_dq(par, i_s);
    luts(k, 3:4) = [abs(psi_s), locus_torque(par, i_s, psi_s)];
end
% Pad the other tables
for k = num + 1:num + num_beyond + 1
    luts(k, 1:4) = luts(num, 1:4);
end
end
