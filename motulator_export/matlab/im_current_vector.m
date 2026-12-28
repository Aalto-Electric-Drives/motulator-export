% Current-vector control of induction machine drives, ported from motulator (MATLAB
% port of the classes of ../c/im_current_vector.c used by the blocks of the control
% systems). The functions are copied into the MATLAB functions of the blocks
% (mfun_*.m) by motulator_export.simulink.
%
% Python counterparts:
%   motulator/drive/utils/_parameters.py        InductionMachinePars,
%                                               InductionMachineInvGammaPars,
%                                               inv_gamma_pars
%   motulator/drive/control/_im_observers.py    FluxObserver
%   motulator/drive/control/_im_current_vector.py  CurrentReferenceGenerator,
%                                               CurrentController,
%                                               DiscreteCurrentController
%
% The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of
% the constant Gamma-model parameters (InductionMachinePars).

function psi_s = im_psi_s(par, i_s, psi_r)
%IM_PSI_S Stator flux linkage as a function of the stator current and the rotor flux
%   (InductionMachinePars.psi_s).
psi_s = par.L_s/(par.L_s + par.L_ell)*(psi_r + par.L_ell*i_s);
end

function psi_r = im_psi_r(par, i_s, psi_s)
%IM_PSI_R Rotor flux linkage as a function of the stator current and the stator flux
%   (InductionMachinePars.psi_r).
psi_r = (1 + par.L_ell/par.L_s)*psi_s - par.L_ell*i_s;
end

function op_par = im_inv_gamma_pars(par)
%IM_INV_GAMMA_PARS Inverse-Gamma model parameters at the operating point
%   (inv_gamma_pars), a struct with the fields n_p, R_s, R_R, L_sgm, and L_M.
gamma = par.L_s/(par.L_s + par.L_ell);
op_par = struct('n_p', par.n_p, 'R_s', par.R_s, 'R_R', gamma*gamma*par.R_r, ...
    'L_sgm', gamma*par.L_ell, 'L_M', gamma*par.L_s);
end

function alpha = im_alpha(par)
%IM_ALPHA Inverse rotor time constant R_r/(L_s + L_ell) of the Gamma model.
alpha = par.R_r/(par.L_s + par.L_ell);
end

function self = im_flux_observer_init(par, sensorless)
%IM_FLUX_OBSERVER_INIT Reduced-order flux observer in synchronous coordinates
%   (FluxObserver). The flag sensorless selects the default observer gain
%   k_o(w_m, alpha).
self = struct('par', par, 'sensorless', sensorless, 'psi_s', complex(0), ...
    'theta_c', 0, 'T_s_prev', 0, 'psi_r_pred', complex(0), 'u_s_known', true, ...
    'u_s_known_next', true, 'i_r', complex(0));
end

function k_o = im_observer_gain(self, w_m)
%IM_OBSERVER_GAIN Default observer gain of SpeedFluxObserver (sensorless_k_o in
%   the sensorless mode), with the inverse rotor time constant alpha.
alpha = im_alpha(self.par);
if self.sensorless
    k_o = (0.5*alpha + 0.2*abs(w_m))/(alpha - 1i*w_m);
else
    k_o = 1 + 0.2*abs(w_m)/(alpha - 1i*w_m);
end
end

function [self, out] = im_flux_observer_compute_output(self, u_s_ab, i_s_ab, w_M, ...
    eps_ext, h)
%IM_FLUX_OBSERVER_COMPUTE_OUTPUT Feedback signals (ObserverOutputs) with the corrected
%   estimates, without u_dc and tau_L. The voltage u_s_ab is NaN if unknown. The
%   weight h of the external speed error signal eps_ext selects between the
%   sensorless (h = 0) and sensored (h = 1) modes. The rotor current is kept for the
%   update function.
par = self.par;
theta_c = self.theta_c;
% Current vector in synchronous coordinates. The voltage averaged over the previous
% and ongoing sampling periods is set by the control system
% (DriveControlSystem.get_feedback).
i_s = exp(-1i*theta_c)*i_s_ab;
% Mechanical and electrical angular speeds of the rotor
w_m = par.n_p*w_M;
% Rotor flux predicted by the voltage model. The current model is used alone during
% and immediately after an unknown voltage.
u_s_known = ~isnan(real(u_s_ab));
psi_r_vm = self.psi_r_pred;
if (u_s_known && self.u_s_known) || self.T_s_prev == 0
    psi_r_vm = im_psi_r(par, i_s, self.psi_s);
end
self.u_s_known_next = u_s_known;
% Difference between the rotor flux predictions of the current model and the
% voltage model over the previous sampling period
d_psi_r = self.psi_r_pred - psi_r_vm;
k_o1 = im_observer_gain(self, w_m);
e_o = complex(0);
if self.T_s_prev > 0
    e_o = d_psi_r/self.T_s_prev;
    % The conjugate-error gain fades out with the model-based error signal
    if abs(psi_r_vm) > 0
        proj = psi_r_vm/conj(psi_r_vm);
    else
        proj = complex(0);
    end
    k_o2 = (1 - h)*k_o1*proj;
    % Correct the estimates toward the current model, which leaves the uncorrected
    % part of the difference
    d_psi_r = d_psi_r - (k_o1*d_psi_r + k_o2*conj(d_psi_r));
end
psi_r = self.psi_r_pred - d_psi_r;
% A rotor flux at the rounding-error level of the flux of the leakage inductance is
% zero, e.g., when the magnetization starts at standstill
if abs(psi_r) <= 1e-8*abs(par.L_ell*i_s)
    psi_r = complex(0);
end
psi_s = im_psi_s(par, i_s, psi_r);
self.i_r = (psi_r - psi_s)/par.L_ell;
% Slip angular frequency from the torque dynamics. The torque is proportional to
% Im{psi_s*conj(psi_r)}. At a constant stator flux, the rotor flux rates -u_c (the
% voltage across the cage) and j*w_r*psi_r change it equally.
u_c = par.R_r*self.i_r;
d = real(psi_s*conj(psi_r));
if d > 0
    w_r = imag(psi_s*conj(u_c))/d;
else
    w_r = 0;
end
% Angular speed of the coordinate system equals the stator angular frequency
w_s = w_m + w_r;
if u_s_known
    u_s_zoh = exp(-1i*theta_c)*u_s_ab;
else
    % Voltage at which the stator flux follows the current model at a constant
    % stator current, for the control laws (the flux estimate follows the current
    % model while the voltage is unknown), from psi_s = gamma*(psi_r + L_ell*i_s)
    d_psi_r_cm = -u_c - 1i*w_r*psi_r;
    gamma = 1/(1 + par.L_ell/par.L_s);
    u_s_zoh = par.R_s*i_s + 1i*w_s*psi_s + gamma*d_psi_r_cm;
end
% Torque estimate
tau_M = 1.5*par.n_p*imag(i_s*conj(psi_s));
% Rotor speed error signal for the speed observer, taken along the same rotor flux
% as the gain k_o2. The model-based part is faded out as the external error signal
% takes over.
if abs(psi_r_vm) > 0
    eps_o = -imag(e_o/psi_r_vm)/par.n_p;
else
    eps_o = 0;
end
eps = h*eps_ext + (1 - h)*eps_o;
out = struct('i_s', i_s, 'u_s', complex(0), 'u_s_zoh', u_s_zoh, 'psi_s', psi_s, ...
    'psi_r', psi_r, 'tau_M', tau_M, 'w_c', w_s, 'w_s', w_s, 'w_r', w_r, ...
    'w_m', w_m, 'w_M', w_M, 'theta_c', theta_c, 'e_o', e_o, 'eps', eps, 'h', h, ...
    'R_s', par.R_s);
end

function self = im_flux_observer_update(self, T_s, out)
%IM_FLUX_OBSERVER_UPDATE Predict both fluxes to the next sampling instant.
par = self.par;
[Phi, Gamma] = hold_equivalent(T_s, out.w_c);
self.psi_s = Phi*(out.psi_s + T_s*out.u_s_zoh) - Gamma*par.R_s*out.i_s;
[Phi, Gamma] = hold_equivalent(T_s, out.w_c - out.w_m);
self.psi_r_pred = Phi*out.psi_r - Gamma*par.R_r*self.i_r;
self.theta_c = wrap(self.theta_c + T_s*out.w_c);
self.T_s_prev = T_s;
self.u_s_known = self.u_s_known_next;
end

function self = im_reference_gen_init(par, psi_s_nom, i_s_max, w_s_nom, k_u, k_fw)
%IM_REFERENCE_GEN_INIT Current reference generator with field weakening
%   (CurrentReferenceGenerator), with the inverse-Gamma parameters op_par at the
%   operating point. By default (NaN), k_fw = 2*R_R/(w_s_nom*L_sgm^2).
op_par = im_inv_gamma_pars(par);
i_sd_nom = psi_s_nom/par.L_s;
if isnan(k_fw)
    k_fw = 2*op_par.R_R/(w_s_nom*(op_par.L_sgm*op_par.L_sgm));
end
self = struct('op_par', op_par, 'i_s_max', i_s_max, 'k_u', k_u, ...
    'i_sd_nom', i_sd_nom, 'k_fw', k_fw, 'i_sd_ref', i_sd_nom);
end

function [i_s_ref, tau_M_ref_lim] = im_reference_gen_compute_current_ref(self, ...
    tau_M_ref, fbk)
%IM_REFERENCE_GEN_COMPUTE_CURRENT_REF Current reference in the coordinates of the
%   feedback signals and the limited torque reference.
op_par = self.op_par;
i_sd_ref = self.i_sd_ref;
% Rotor flux of the inverse-Gamma model and its direction
psi_R_vec = fbk.psi_s - op_par.L_sgm*fbk.i_s;
psi_r = abs(fbk.psi_r);
if real(psi_R_vec*conj(fbk.psi_r)) > 0
    psi_R = abs(psi_R_vec);
    e_R = psi_R_vec/psi_R;
    i_sq_ref = tau_M_ref/(1.5*op_par.n_p*psi_R);
else
    % The stator flux is still below the flux of the leakage inductance
    psi_R = 0;
    if psi_r > 0
        e_R = fbk.psi_r/psi_r;
    else
        e_R = complex(1);
    end
    i_sq_ref = 0;
end
% Limits of the q component: the maximum current, with priority given to the d
% component, and the breakdown torque
i_sq_max_current = sqrt(self.i_s_max*self.i_s_max - i_sd_ref*i_sd_ref);
i_sq_max_breakdown = max(psi_R/op_par.L_sgm + i_sd_ref, 0);
i_sq_max = min(i_sq_max_current, i_sq_max_breakdown);
i_sq_ref = clip(i_sq_ref, -i_sq_max, i_sq_max);
i_s_ref = e_R*complex(i_sd_ref, i_sq_ref);
% Limited torque (for the speed controller)
tau_M_ref_lim = 1.5*op_par.n_p*psi_R*i_sq_ref;
end

function self = im_reference_gen_update(self, T_s, u_s_ref, u_dc)
%IM_REFERENCE_GEN_UPDATE Field weakening based on the unlimited reference voltage.
u_s_max = self.k_u*u_dc/sqrt(3);
self.i_sd_ref = self.i_sd_ref + T_s*self.k_fw*(u_s_max - abs(u_s_ref));
self.i_sd_ref = clip(self.i_sd_ref, -self.i_s_max, self.i_sd_nom);
end

function self = im_current_ctrl_init(par, alpha_c, alpha_i, discrete, T_s)
%IM_CURRENT_CTRL_INIT Current controller (CurrentController): the currents are
%   mapped at the rotor flux estimate to the stator flux linkages relative to that at
%   zero current, which are controlled by the 2DOF PI controller
%   (ComplexPIController, alpha_i = NaN being alpha_c) or, if discrete is true
%   (DiscreteCurrentController), by the direct discrete-time controller
%   (DiscreteComplexController).
if isnan(alpha_i)
    alpha_i = alpha_c;
end
pi_ctrl = complex_pi_init(alpha_c + alpha_i, alpha_c*alpha_i, alpha_c);
self = struct('par', par, 'discrete', logical(discrete), ...
    'pi', pi_ctrl, 'dc', discrete_complex_init(alpha_c, T_s));
end

function [self, u] = im_current_ctrl_compute_output(self, i_ref, fbk)
%IM_CURRENT_CTRL_COMPUTE_OUTPUT Voltage reference.
% The currents mapped at the rotor flux estimate to the stator flux linkages relative
% to that at zero current
psi_0 = im_psi_s(self.par, complex(0), fbk.psi_r);
psi_ref = im_psi_s(self.par, i_ref, fbk.psi_r) - psi_0;
psi = fbk.psi_s - psi_0;
if self.discrete
    [self.dc, u] = discrete_complex_compute_output(self.dc, psi_ref, psi);
else
    [self.pi, u] = complex_pi_compute_output(self.pi, psi_ref, psi, 0);
end
end

function self = im_current_ctrl_update(self, T_s, u, w_c)
%IM_CURRENT_CTRL_UPDATE Update the states with the realized voltage u, or with the
%   limited voltage reference of the discrete-time controller.
if self.discrete
    self.dc = discrete_complex_update(self.dc, T_s, u, w_c);
else
    self.pi = complex_pi_update(self.pi, T_s, u, w_c);
end
end
