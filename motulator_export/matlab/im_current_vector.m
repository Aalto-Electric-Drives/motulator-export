% Current-vector control of induction machine drives, ported from motulator (MATLAB
% port of the classes of ../c/im_current_vector.c used by the blocks of the control
% systems). The functions are copied into the MATLAB functions of the blocks
% (mfun_*.m) by motulator_export.simulink.
%
% Python counterparts:
%   motulator/drive/utils/_parameters.py        InductionMachineInvGammaPars
%   motulator/drive/control/_im_observers.py    FluxObserver
%   motulator/drive/control/_im_current_vector.py  CurrentReferenceGenerator,
%                                               CurrentVectorController
%
% The machine model par is a struct with the fields n_p, R_s, R_R, L_sgm, and L_M
% (InductionMachineInvGammaPars).

function alpha = im_alpha(par)
%IM_ALPHA Inverse rotor time constant (alpha of InductionMachineInvGammaPars).
alpha = par.R_R/par.L_M;
end

function self = im_flux_observer_init(par, sensorless)
%IM_FLUX_OBSERVER_INIT Reduced-order flux observer in synchronous coordinates
%   (FluxObserver). The flag sensorless selects the default observer gain k_o(w_m).
self = struct('par', par, 'sensorless', sensorless, 'psi_s', complex(0), ...
    'theta_c', 0, 'T_s_old', 0, 'psi_r_pred', complex(0), 'u_s_known', true, ...
    'u_s_known_next', true, 'i_r', complex(0));
end

function k_o = im_observer_gain(self, w_m)
%IM_OBSERVER_GAIN Default observer gain of create_speed_flux_observer
%   (sensorless_k_o in the sensorless mode), with the inverse rotor time constant
%   alpha.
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
rotation = exp(-1i*theta_c);
i_s = rotation*i_s_ab;
% Mechanical and electrical angular speeds of the rotor
w_m = par.n_p*w_M;
% Hybrid map of the current model at the measured current
psi_s_cm = par.L_sgm*i_s + self.psi_r_pred;
i_r_cm = self.psi_r_pred/par.L_M - i_s;
% Use the current model alone during and immediately after an unknown voltage
u_s_known = ~isnan(real(u_s_ab));
psi_s = self.psi_s;
if (~u_s_known || ~self.u_s_known) && self.T_s_old > 0
    psi_s = psi_s_cm;
end
self.u_s_known_next = u_s_known;
% Difference between the rotor flux predictions of the current model and the
% voltage model over the previous sampling period
d_psi_r = psi_s_cm - psi_s;
psi_r_vm = self.psi_r_pred - d_psi_r;
k_o1 = im_observer_gain(self, w_m);
e_o = complex(0);
if self.T_s_old > 0
    e_o = d_psi_r/self.T_s_old;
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
% A rotor flux at the rounding-error level of the stator flux is zero, e.g., when the
% magnetization starts at standstill
if abs(self.psi_r_pred - d_psi_r) <= 1e-8*abs(psi_s_cm)
    d_psi_r = self.psi_r_pred;
end
psi_r = self.psi_r_pred - d_psi_r;
psi_s = psi_s_cm - d_psi_r;
self.i_r = i_r_cm - d_psi_r/par.L_M;
% Slip angular frequency from the torque dynamics: the ratio of the torque rates due
% to the cage voltage u_c and due to the rotation of the rotor flux
u_c = par.R_R*self.i_r;
d_tau_r = real(psi_s*conj(psi_r));
if d_tau_r > 0
    w_r = imag(psi_s*conj(u_c))/d_tau_r;
else
    w_r = 0;
end
% Angular speed of the coordinate system equals the stator angular frequency
w_s = w_m + w_r;
if u_s_known
    u_s_zoh = rotation*u_s_ab;
else
    % Voltage of the current model at a constant stator current
    u_s_zoh = par.R_s*i_s + 1i*w_s*psi_s - (u_c + 1i*w_r*psi_r);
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
self.psi_r_pred = Phi*out.psi_r - Gamma*par.R_R*self.i_r;
self.theta_c = wrap(self.theta_c + T_s*out.w_c);
self.T_s_old = T_s;
self.u_s_known = self.u_s_known_next;
end

function self = im_reference_gen_init(par, psi_s_nom, i_s_max, w_s_nom, k_u, k_fw)
%IM_REFERENCE_GEN_INIT Current reference generator with field weakening
%   (CurrentReferenceGenerator); k_fw = NaN means 2*R_R/(w_s_nom*L_sgm^2).
i_sd_nom = psi_s_nom/(par.L_M + par.L_sgm);
if isnan(k_fw)
    k_fw = 2*par.R_R/(w_s_nom*par.L_sgm*par.L_sgm);
end
self = struct('par', par, 'i_s_max', i_s_max, 'k_u', k_u, 'i_sd_nom', i_sd_nom, ...
    'k_fw', k_fw, 'i_sd_ref', i_sd_nom);
end

function [i_s_ref, tau_M_ref_lim] = im_reference_gen_compute_output(self, ...
    tau_M_ref, fbk)
%IM_REFERENCE_GEN_COMPUTE_OUTPUT Current reference in the coordinates of the
%   feedback signals and the limited torque reference.
par = self.par;
i_sd_ref = self.i_sd_ref;
% Rotor flux of the inverse-Gamma model and its direction
psi_R_vec = fbk.psi_s - par.L_sgm*fbk.i_s;
psi_r = abs(fbk.psi_r);
if real(psi_R_vec*conj(fbk.psi_r)) > 0
    psi_R = abs(psi_R_vec);
    e_R = psi_R_vec/psi_R;
    i_sq_ref = tau_M_ref/(1.5*par.n_p*psi_R);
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
i_sq_max_breakdown = max(psi_R/par.L_sgm + i_sd_ref, 0);
i_sq_max = min(i_sq_max_current, i_sq_max_breakdown);
i_sq_ref = clip(i_sq_ref, -i_sq_max, i_sq_max);
i_s_ref = e_R*complex(i_sd_ref, i_sq_ref);
% Limited torque (for the speed controller)
tau_M_ref_lim = 1.5*par.n_p*psi_R*i_sq_ref;
end

function self = im_reference_gen_update(self, T_s, u_s_ref, u_dc)
%IM_REFERENCE_GEN_UPDATE Field weakening based on the unlimited reference voltage.
u_s_max = self.k_u*u_dc/sqrt(3);
self.i_sd_ref = self.i_sd_ref + T_s*self.k_fw*(u_s_max - abs(u_s_ref));
self.i_sd_ref = clip(self.i_sd_ref, -self.i_s_max, self.i_sd_nom);
end

function self = im_current_ctrl_init(par, alpha_c, alpha_i, discrete, T_s)
%IM_CURRENT_CTRL_INIT Current controller (current_ctrl of CurrentVectorController):
%   the currents are mapped to the leakage flux linkages L_sgm*i, which are
%   controlled by the 2DOF PI controller (ComplexPIController) or, if discrete is
%   true, by the direct discrete-time controller (DiscreteComplexController).
pi_ctrl = complex_pi_init(alpha_c + alpha_i, alpha_c*alpha_i, alpha_c);
self = struct('L_sgm', par.L_sgm, 'discrete', logical(discrete), ...
    'pi', pi_ctrl, 'dc', discrete_complex_init(alpha_c, T_s));
end

function [self, u] = im_current_ctrl_compute_output(self, i_ref, i)
%IM_CURRENT_CTRL_COMPUTE_OUTPUT Voltage reference.
% The currents mapped to the leakage flux linkages
psi_ref = self.L_sgm*i_ref;
psi = self.L_sgm*i;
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
