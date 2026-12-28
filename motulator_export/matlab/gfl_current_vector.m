% Grid-following control of grid converters, ported from motulator (MATLAB port of
% the classes of ../c/gfl_current_vector.c used by the blocks of the control
% system). The functions are copied into the MATLAB functions of the blocks
% (mfun_*.m) by motulator_export.simulink.
%
% Python counterparts:
%   motulator/grid/control/_gfl_current_vector.py  PLL, CurrentReferenceGenerator,
%                                                  CurrentController

function self = pll_init(u_nom, w_nom, alpha_pll)
%PLL_INIT Phase-locked loop including the PCC voltage filtering (PLL).
self = struct('k_p', 2*alpha_pll, 'k_i', alpha_pll*alpha_pll, 'w_g', w_nom, ...
    'theta_c', 0, 'u_g', u_nom);
end

function out = pll_compute_output(self, i_c_ab, u_g_ab)
%PLL_COMPUTE_OUTPUT Feedback signals (ObserverOutputs) from the converter current and the
%   PCC voltage in stationary coordinates (the field u_c is zero, and u_dc is not
%   included).
theta_c = self.theta_c;
w_g = self.w_g;
% Coordinate transformations
i_c = exp(-1i*theta_c)*i_c_ab;
u_g_meas = exp(-1i*theta_c)*u_g_ab;
% Filtered d component of the PCC voltage
u_g = self.u_g;
% Error signal and the angular speed of the coordinate system
if self.u_g > 0
    eps = imag(u_g_meas)/self.u_g;
else
    eps = 0;
end
w_c = w_g + self.k_p*eps;
% Powers
s_g = 1.5*u_g*conj(i_c);
out = struct('i_c', i_c, 'u_c', complex(0), 'u_g', u_g, 'u_g_meas', u_g_meas, ...
    'theta_c', theta_c, 'w_g', w_g, 'w_c', w_c, 'p_g', real(s_g), ...
    'q_g', imag(s_g), 'eps', eps);
end

function self = pll_update(self, T_s, out)
%PLL_UPDATE Update the angle, the frequency, and the PCC voltage estimates.
self.theta_c = wrap(self.theta_c + T_s*out.w_c);
self.w_g = self.w_g + T_s*self.k_i*out.eps;
self.u_g = self.u_g + T_s*self.k_p*(real(out.u_g_meas) - self.u_g);
end

function ctrl = gfl_current_controller(L, alpha_c, alpha_i)
%GFL_CURRENT_CONTROLLER Current controller (CurrentController), a 2DOF PI
%   controller with the gains from the bandwidths and the inductance (alpha_i = NaN
%   means alpha_c).
if isnan(alpha_i)
    alpha_i = alpha_c;
end
k_t = alpha_c*L;
k_i = alpha_c*alpha_i*L;
k_p = (alpha_c + alpha_i)*L;
ctrl = complex_pi_init(k_p, k_i, k_t);
end

function [p_g, q_g, i_c] = gfl_compute_current_ref(i_max, p_g_ref, q_g_ref, u_g)
%GFL_COMPUTE_CURRENT_REF Current reference limited to i_max and the power references
%   corresponding to it (CurrentReferenceGenerator), u_g being the filtered d
%   component of the PCC voltage.
% Reference current, with the voltage bounded away from zero
if u_g < 0
    u_g_lim = -max(-u_g, 1e-6);
else
    u_g_lim = max(u_g, 1e-6);
end
i_c = current_limiter(i_max, (p_g_ref - 1i*q_g_ref)/(1.5*u_g_lim));
% Power references corresponding to the limited current
s_g = 1.5*u_g*conj(i_c);
p_g = real(s_g);
q_g = imag(s_g);
end
