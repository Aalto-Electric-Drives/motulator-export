% Disturbance-observer-based grid-forming control of grid converters, ported from
% motulator (MATLAB port of the classes of ../c/gfm_observer.c used by the blocks of
% the control system). The functions are copied into the MATLAB functions of the
% blocks (mfun_*.m) by motulator_export.simulink.
%
% Python counterpart:
%   motulator/grid/control/_gfm_observer.py  DisturbanceObserver,
%                                            ObserverBasedGridFormingController

function self = gfm_observer_init(u_nom, w_nom, L, R, alpha_o, T_s)
%GFM_OBSERVER_INIT Discrete-time disturbance observer (DisturbanceObserver), with the
%   coefficients of the hold-equivalent model and the observer gain.
Phi = exp(-1i*w_nom*T_s);
gamma_g = (Phi - 1)/(1i*w_nom*L);
self = struct('L', L, 'R', R, 'w_g', w_nom, 'Phi', Phi, 'gamma_c', T_s*Phi/L, ...
    'gamma_g', gamma_g, 'k_o', (1 - exp(-alpha_o*T_s))/gamma_g, 'theta_c', 0, ...
    'u_g', complex(u_nom), 'i_c', complex(0));
end

function out = gfm_observer_compute_output(self, u_c_ab, i_c_ab)
%GFM_OBSERVER_COMPUTE_OUTPUT Feedback signals from the converter voltage of the
%   ongoing sampling period and the converter current in stationary coordinates
%   (the field u_c is zero, and u_dc is not included).
theta_c = self.theta_c;
% Measured values in synchronous coordinates
i_c = exp(-1i*theta_c)*i_c_ab;
u_c_zoh = exp(-1i*theta_c)*u_c_ab;
% Correct the predicted grid-voltage estimate
u_g = self.u_g + self.k_o*(i_c - self.i_c);
v_c = u_g + 1i*self.w_g*self.L*i_c;
% Active and reactive powers
s_g = 1.5*u_g*conj(i_c);
out = struct('i_c', i_c, 'u_c', complex(0), 'u_c_zoh', u_c_zoh, 'v_c', v_c, ...
    'u_g', u_g, 'p_g', real(s_g), 'q_g', imag(s_g), 'theta_c', theta_c, ...
    'w_c', self.w_g);
end

function self = gfm_observer_update(self, T_s, out)
%GFM_OBSERVER_UPDATE Predict the current, the grid voltage being constant in these
%   coordinates.
self.i_c = self.Phi*out.i_c + self.gamma_c*out.u_c_zoh ...
    + self.gamma_g*(out.u_g + self.R*out.i_c);
self.u_g = out.u_g;
self.theta_c = wrap(self.theta_c + T_s*self.w_g);
end

function i_c = gfm_reactive_current_correction(k_v, k_c, v_c_ref, fbk)
%GFM_REACTIVE_CURRENT_CORRECTION Converter current with the reactive-current
%   correction, in the coordinates aligned with v_c
%   (ObserverBasedGridFormingController.compute_output before the CurrentLimiter),
%   k_v being the voltage control gain and k_c the current control gain.
% Transform the current to the coordinates aligned with v_c
i_c = exp(-1i*angle(fbk.v_c))*fbk.i_c;
e_v = v_c_ref - abs(fbk.v_c);
i_c = i_c - 1i*k_v*e_v/k_c;
end

function ref = gfm_current_reference(i_max, R_a, k_c, p_g_ref, v_c_ref, i_c, fbk)
%GFM_CURRENT_REFERENCE References p_g and v_c and the limited current reference i_c
%   (ObserverBasedGridFormingController.compute_output after the CurrentLimiter),
%   the input i_c being the output of gfm_reactive_current_correction limited by the
%   CurrentLimiter, i_max the maximum current, R_a the active resistance, and k_c the
%   current control gain.
% Limit the active-power reference to the rest of the current limit
i_q = imag(i_c);
i_d_lim = sqrt(max(i_max^2 - i_q^2, 0));
p_max = 1.5*abs(fbk.v_c)*i_d_lim;
p_g = clip(p_g_ref, -p_max, p_max);
% Active-current correction
e_v = v_c_ref - abs(fbk.v_c);
e_d = R_a/(1.5*v_c_ref)*(p_g - fbk.p_g) + e_v;
i_d = clip(real(i_c) + e_d/k_c, -i_d_lim, i_d_lim);
ref = struct('p_g', p_g, 'v_c', v_c_ref, ...
    'i_c', exp(1i*angle(fbk.v_c))*complex(i_d, i_q));
end

function u_c_ref = gfm_voltage_reference(k_c, R, i_c_ref, fbk)
%GFM_VOLTAGE_REFERENCE Converter voltage reference from the limited current
%   reference (ObserverBasedGridFormingController.compute_output after the
%   CurrentLimiter), R being the total series resistance estimate.
e_c = k_c*(i_c_ref - fbk.i_c);
u_c_ref = e_c + fbk.v_c + R*fbk.i_c;
end
