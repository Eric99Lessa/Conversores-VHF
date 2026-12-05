function [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est] = control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, t_dead, T_pwm, ctrl)
%CONTROL_TASK One update of the converter controller: one pass of the firmware's control task loop.
%   The code of the Controller > Control logic block of simulink/interleaved_3ph_converter.slx
%   (the block only calls this function) and of the CasADi simulation
%   (simulate_converter, Plant="CasADi"), so both run the same algorithm.
%   It keeps its state in persistent variables (the locals of the firmware task): run
%   "clear control_task" before a new simulation outside Simulink.
%
%   Written as Firmware/main: the main function is the body of the while loop of control_task
%   (control.c), in the same order, and the local functions below carry the names of the C
%   functions they mirror (control.c, observer.c, model.c, optim.c). The firmware chooses its
%   PWM mode at compile time (#if PWM_MODE); here pwm_mode is an argument. The functions in
%   the last section are simulation only (other observers, model-free law, bumpless start,
%   dead-time compensation). Differences from the firmware are marked "Firmware:" where they
%   are; not here: the voltage loop and IL_eq (model_IL_eq; control_design: current control
%   only), model_derivatives / model_power (telemetry; the plant ID uses the observer's
%   derivative), get_ref and comm_publish_telemetry (arguments and outputs here).
%
%   Outputs: D_bot, D_top the duties written to the PWM (pwm_update_duty); x_est, x_dot_est the
%   observer's estimates (value, derivative) of [IL (control direction); V_LOW; V_HIGH; I_HIGH]
%   (optional, for tests); theta_load_est the identified load [G; IDC]; theta_sys_est the
%   identified plant [R_L, VD] per phase.
%   d_cmd       duty per phase of the switched IGBT, as p.d0 / p.duty_profile (open loop; also the initial
%               duty of the closed-loop modes: bumpless start): the low IGBT in the boost and the
%               complementary modes, the high one in the buck. The firmware's complementary duty
%               is the high IGBT's: converted below (d = 1 - d_cmd)
%   IL_ref      current reference per phase, in the control direction (see below)
%   LV, HV, IL  measurements after the sensors and the ADC; IL from LV to the switch node
%   pwm_mode    the firmware's PWM mode (config.h PWM_MODE_*): 0 boost (low IGBTs), 1 buck
%               (high IGBTs), 2 complementary (both); workspace variable pwm_mode (converter_mode)
%   ctrl        controller settings (controller_settings, default: open loop):
%               .mode 0 open (duty_open), 1 PI (duty_cascade), 2 feedback linearization
%               (duty_fb_lin) (firmware CTRL_OPEN / CTRL_CASCADE / CTRL_FBLIN), 3 model-free
%               feedback linearization (duty_model_free, simulation only: F of IL_dot = F + alpha*u
%               estimated on sliding windows of IL and of the model's duty u, .mf_c_y / .mf_c_d of
%               modelFreeEstimatorCoeffs; alpha .mf_alpha, or measured when NaN);
%               .Kp_i, .Ki_i, .L, .R_L, .VD, .C, .Ts, .int_method; the flags .observer
%               (.observer_method: 0 Kalman filter (firmware), 1 Savitzky-Golay, 2 algebraic
%               estimator: sliding windows, 3 first-order low-pass (.lpf_alpha, per signal),
%               4 model-based Kalman filter (.mkf_q, .mkf_r, mkf_update); 1-4 simulation only),
%               .plant_id (R_L, VD), .load_id (G, IDC) and their settings;
%               .load_hv (1: the load and its capacitor on HV, 0: on LV) and .ref_sign (the
%               reference IL_ref is given in the source -> load direction, the sign of the
%               results; the controller works on ref_sign*IL_ref, see below)
%   t_dead, T_pwm  dead time and PWM period (parameters, as MCPWM)
%
%   Connections: ctrl.load_hv says where the load (the capacitor of the models) is; the
%   firmware fixes it per mode (load on LV in the buck mode, on HV otherwise); the simulation
%   also runs the complementary mode with the load on LV (source on HV: power HV -> LV, a
%   negative current). The power flows from the source to the load, so in the models the
%   diode drop VD is in the high diode with the load on HV and in the low diode with the load
%   on LV. Control direction of the currents, as the firmware: IL as measured (LV -> switch
%   node), except the buck mode: -IL (switch node -> LV). The reference is converted to it:
%   ctrl.ref_sign = -1 only for the complementary mode with the load on LV (simulation only).
%   Duties as the firmware writes them (duty_bot, duty_top): boost duty_bot = d, buck duty_top
%   = d, complementary duty_top = d and duty_bot = 1 - d (d: the main switch, clamped to
%   [DUTY_MIN, DUTY_MAX]); pwm_update_duty then adds the dead-time compensation (simulation
%   only). The models, the observer and the identification use these uncompensated duties,
%   through a = the fraction of the period the switch node is on HV (hv_fraction: firmware
%   1 - duty_bot in the boost, duty_top otherwise). Anti-windup as the firmware: the current
%   error is integrated only while the duty of the previous update is inside its limits.
%#codegen
    % ===== config.h / types.h =====
    PWM_MODE_BUCK = 1;
    PWM_MODE_COMPLEMENTARY = 2;
    CTRL_OPEN = 0;
    CTRL_CASCADE = 1;
    CTRL_FBLIN = 2;
    CTRL_MODELFREE = 3;
    OBS_KALMAN = 0;
    OBS_LOWPASS = 3;
    OBS_MODEL_KALMAN = 4;
    DUTY_MIN = 0.0;
    DUTY_MAX = 0.9;
    n = numel(IL);
    SIG_IL = 1:n;  SIG_V_LOW = n + 1;  SIG_V_HIGH = n + 2;  SIG_I_HIGH = n + 3;  SIG_COUNT = n + 3;
    Ts = ctrl.Ts;
    load_hv = ctrl.load_hv == 1;   % load (capacitor) on HV; power from the source to the load
    s = 1 - 2*(pwm_mode == PWM_MODE_BUCK);   % control direction: s*IL measured
    if pwm_mode == PWM_MODE_COMPLEMENTARY
        d_cmd = 1 - d_cmd;          % low IGBT (p) -> d_top (firmware duty_cmd)
    end
    d_cmd = d_cmd(:);
    IL_ref = ctrl.ref_sign*IL_ref(:);   % source -> load direction -> control direction

    % ===== locals of the firmware task (persistent) =====
    persistent started duty_bot duty_top err_I_ant int_err_I
    persistent x_hat x_dot_hat x_pred x_dot_pred p11 p12 p22
    persistent theta_sys plant_id_state theta_load load_id_state
    persistent y_win xm Pm il_win u_win          % simulation-only estimators
    if isempty(started)
        started = false;
        [duty_bot, duty_top] = switch_duties(d_cmd, pwm_mode);   % firmware: 0 (bumpless start here)
        err_I_ant = zeros(n, 1);  int_err_I = zeros(n, 1);
        x_hat = zeros(SIG_COUNT, 1);  x_dot_hat = zeros(SIG_COUNT, 1);
        x_pred = zeros(SIG_COUNT, 1);  x_dot_pred = zeros(SIG_COUNT, 1);
        p11 = ones(SIG_COUNT, 1);  p12 = zeros(SIG_COUNT, 1);  p22 = ones(SIG_COUNT, 1);
        theta_sys = repmat([ctrl.R_L, ctrl.VD], n, 1);
        plant_id_state = struct('m', zeros(n, 2), 'v', zeros(n, 2), 'step', 0);
        theta_load = zeros(2, 1);
        load_id_state = struct('m', zeros(2, 1), 'v', zeros(2, 1), 'step', 0);
        y_win = zeros(size(ctrl.fir_coeffs, 2), SIG_COUNT);   % window of the samples, oldest first
        nx = n + 2 + (n + 2)*ctrl.mkf_sensor;                  % model-based Kalman filter
        xm = zeros(nx, 1);  Pm = eye(nx);
        % model-free windows, oldest first (steady state at the start): IL in the control
        % direction, and the model's duty u applied between the samples
        il_win = zeros(numel(ctrl.mf_c_y), n);
        u_win = repmat(model_duty(duty_bot, duty_top, pwm_mode).', numel(ctrl.mf_c_d), 1);
    end

    % ===== measurements =====
    z = adc_read_states(IL, LV, HV, s);
    % I_HIGH is not measured (Z_COUNT < SIG_COUNT): estimated from the model
    z(SIG_I_HIGH) = model_estimate_i_high(x_hat, duty_bot, duty_top, x_dot_hat(SIG_V_HIGH), ctrl.C, pwm_mode, load_hv, s);

    % ===== observer update (value + derivative per signal) =====
    use_mkf = ctrl.observer && ctrl.observer_method == OBS_MODEL_KALMAN;
    if ~ctrl.observer
        [x_hat, x_dot_hat] = raw_update(x_hat, x_dot_hat, z, Ts, started);
    elseif ctrl.observer_method == OBS_KALMAN
        if ~started
            x_pred = z;
        end
        [x_hat, x_dot_hat, p11, p12, p22] = kf_update_states(x_pred, x_dot_pred, p11, p12, p22, z, ctrl.R_meas);
    elseif ctrl.observer_method == OBS_LOWPASS
        [x_hat, x_dot_hat] = lpf_update(x_hat, x_dot_hat, z, ctrl.lpf_alpha, Ts, started);
    elseif use_mkf
        [x_hat, x_dot_hat, xm, Pm, theta_load] = mkf_update(xm, Pm, x_hat, x_dot_hat, z, duty_bot, duty_top, ...
            theta_sys, theta_load, ctrl, pwm_mode, load_hv, s, started);
    else
        [x_hat, x_dot_hat, y_win] = window_update(y_win, z, ctrl.fir_coeffs, started);
    end

    % ===== plant identification (R_L, VD per phase) =====
    if ctrl.plant_id && started
        % voltages of the regression: the observer's estimates, except with the model-based
        % filter, whose voltages depend on theta_sys itself (it would regress on its own
        % prediction and drift): there the measured voltages
        V_id = [x_hat(SIG_V_LOW); x_hat(SIG_V_HIGH)];
        if use_mkf
            V_id = [z(SIG_V_LOW); z(SIG_V_HIGH)];
        end
        [theta_sys, plant_id_state] = plant_id_update(plant_id_state, theta_sys, x_hat, x_dot_hat, V_id, ...
                                                      duty_bot, duty_top, ctrl, pwm_mode, load_hv, s);
    end

    % ===== load identification (G, IDC) =====
    if (ctrl.load_id || use_mkf) && started      % always on with the model-based filter
        [theta_load, load_id_state] = load_id_update(load_id_state, theta_load, x_hat, x_dot_hat, ctrl, load_hv, s);
    end

    % ===== current error and its integral (anti-windup) =====
    err_I = get_error(x_hat(SIG_IL), IL_ref);
    if ctrl.mode ~= CTRL_OPEN && started
        for i = 1:n
            if duty_in_range(duty_bot, duty_top, i, pwm_mode, DUTY_MIN, DUTY_MAX)
                int_err_I(i) = integrate_error_signal(int_err_I(i), err_I(i), err_I_ant(i), Ts, ctrl.int_method);
            end
        end
    end
    err_I_ant = err_I;

    % ===== model-free estimate (simulation only) =====
    [F_hat, alpha_IL, il_win] = model_free_estimate(il_win, u_win, x_hat(SIG_IL), x_hat(SIG_V_HIGH), ...
                                                    theta_sys, ctrl, pwm_mode, started);

    % ===== duty for the selected mode =====
    if ctrl.mode == CTRL_OPEN
        [duty_bot, duty_top] = duty_open(d_cmd, pwm_mode, DUTY_MIN, DUTY_MAX);
    else
        % the laws are affine in the integral of the error: d = f0 + g*int_err_I
        f0 = zeros(n, 1);  g = zeros(n, 1);
        if ctrl.mode == CTRL_CASCADE
            [f0, g] = duty_cascade(err_I, ctrl, pwm_mode);
        elseif ctrl.mode == CTRL_FBLIN
            [f0, g] = duty_fb_lin(x_hat, ctrl, theta_sys, err_I, pwm_mode);
        elseif ctrl.mode == CTRL_MODELFREE
            [f0, g] = duty_model_free(F_hat, alpha_IL, err_I, ctrl, pwm_mode);
        end
        d = f0 + g.*int_err_I;
        if ~started
            % bumpless start (simulation only): preload the integrator so that the first duty is d_cmd
            int_err_I = (d_cmd - f0)./g;
            d = d_cmd;
        end
        [duty_bot, duty_top] = switch_duties(clamp_val(d, DUTY_MIN, DUTY_MAX), pwm_mode);
    end

    % ===== update duty =====
    [D_bot, D_top] = pwm_update_duty(duty_bot, duty_top, IL, t_dead, T_pwm, pwm_mode, DUTY_MIN, DUTY_MAX);
    u_win = [u_win(2:end, :); model_duty(duty_bot, duty_top, pwm_mode).'];   % applied until the next update

    % ===== observer prediction (Kalman) =====
    if ctrl.observer && ctrl.observer_method == OBS_KALMAN
        [x_pred, x_dot_pred, p11, p12, p22] = kf_predict_states(x_hat, x_dot_hat, p11, p12, p22, ctrl.Q_val, ctrl.Q_dot, Ts);
    end
    started = true;
    x_est = x_hat;
    x_dot_est = x_dot_hat;
    theta_load_est = theta_load;
    theta_sys_est = theta_sys;
end

% =============================================================================================
% control.c
% =============================================================================================

function y = clamp_val(x, x_min, x_max)
%CLAMP_VAL Clamp to [x_min, x_max] (control.c clamp_val; element-wise, also clamp_array).
    y = min(max(x, x_min), x_max);
end

function ok = duty_in_range(duty_bot, duty_top, i, pwm_mode, duty_min, duty_max)
%DUTY_IN_RANGE Anti-windup (control.c): the duty of the switch that is actually driven (bottom in
%   the boost, top otherwise) of phase i is inside its limits.
    d = duty_top(i);
    if pwm_mode == 0
        d = duty_bot(i);
    end
    ok = d > duty_min && d < duty_max;
end

function [duty_bot, duty_top] = switch_duties(d, pwm_mode)
%SWITCH_DUTIES The firmware's #if PWM_MODE assignment of the main switch's duty d (column)
%   (in duty_open, duty_cascade, duty_fb_lin): boost duty_bot = d; buck duty_top = d;
%   complementary duty_top = d, duty_bot = 1 - d; an unknown mode keeps both at 0.
    duty_bot = zeros(size(d));
    duty_top = zeros(size(d));
    switch pwm_mode
        case 0
            duty_bot = d;
        case 1
            duty_top = d;
        case 2
            duty_top = d;
            duty_bot = 1 - duty_top;
        otherwise
    end
end

function [duty_bot, duty_top] = duty_open(d_cmd, pwm_mode, duty_min, duty_max)
%DUTY_OPEN Open loop (control.c duty_open): the commanded duty, clamped.
    [duty_bot, duty_top] = switch_duties(clamp_val(d_cmd, duty_min, duty_max), pwm_mode);
end

function [f0, g] = duty_cascade(err_I, ctrl, pwm_mode)
%DUTY_CASCADE PI of the phase currents (control.c duty_cascade, CTRL_CASCADE; generated
%   controlLawPICurrentExpr): main switch duty d = f0 + g*int_err_I.
%   Firmware: the gains are constants in duty_cascade (Kp_I, Ti_I), here ctrl.Kp_i, ctrl.Ki_i
%   (current_control_gains); in the complementary mode the firmware writes duty_top = u_I,
%   here the PI acts on the low IGBT's duty u (the GSSAM's u, positive gains): duty_top = 1 - u.
    if pwm_mode == 2
        f0 = 1 - ctrl.Kp_i*err_I;
        g = -ctrl.Ki_i*ones(size(err_I));
    else
        f0 = ctrl.Kp_i*err_I;
        g = ctrl.Ki_i*ones(size(err_I));
    end
end

function [f0, g] = duty_fb_lin(x_hat, ctrl, theta_sys, err_I, pwm_mode)
%DUTY_FB_LIN Feedback linearization of the inductor currents (control.c duty_fb_lin, CTRL_FBLIN;
%   generated controlLawFeedbackLinearizationExpr): u_IL = Kp_i*err_I + Ki_i*int_err_I is the
%   imposed IL_dot; main switch duty d = f0 + g*int_err_I.
%   Firmware: u_IL = Kp_I*(err + int/Ti_I) with constant gains (the same law, Ki_i = Kp_I/Ti_I).
    n = numel(err_I);
    IL = x_hat(1:n);
    V_LV = x_hat(n + 1);
    V_HV = x_hat(n + 2);
    R_L = theta_sys(:, 1);
    VD = theta_sys(:, 2);
    den = VD + V_HV;
    if pwm_mode == 0
        % duty_bot = 1 - (V_LV - IL*R_L - L*u_IL)/(VD + V_HV)
        num = VD + V_HV - V_LV + IL.*R_L;
    elseif pwm_mode == 2
        % synchronous bridge (VD neglected; either power direction):
        % duty_top = (V_LV - IL*R_L - L*u_IL)/V_HV
        den = V_HV*ones(n, 1);
        num = V_LV - IL.*R_L;
        f0 = (num - ctrl.L*ctrl.Kp_i*err_I)./den;
        g = -ctrl.L*ctrl.Ki_i./den;
        return
    else
        % buck: duty_top = (VD + V_LV + IL*R_L + L*u_IL)/(VD + V_HV)
        num = VD + V_LV + IL.*R_L;
    end
    f0 = (num + ctrl.L*ctrl.Kp_i*err_I)./den;
    g = ctrl.L*ctrl.Ki_i./den;
end

function e = get_error(signal, reference)
%GET_ERROR control.c get_error.
    e = reference - signal;
end

function integral = integrate_error_signal(integral, signal, prev_signal, Ts, int_method)
%INTEGRATE_ERROR_SIGNAL control.c integrate_error_signal (config.h INT_METHOD: 0 forward,
%   1 backward, 2 Tustin; here ctrl.int_method).
    if int_method == 0
        integral = integral + Ts*prev_signal;
    elseif int_method == 1
        integral = integral + Ts*signal;
    else
        integral = integral + 0.5*Ts*(signal + prev_signal);
    end
end

% =============================================================================================
% adc.c / pwm.c
% =============================================================================================

function z = adc_read_states(IL, LV, HV, s)
%ADC_READ_STATES The samples [IL (control direction); V_LOW; V_HIGH; I_HIGH (0: not measured)]
%   (adc.c adc_read_states; here the ADC values are the arguments).
    n = numel(IL);
    z = zeros(n + 3, 1);
    z(1:n) = s*IL(:);
    z(n + 1) = LV;
    z(n + 2) = HV;
end

function [D_bot, D_top] = pwm_update_duty(duty_bot, duty_top, IL, t_dead, T_pwm, pwm_mode, duty_min, duty_max)
%PWM_UPDATE_DUTY The duties written to the PWM (pwm.c pwm_update_duty). Complementary mode:
%   dead-time compensation D_top = duty_top - sign(IL)*t_dead/T_pwm (measured IL sign; simulation
%   only, not in the firmware until bench tests), D_bot = 1 - D_top.
    D_bot = duty_bot;
    D_top = duty_top;
    if pwm_mode == 2
        D_top = clamp_val(duty_top - sign(IL(:))*t_dead/T_pwm, duty_min, duty_max);
        D_bot = 1 - D_top;
    end
end

% =============================================================================================
% observer.c
% =============================================================================================

function [x_val, x_dot, p11, p12, p22] = kf_update_states(x_pred, x_dot_pred, p11, p12, p22, z, R)
%KF_UPDATE_STATES Kalman filter update, one constant-velocity filter (value, derivative) per
%   signal (observer.c kf_update_states / kf_update_scalar; element-wise here).
    innov = z - x_pred;
    S = p11 + R;           % innovation covariance
    k1 = p11./S;           % Kalman gains
    k2 = p12./S;
    x_val = x_pred + k1.*innov;
    x_dot = x_dot_pred + k2.*innov;
    p22 = p22 - k2.*p12;   % covariance update
    p12 = p12 - k1.*p12;
    p11 = p11 - k1.*p11;
end

function [x_pred, x_dot_pred, p11, p12, p22] = kf_predict_states(x_val, x_dot, p11, p12, p22, q_val, q_dot, Ts)
%KF_PREDICT_STATES Kalman filter prediction (observer.c kf_predict_states / kf_predict_scalar).
    x_dot_pred = x_dot;
    x_pred = x_val + Ts*x_dot;
    p11 = p11 + 2*Ts*p12 + p22*Ts^2 + q_val;
    p12 = p12 + Ts*p22;
    p22 = p22 + q_dot;
end

function [theta_sys, state] = plant_id_update(state, theta_sys, x_hat, x_dot_hat, V_id, duty_bot, duty_top, ctrl, pwm_mode, load_hv, s)
%PLANT_ID_UPDATE Identification of R_L, VD per phase, Adam on the inductor equation
%   (observer.c plant_id_update): IL in the control direction (s*IL measured),
%   L*IL_dot = s*(V_LV - a*V_HV) - R_L*IL - VD*c, c = s*a with the load on HV (high diode, while
%   on HV), -s*(1 - a) with the load on LV (low diode, while on 0): y = R_L*IL + VD*c.
%   V_id = [V_LV; V_HV] of the regression.
%   Firmware: boost only (1 - duty_bot), and IL_dot of the model (model_derivatives, whose
%   residual is zero); here any mode and load side, and IL_dot of the observer.
    state.step = state.step + 1;
    bc1 = 1 - ctrl.plant_beta1^(state.step*ctrl.Ts);
    bc2 = 1 - ctrl.plant_beta2^(state.step*ctrl.Ts);
    a = hv_fraction(duty_bot, duty_top, pwm_mode);
    for i = 1:numel(a)
        if load_hv
            c = s*a(i);
        else
            c = -s*(1 - a(i));
        end
        phi = [x_hat(i), c];
        if s > 0
            y = V_id(1) - V_id(2)*a(i) - ctrl.L*x_dot_hat(i);
        else
            y = V_id(2)*a(i) - V_id(1) - ctrl.L*x_dot_hat(i);
        end
        grad = compute_gradient_scalar(phi, y, theta_sys(i, :));
        [th, state.m(i, :), state.v(i, :)] = adam_update(theta_sys(i, :), state.m(i, :), state.v(i, :), grad, ...
            ctrl.plant_alpha, ctrl.plant_beta1, ctrl.plant_beta2, bc1, bc2);
        theta_sys(i, :) = clamp_val(th, ctrl.plant_min, ctrl.plant_max);
    end
end

function [theta_load, state] = load_id_update(state, theta_load, x_hat, x_dot_hat, ctrl, load_hv, s)
%LOAD_ID_UPDATE Identification of the load I_load = G*V_load + IDC, theta_load = [G; IDC], Adam on
%   the load current and its derivative (observer.c load_id_update).
%   Firmware: load on HV (SIG_V_OUT, SIG_I_OUT); here also on LV, where the load current is
%   the current into LV from the legs, -sum(IL measured) = -s*sum(IL), minus the capacitor's.
    n = numel(x_hat) - 3;
    state.step = state.step + 1;
    bc1 = 1 - ctrl.load_beta1^(state.step*ctrl.Ts);
    bc2 = 1 - ctrl.load_beta2^(state.step*ctrl.Ts);
    if load_hv
        V_load = x_hat(n + 2);  V_load_dot = x_dot_hat(n + 2);
        I_load = x_hat(n + 3);  I_load_dot = x_dot_hat(n + 3);
    else
        V_load = x_hat(n + 1);  V_load_dot = x_dot_hat(n + 1);
        I_load = -s*sum(x_hat(1:n)) - ctrl.C*V_load_dot;  I_load_dot = -s*sum(x_dot_hat(1:n));
    end
    phi = [V_load, 1; V_load_dot, 0];
    grad = compute_gradient(phi, [I_load; I_load_dot], theta_load, ctrl.load_w(:));
    [th, m_row, v_row] = adam_update(theta_load.', state.m.', state.v.', grad, ...
        ctrl.load_alpha, ctrl.load_beta1, ctrl.load_beta2, bc1, bc2);
    state.m = m_row.';  state.v = v_row.';
    theta_load = clamp_val(th.', ctrl.load_min(:), ctrl.load_max(:));
end

% =============================================================================================
% model.c
% =============================================================================================

function I_high = model_estimate_i_high(x_hat, duty_bot, duty_top, x_dot_v_high, C, pwm_mode, load_hv, s)
%MODEL_ESTIMATE_I_HIGH HV-side current from the phase currents (control direction, s*IL measured)
%   and the fractions a on HV (model.c model_estimate_i_high): the leg current into HV is
%   sum(a.*IL_m); with the load on HV the load current (minus the capacitor current
%   C*dV_HV/dt), with the source on HV the current drawn from it (simulation only).
    a = hv_fraction(duty_bot, duty_top, pwm_mode);
    IL = x_hat(1:numel(a));
    if load_hv
        I_high = s*sum(IL.*a) - C*x_dot_v_high;
    else
        I_high = -(s*sum(IL.*a));
    end
end

function a = hv_fraction(duty_bot, duty_top, pwm_mode)
%HV_FRACTION Fraction of the period each switch node is on HV, as model.c uses the duties:
%   1 - duty_bot in the boost, duty_top otherwise.
    a = duty_top;
    if pwm_mode == 0
        a = 1 - duty_bot;
    end
end

% =============================================================================================
% optim.c
% =============================================================================================

function grad = compute_gradient_scalar(phi, y, theta)
%COMPUTE_GRADIENT_SCALAR Gradient of one residual y - phi*theta' (optim.c compute_gradient_scalar).
    grad = (y - phi*theta.')*phi;
end

function grad = compute_gradient(phi, y, theta, w)
%COMPUTE_GRADIENT Weighted gradient of the residuals y - phi*theta (optim.c compute_gradient;
%   row vector).
    res = y - phi*theta;
    grad = (phi.'*(w.*res)).';
end

function [theta, m, v] = adam_update(theta, m, v, grad, alpha, beta1, beta2, bc1, bc2)
%ADAM_UPDATE One Adam step (optim.c adam_update; theta moves along +grad of the residual).
    eps = 1e-8;
    m = beta1*m + (1 - beta1)*grad;
    v = beta2*v + (1 - beta2)*(grad - m).^2;
    theta = theta + alpha.*(m/bc1)./(sqrt(v/bc2) + eps);
end

% =============================================================================================
% Simulation only
% =============================================================================================

function [x_hat, x_dot_hat] = raw_update(x_hat, x_dot_hat, z, Ts, started)
%RAW_UPDATE Observer off: the samples themselves, derivatives by backward difference.
    if started
        x_dot_hat = (z - x_hat)/Ts;
    end
    x_hat = z;
end

function [x_hat, x_dot_hat] = lpf_update(x_hat, x_dot_hat, z, alpha, Ts, started)
%LPF_UPDATE First-order low-pass on every signal, y[k] = y[k-1] + alpha*(z[k] - y[k-1]),
%   starting at the first sample; derivative: backward difference of the filtered value.
    if ~started
        x_hat = z;
    else
        x_new = x_hat + alpha.*(z - x_hat);
        x_dot_hat = (x_new - x_hat)/Ts;
        x_hat = x_new;
    end
end

function [x_hat, x_dot_hat, y_win] = window_update(y_win, z, coeffs, started)
%WINDOW_UPDATE Savitzky-Golay / algebraic estimator: fixed coefficients (value; derivative) on a
%   sliding window of the samples (filled with the first sample at the start: the converter
%   starts in steady state).
    if ~started
        y_win = repmat(z.', size(y_win, 1), 1);
    else
        y_win = [y_win(2:end, :); z.'];
    end
    est = coeffs*y_win;
    x_hat = est(1, :).';
    x_dot_hat = est(2, :).';
end

function [x_hat, x_dot_hat, xm, Pm, theta_load] = mkf_update(xm, Pm, x_hat, x_dot_hat, z, duty_bot, duty_top, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s, started)
%MKF_UPDATE Model-based Kalman filter: one filter for x = [IL (control direction); V_LV; V_HV],
%   predicted with the averaged converter model (mkf_model) and the duty applied in the last
%   period, R_L and VD from theta_sys (nominal, or the plant identification), the load
%   I_load = G*V_load + IDC from the load identification (load_id_update, always on with this
%   filter, on the differences of the estimates); the source voltage is a random walk.
%   Discretized exactly (expm) every period; measurements IL, V_LV, V_HV. With .mkf_sensor the
%   model also has the sensor RC filters (cutoff .f_sensor, as sensor_noise): the ADC measures
%   their outputs, n + 2 more states, so the filter does not mistake the sensor lag for a
%   change of the voltages. Returns the observer's x_hat, x_dot_hat (as the other observers).
    n = numel(duty_bot);
    Ts = ctrl.Ts;
    ns = (n + 2)*ctrl.mkf_sensor;
    nx = n + 2 + ns;
    H = [eye(n + 2)*(1 - ctrl.mkf_sensor), eye(n + 2, ns)];   % measured states
    zm = [z(1:n); z(n + 1); z(n + 2)];
    a = hv_fraction(duty_bot, duty_top, pwm_mode);
    x_old = x_hat;
    if ~started
        % steady state: the sensor filters (if any) at the same values; load identification
        % started at the measured conductance (bumpless; the firmware starts at 0, at zero current)
        xm = [zm; zm(1:ns)];
        Pm = diag([ctrl.mkf_r.^2; ctrl.mkf_r(1:ns).^2]);
        if load_hv
            I_load0 = s*sum(a.*zm(1:n));  V_load0 = zm(n + 2);
        else
            I_load0 = -s*sum(zm(1:n));  V_load0 = zm(n + 1);
        end
        theta_load = clamp_val([I_load0/V_load0; 0], ctrl.load_min(:), ctrl.load_max(:));
    else
        % predict from the last update with the duty applied since then
        [A, b] = mkf_model(load_hv, s, a, theta_sys, theta_load, ctrl.L, ctrl.C);
        wf = 2*pi*ctrl.f_sensor;
        % with the sensor filters (ns = n + 2, else 0; new variables: code generation does not
        % let a variable change size)
        Ax = [A, zeros(n + 2, ns); wf*eye(ns, n + 2), -wf*eye(ns)];
        bx = [b; zeros(ns, 1)];
        E = expm([Ax, bx; zeros(1, nx + 1)]*Ts);
        Phi = E(1:nx, 1:nx);  Gam = E(1:nx, nx + 1);
        xm = Phi*xm + Gam;
        Pm = Phi*Pm*Phi.' + diag([ctrl.mkf_q.^2; zeros(ns, 1)]);
        % update with the measurements
        S = H*Pm*H.' + diag(ctrl.mkf_r.^2);
        K = (Pm*H.')/S;
        xm = xm + K*(zm - H*xm);
        Pm = (eye(nx) - K*H)*Pm;
        Pm = 0.5*(Pm + Pm.');
    end
    x_hat(1:n) = xm(1:n);  x_hat(n + 1) = xm(n + 1);  x_hat(n + 2) = xm(n + 2);
    % derivatives: differences of the estimates (they include the measurement corrections; the
    % model's own derivative would make the load identification regress on its own prediction)
    if started
        x_dot_hat(1:n + 2) = (x_hat(1:n + 2) - x_old(1:n + 2))/Ts;
    end
    x_hat(n + 3) = model_estimate_i_high(x_hat, duty_bot, duty_top, x_dot_hat(n + 2), ctrl.C, pwm_mode, load_hv, s);
    if started
        x_dot_hat(n + 3) = (x_hat(n + 3) - x_old(n + 3))/Ts;
    end
end

function [A, b] = mkf_model(load_hv, s, a, theta_sys, theta_load, L, C)
%MKF_MODEL Averaged model x' = A*x + b of the model-based Kalman filter,
%   x = [IL (n, control direction: s*IL measured, s = -1 in the buck mode); V_LV; V_HV],
%   a = fraction of the period each switch node is on HV, load current I_load = G*V_load + IDC,
%   theta_load = [G; IDC], the load on HV (load_hv) or LV. The power flows from the source to
%   the load, so the diode drop VD is in the high diode (while on HV) with the load on HV and
%   in the low diode (while on 0) with the load on LV. Measured current IL_m:
%   L*IL_m' = V_LV - a*V_HV - R_L*IL_m - a*VD (load on HV) or + (1 - a)*VD (load on LV)
%   (boost orientation: C*V_HV' = sum(a_i*IL_i) - I_load; buck orientation: C*V_LV' =
%   sum(IL_i) - I_load).
    n = numel(a);
    A = zeros(n + 2);  b = zeros(n + 2, 1);
    for i = 1:n
        R_L = theta_sys(i, 1);  VD = theta_sys(i, 2);
        A(i, i) = -R_L/L;
        if load_hv
            b(i) = (-s*a(i))*VD/L;
        else
            b(i) = (s*(1 - a(i)))*VD/L;
        end
        A(i, n + 1) = s/L;
        A(i, n + 2) = (-s*a(i))/L;
        if load_hv
            A(n + 2, i) = s*a(i)/C;            % leg current into HV: a*IL_m
        else
            A(n + 1, i) = -s/C;                % leg current into LV: -IL_m
        end
    end
    k = n + 1 + load_hv;                       % load side
    A(k, k) = A(k, k) - theta_load(1)/C;
    b(k) = b(k) - theta_load(2)/C;
end

function [F_hat, alpha_IL, il_win] = model_free_estimate(il_win, u_win, IL_hat, V_HV, theta_sys, ctrl, pwm_mode, started)
%MODEL_FREE_ESTIMATE F of IL_dot = F + alpha*u on the windows of IL (control direction) and of
%   the model's duty u (.mf_c_y, .mf_c_d); alpha .mf_alpha, or measured when NaN
%   (dIL_dot/du of the model, ModelFree_alpha_*).
    n = numel(IL_hat);
    if ~started
        il_win = repmat(IL_hat.', size(il_win, 1), 1);
    else
        il_win = [il_win(2:end, :); IL_hat.'];
    end
    alpha_IL = ctrl.mf_alpha*ones(n, 1);
    if isnan(ctrl.mf_alpha)
        if pwm_mode == 2
            alpha_IL = V_HV/ctrl.L*ones(n, 1);
        else
            alpha_IL = (V_HV + theta_sys(:, 2))/ctrl.L;
        end
    end
    F_hat = (ctrl.mf_c_y*il_win).' - alpha_IL.*(ctrl.mf_c_d*u_win).';
end

function [f0, g] = duty_model_free(F_hat, alpha_IL, err_I, ctrl, pwm_mode)
%DUTY_MODEL_FREE Model-free feedback linearization (generated controlLawModelFreeExpr):
%   u = (-F_hat + Kp_i*err_I + Ki_i*int_err_I)/alpha_IL, the model's duty (ModelFree_duty), the
%   switched IGBT; complementary: the low IGBT, duty_top = 1 - u. d = f0 + g*int_err_I.
    f0 = (-F_hat + ctrl.Kp_i*err_I)./alpha_IL;
    g = ctrl.Ki_i./alpha_IL.*ones(size(err_I));
    if pwm_mode == 2
        f0 = 1 - f0;
        g = -g;
    end
end

function u = model_duty(duty_bot, duty_top, pwm_mode)
%MODEL_DUTY The model's duty u (the switched IGBT, as p.d0): duty_top in the buck, duty_bot
%   otherwise (the low IGBT; complementary duty_bot = 1 - duty_top).
    u = duty_bot;
    if pwm_mode == 1
        u = duty_top;
    end
end
