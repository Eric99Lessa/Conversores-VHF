function [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est] = control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, ctrl)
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
%               complementary modes, the high one in the buck; the same in the
%               firmware (its complementary duty was the high IGBT's until 2026-12-16)
%   IL_ref      current reference per phase, in the control direction (see below)
%   LV, HV, IL  measurements after the sensors and the ADC; IL from LV to the switch node. One
%               column per reading, oldest first: one column with the firmware's burst; with the
%               DMA sampling (p.adc_mode = "DMA", simulation only) the block of the last ctrl.adc_block
%               readings of each channel (adc_read_states: their mean, or the block algebraic
%               estimator, ObserverMethod "BlockAlgebraic")
%   pwm_mode    the firmware's PWM mode (config.h PWM_MODE_*): 0 boost (low IGBTs), 1 buck
%               (high IGBTs), 2 complementary (both); workspace variable pwm_mode (converter_mode)
%   ctrl        controller settings (controller_settings, default: open loop):
%               .mode 0 open (duty_open), 1 PI (duty_cascade), 2 feedback linearization
%               (duty_fb_lin) (firmware CTRL_OPEN / CTRL_CASCADE / CTRL_FBLIN), 3 model-free
%               feedback linearization (duty_model_free, simulation only, DMA only: F of IL_dot =
%               F + alpha*u estimated on each phase's DMA block of the last period, .mf_blk_c_der,
%               minus alpha times the duty held over it; raw readings for F and the error;
%               alpha .mf_alpha, or from V_HV (the observer's when on) when NaN);
%               .Kp_i, .Ki_i, .L, .R_L, .VD, .C, .Ts, .int_method; the flags .observer
%               (.observer_method: 0 Kalman filter (firmware), 1 Savitzky-Golay, 2 algebraic
%               estimator: sliding windows, 4 model-based Kalman filter (.mkf_q, .mkf_r,
%               mkf_update), 5 block algebraic estimator (DMA blocks: value and derivative at the
%               control instant, .blk_c_val / .blk_c_der); 1, 2, 4, 5 simulation only; 3 was a
%               low-pass, removed 2026-12-05),
%               .plant_id (R_L, VD), .load_id (G, IDC) and their settings;
%               .load_hv (1: the load and its capacitor on HV, 0: on LV) and .ref_sign (the
%               reference IL_ref is given in the source -> load direction, the sign of the
%               results; the controller works on ref_sign*IL_ref, see below)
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
%   = d, complementary duty_bot = d and duty_top = 1 - d (d: the main switch, clamped to
%   [DUTY_MIN, DUTY_MAX]), written as they are (the simulation's dead-time compensation is the
%   block outside the Controller, dead_time_compensation). The models, the observer and the identification use these uncompensated duties,
%   through a = the fraction of the period the switch node is on HV (hv_fraction: firmware
%   1 - duty_bot in the boost, duty_top otherwise). Anti-windup as the firmware: the current
%   error is integrated only while the duty of the previous update is inside its limits.
%#codegen
    % ===== the firmware's own C code instead (ctrl.code = 1, simulate_converter ControllerCode="Firmware") =====
    % Firmware/main/control_step.c as a MEX (controller/firmware/firmware_control_task), called from here so the
    % Simulink Controller block and the CasADi loop run either code through this one function
    coder.extrinsic('firmware_control_task');
    if isfield(ctrl, 'code') && ctrl.code == 1
        n_ph = size(IL, 1);
        D_bot = zeros(n_ph, 1);  D_top = zeros(n_ph, 1); %#ok<PREALL> sizes of the extrinsic call's outputs
        x_est = zeros(n_ph + 3, 1);  x_dot_est = zeros(n_ph + 3, 1); %#ok<PREALL> (code generation)
        theta_load_est = zeros(2, 1);  theta_sys_est = zeros(n_ph, 2); %#ok<PREALL> (code generation)
        [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est] = ...
            firmware_control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, ctrl);
        return
    end

    % ===== config.h / types.h =====
    PWM_MODE_BUCK = 1;
    CTRL_OPEN = 0;
    CTRL_CASCADE = 1;
    CTRL_FBLIN = 2;
    CTRL_MODELFREE = 3;
    OBS_KALMAN = 0;
    OBS_MODEL_KALMAN = 4;
    OBS_BLOCK_ALG = 5;
    DUTY_MIN = 0.0;
    DUTY_MAX = 0.9;
    n = size(IL, 1);
    SIG_IL = 1:n;  SIG_V_LOW = n + 1;  SIG_V_HIGH = n + 2;  SIG_I_HIGH = n + 3;  SIG_COUNT = n + 3;
    Ts = ctrl.Ts;
    load_hv = ctrl.load_hv == 1;   % load (capacitor) on HV; power from the source to the load
    s = 1 - 2*(pwm_mode == PWM_MODE_BUCK);   % control direction: s*IL measured
    d_cmd = d_cmd(:);
    IL_ref = ctrl.ref_sign*IL_ref(:);   % source -> load direction -> control direction

    % ===== locals of the firmware task (persistent) =====
    persistent started duty_bot duty_top err_I_ant int_err_I IL_ref_f IL_ref_first closed
    persistent x_hat x_dot_hat x_pred x_dot_pred p11 p12 p22
    persistent theta_sys plant_id_state theta_load load_id_state
    persistent y_win xm Pm u_prev z_old    % simulation-only estimators
    if isempty(started)
        started = false;
        [duty_bot, duty_top] = switch_duties(d_cmd, pwm_mode);   % firmware: 0 (bumpless start here)
        err_I_ant = zeros(n, 1);  int_err_I = zeros(n, 1);
        IL_ref_f = IL_ref;
        IL_ref_first = IL_ref;  closed = ctrl.open_start == 0;   % open-loop start (below)
        x_hat = zeros(SIG_COUNT, 1);  x_dot_hat = zeros(SIG_COUNT, 1);
        x_pred = zeros(SIG_COUNT, 1);  x_dot_pred = zeros(SIG_COUNT, 1);
        p11 = ones(SIG_COUNT, 1);  p12 = zeros(SIG_COUNT, 1);  p22 = ones(SIG_COUNT, 1);
        theta_sys = repmat([ctrl.R_L, ctrl.VD], n, 1);
        plant_id_state = struct('m', zeros(n, 2), 'v', zeros(n, 2), 'step', 0);
        theta_load = zeros(2, 1);
        load_id_state = struct('m', zeros(2, 1), 'v', zeros(2, 1), 'step', 0, 'P', diag(ctrl.load_kf_p0.^2));
        y_win = zeros(size(ctrl.fir_coeffs, 2), SIG_COUNT);   % window of the samples, oldest first
        nx = n + 2 + (n + 2)*ctrl.mkf_sensor + 2*ctrl.mkf_gen + ctrl.mkf_var + (ctrl.mkf_load == 1);  % model-based Kalman filter
        xm = zeros(nx, 1);  Pm = eye(nx);
        z_old = zeros(SIG_COUNT, 1);               % last measurements (KF load balance)
        u_prev = model_duty(duty_bot, duty_top, pwm_mode);   % model-free: the duty held over the last DMA block
    end

    % ===== measurements =====
    [z, z_dot] = adc_read_states(IL, LV, HV, s, ctrl.blk_c_val, ctrl.blk_c_der);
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
    elseif ctrl.observer_method == OBS_BLOCK_ALG
        [x_hat, x_dot_hat] = block_alg_update(x_hat, z, z_dot, Ts, started);
    elseif use_mkf
        [x_hat, x_dot_hat, xm, Pm, theta_load] = mkf_update(xm, Pm, x_hat, x_dot_hat, z, z_old, duty_bot, duty_top, ...
            theta_sys, theta_load, ctrl, pwm_mode, load_hv, s, started);
    else
        [x_hat, x_dot_hat, y_win] = window_update(y_win, z, ctrl.fir_coeffs, started);
    end

    z_old = z;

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
    if (ctrl.load_id || (use_mkf && ctrl.mkf_load == 0)) && started   % on with the model-based filter's "LoadId"
        [theta_load, load_id_state] = load_id_update(load_id_state, theta_load, x_hat, x_dot_hat, ctrl, load_hv, s);
    end

    % ===== current error and its integral (anti-windup) =====
    IL_ctrl = x_hat(SIG_IL);
    if ctrl.mode == CTRL_MODELFREE
        IL_ctrl = z(SIG_IL);       % model-free: the raw current (the observer gives alpha only)
    end
    % open-loop start (ctrl.open_start, controller_settings OpenLoopStart, simulation only): until
    % the reference first changes the loop is open, the duty is d_cmd and the law tracks the
    % current (error 0, integrator preloaded below), so closing the loop then is bumpless.
    % Firmware: no such transfer yet
    closed = closed || any(IL_ref ~= IL_ref_first);
    if ~closed
        IL_ref = IL_ctrl;
        IL_ref_f = IL_ctrl;
    end
    % reference prefilter (simulation only; ctrl.ref_beta = 0: none): pole on the PI's zero
    IL_ref_f = ctrl.ref_beta*IL_ref_f + (1 - ctrl.ref_beta)*IL_ref;
    err_I = get_error(IL_ctrl, IL_ref_f);
    if ctrl.mode ~= CTRL_OPEN && started && closed
        for i = 1:n
            if integrator_free(duty_bot, duty_top, err_I(i), i, pwm_mode, DUTY_MIN, DUTY_MAX)
                int_err_I(i) = integrate_error_signal(int_err_I(i), err_I(i), err_I_ant(i), Ts, ctrl.int_method);
            end
        end
    end
    err_I_ant = err_I;

    % ===== model-free estimate (simulation only) =====
    [F_hat, alpha_IL] = model_free_estimate(u_prev, x_hat, theta_sys, ctrl, pwm_mode, s*IL);

    % ===== duty for the selected mode =====
    if ctrl.mode == CTRL_OPEN
        [duty_bot, duty_top] = duty_open(d_cmd, pwm_mode, DUTY_MIN, DUTY_MAX);
    else
        % the laws are affine in the integral of the error: d = f0 + g*int_err_I
        f0 = zeros(n, 1);  g = zeros(n, 1);
        if ctrl.mode == CTRL_CASCADE
            [f0, g] = duty_cascade(err_I, ctrl);
        elseif ctrl.mode == CTRL_FBLIN
            [f0, g] = duty_fb_lin(x_hat, ctrl, theta_sys, err_I, pwm_mode, load_hv, s);
            if ctrl.discrete_inv && started && closed   % not while the integrator is preloaded (open loop)
                % discrete-time inversion (Mode "FeedbackLinearizationDiscrete", simulation only):
                % correct the duty so that the averaged model over the hold gives IL(k+1) - IL(k) =
                % Ts*u_IL; kept as a shift of f0 (the law stays affine in the integral: anti-windup
                % and bumpless start unchanged)
                u_IL = ctrl.Kp_i*err_I + ctrl.Ki_i*int_err_I;
                d0 = f0 + g.*int_err_I;
                f0 = f0 + fblin_discrete_duty(d0, x_hat(SIG_IL) + Ts*u_IL, x_hat, theta_sys, theta_load, ...
                                              ctrl, pwm_mode, load_hv, s, DUTY_MIN, DUTY_MAX) - d0;
            end
        elseif ctrl.mode == CTRL_MODELFREE
            [f0, g] = duty_model_free(F_hat, alpha_IL, err_I, ctrl);
            if ctrl.discrete_inv && started && closed   % Mode "ModelFreeDiscrete": as the FL's, a shift of f0
                u_IL = ctrl.Kp_i*err_I + ctrl.Ki_i*int_err_I;
                d0 = f0 + g.*int_err_I;
                f0 = f0 + mf_discrete_duty(u_IL, F_hat, alpha_IL, u_prev, IL_ctrl, x_dot_hat(SIG_V_LOW + load_hv), ...
                                           ctrl, load_hv, s) - d0;
            end
        end
        d = f0 + g.*int_err_I;
        if ~started || ~closed
            % bumpless start / open loop before the first reference (simulation only): preload the
            % integrator so that the duty is d_cmd
            int_err_I = (d_cmd - f0)./g;
            d = d_cmd;
        end
        [duty_bot, duty_top] = switch_duties(clamp_val(d, DUTY_MIN, DUTY_MAX), pwm_mode);
    end

    % ===== update duty =====
    [D_bot, D_top] = pwm_update_duty(duty_bot, duty_top);
    u_prev = model_duty(duty_bot, duty_top, pwm_mode);   % applied until the next update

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

function ok = integrator_free(duty_bot, duty_top, err, i, pwm_mode, duty_min, duty_max)
%INTEGRATOR_FREE Anti-windup (control_step.c, conditional integration): the integral of phase i
%   stops only while the duty of the switch that is actually driven (top in the buck, bottom
%   otherwise) is at a limit and the error would push it further out (a larger duty raises IL in
%   every mode). Until 2026-12-10: d inside
%   (duty_min, duty_max) strictly, which froze the integral for good on a limit (duty 0 at start).
    d = model_duty(duty_bot(i), duty_top(i), pwm_mode);
    ok = ~((d >= duty_max && err > 0) || (d <= duty_min && err < 0));
end

function [duty_bot, duty_top] = switch_duties(d, pwm_mode)
%SWITCH_DUTIES The firmware's #if PWM_MODE assignment of the main switch's duty d (column)
%   (in duty_open, duty_cascade, duty_fb_lin): boost duty_bot = d; buck duty_top = d;
%   complementary duty_bot = d, duty_top = 1 - d (until 2026-12-16 duty_top = d); an unknown mode
%   keeps both at 0.
    duty_bot = zeros(size(d));
    duty_top = zeros(size(d));
    switch pwm_mode
        case 0
            duty_bot = d;
        case 1
            duty_top = d;
        case 2
            duty_bot = d;
            duty_top = 1 - duty_bot;
        otherwise
    end
end

function [duty_bot, duty_top] = duty_open(d_cmd, pwm_mode, duty_min, duty_max)
%DUTY_OPEN Open loop (control.c duty_open): the commanded duty, clamped.
    [duty_bot, duty_top] = switch_duties(clamp_val(d_cmd, duty_min, duty_max), pwm_mode);
end

function [f0, g] = duty_cascade(err_I, ctrl)
%DUTY_CASCADE PI of the phase currents (control.c duty_cascade, CTRL_CASCADE; generated
%   controlLawPICurrentExpr): main switch duty d = f0 + g*int_err_I.
%   Firmware: the gains are constants in duty_cascade (Kp_I, Ti_I), here ctrl.Kp_i, ctrl.Ki_i
%   (current_control_gains). Complementary: the low IGBT's duty, as the boost.
    f0 = ctrl.Kp_i*err_I;
    g = ctrl.Ki_i*ones(size(err_I));
end

function [f0, g] = duty_fb_lin(x_hat, ctrl, theta_sys, err_I, pwm_mode, load_hv, s)
%DUTY_FB_LIN Feedback linearization of the inductor currents (control.c duty_fb_lin, CTRL_FBLIN;
%   generated controlLawFeedbackLinearizationExpr): u_IL = Kp_i*err_I + Ki_i*int_err_I is the
%   imposed IL_dot; main switch duty d = f0 + g*int_err_I.
%   Firmware: u_IL = Kp_I*(err + int/Ti_I) with constant gains (the same law, Ki_i = Kp_I/Ti_I).
%   Leg model in the control direction (device_drops, every mode, with the devices' drops since
%   2026-12-15, #73; the complementary mode neglected VD until then):
%   L*IL_dot = s*(V_LV - a*V_HV) - (R_L + r0)*IL - v0 - a*((r1 - r0)*IL + v1 - v0), a the fraction of
%   the period the switch node is on HV, solved for a with IL_dot = u_IL:
%   a = (N - L*u_IL)/Den, N = s*V_LV - (R_L + r0)*IL - v0, Den = s*V_HV + (r1 - r0)*IL + v1 - v0;
%   d = a in the buck (high IGBT), 1 - a otherwise (low IGBT).
    n = numel(err_I);
    IL = x_hat(1:n);
    V_LV = x_hat(n + 1);
    V_HV = x_hat(n + 2);
    R_L = theta_sys(:, 1);
    [v0, r0, v1, r1] = device_drops(theta_sys(:, 2), ctrl, load_hv, s);
    N = s*V_LV - (R_L + r0).*IL - v0;
    den = s*V_HV + (r1 - r0).*IL + v1 - v0;
    f0 = (N - ctrl.L*ctrl.Kp_i*err_I)./den;
    g = -ctrl.L*ctrl.Ki_i./den;
    if pwm_mode ~= 1
        f0 = 1 - f0;
        g = -g;
    end
end

function [v0, r0, v1, r1] = device_drops(VD, ctrl, load_hv, s)
%DEVICE_DROPS The conducting devices' drop in the leg equation, control direction (#73, 2026-12-15):
%   L*IL_dot = s*(V_LV - a*V_HV) - R_L*IL - ((1 - a)*(v0 + r0*IL) + a*(v1 + r1*IL)), a the fraction
%   of the period the switch node is on HV. The power flows from the source to the load (load_hv:
%   LV -> HV): with the load on HV the node is on HV through the high diode (VD, ctrl.R_diode) and
%   on 0 through the low IGBT (ctrl.VI, ctrl.R_igbt); with the load on LV the high IGBT and the low
%   diode. The thresholds oppose the flow: k = s*(+1 load on HV, -1 on LV) gives their sign in the
%   control direction. VD per phase (theta_sys: nominal or identified); VI and the resistances
%   are known (the datasheet's, controller_settings).
    k = s*(2*load_hv - 1);
    one = ones(size(VD));
    if load_hv
        v1 = k*VD;              r1 = ctrl.R_diode*one;
        v0 = k*ctrl.VI*one;     r0 = ctrl.R_igbt*one;
    else
        v1 = k*ctrl.VI*one;     r1 = ctrl.R_igbt*one;
        v0 = k*VD;              r0 = ctrl.R_diode*one;
    end
end

function d = fblin_discrete_duty(d, IL_target, x_hat, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s, duty_min, duty_max)
%FBLIN_DISCRETE_DUTY Discrete-time inversion of feedback linearization (simulation only): the
%   main-switch duties d (one per phase) for which the averaged model (mkf_model, the model
%   Kalman's, exact over the hold with expm) started at the estimates x_hat predicts IL_target at
%   the next update. Newton from the continuous law's duty d, Jacobian by finite differences
%   (the phases couple through the load-side voltage), 2 iterations. The load current comes
%   from theta_load (the load identification: on with the model Kalman, else LoadID).
    n = numel(d);
    x0 = [x_hat(1:n); x_hat(n + 1); x_hat(n + 2)];
    h = 1e-4;
    for it = 1:2
        r = fblin_predict(d, x0, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s) - IL_target;
        J = zeros(n);
        for j = 1:n
            dj = d;  dj(j) = dj(j) + h;
            J(:, j) = (fblin_predict(dj, x0, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s) - IL_target - r)/h;
        end
        d = clamp_val(d - J\r, duty_min, duty_max);
    end
end

function IL = fblin_predict(d, x0, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s)
%FBLIN_PREDICT Phase currents of the averaged model one control period after x0 with the duties d held.
    n = numel(d);
    [duty_bot, duty_top] = switch_duties(d, pwm_mode);
    [A, b] = mkf_model(load_hv, s, hv_fraction(duty_bot, duty_top, pwm_mode), theta_sys, theta_load, ctrl.L, ctrl.C, ctrl);
    E = expm([A, b; zeros(1, n + 3)]*ctrl.Ts);
    x1 = E(1:n + 2, 1:n + 2)*x0 + E(1:n + 2, n + 3);
    IL = x1(1:n);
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

function [z, z_dot] = adc_read_states(IL, LV, HV, s, c_val, c_der)
%ADC_READ_STATES The samples [IL (control direction); V_LOW; V_HIGH; I_HIGH (0: not measured)]
%   (adc.c adc_read_states; here the ADC values are the arguments). One column per reading
%   (oldest first): the firmware's burst gives one. A DMA block (simulation only; Firmware: burst
%   only) gives c_val*block per channel, the block mean or the block algebraic estimate at the
%   control instant (controller_settings), and z_dot = c_der*block its derivative (0: not
%   estimated). Firmware: no blocks yet (adc.c reads a burst).
    n = size(IL, 1);
    Y = [s*IL; LV(:).'; HV(:).'];          % channel x reading
    z = zeros(n + 3, 1);
    z_dot = zeros(n + 3, 1);
    if size(Y, 2) == 1
        z(1:n + 2) = Y;
    else
        z(1:n + 2) = sum(c_val.*Y, 2);
        z_dot(1:n + 2) = sum(c_der.*Y, 2);
    end
end

function [D_bot, D_top] = pwm_update_duty(duty_bot, duty_top)
%PWM_UPDATE_DUTY The duties written to the PWM (pwm.c pwm_update_duty), as they are. The simulation's
%   dead-time compensation is outside the Controller (dead_time_compensation; until 2026-12-15 here).
    D_bot = duty_bot;
    D_top = duty_top;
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
%   V_id = [V_LV; V_HV] of the regression. The known device terms (IGBT threshold, switch
%   resistances: device_drops, #73) are taken out of y: the regression keeps R_L and VD.
%   Firmware (since 2026-12-10): the same, IL_dot of the observer, the load side fixed by PWM_MODE
%   (HV in Boost / complementary, LV in Buck), s = 1 (IL in the control direction), V_id = x_hat.
    state.step = state.step + 1;
    bc1 = 1 - ctrl.plant_beta1^(state.step*ctrl.Ts);
    bc2 = 1 - ctrl.plant_beta2^(state.step*ctrl.Ts);
    a = hv_fraction(duty_bot, duty_top, pwm_mode);
    [v0, r0, v1, r1] = device_drops(zeros(numel(a), 1), ctrl, load_hv, s);   % VD = 0: the known part only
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
        y = y - ((1 - a(i))*(v0(i) + r0(i)*x_hat(i)) + a(i)*(v1(i) + r1(i)*x_hat(i)));
        grad = compute_gradient_scalar(phi, y, theta_sys(i, :));
        [th, state.m(i, :), state.v(i, :)] = adam_update(theta_sys(i, :), state.m(i, :), state.v(i, :), grad, ...
            ctrl.plant_alpha, ctrl.plant_beta1, ctrl.plant_beta2, bc1, bc2);
        theta_sys(i, :) = clamp_val(th, ctrl.plant_min, ctrl.plant_max);
    end
end

function [theta_load, state] = load_id_update(state, theta_load, x_hat, x_dot_hat, ctrl, load_hv, s)
%LOAD_ID_UPDATE Identification of the load I_load = G*V_load + IDC, theta_load = [G; IDC], Adam on
%   the load current and its derivative (observer.c load_id_update); with .load_kf a Kalman filter
%   on the load-current row instead (parameters a random walk; simulation only).
%   On LV the load current is the current into LV from the legs, -sum(IL measured) = -s*sum(IL),
%   minus the capacitor's. Firmware (since 2026-12-10): the same, the load side fixed by PWM_MODE.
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
    if ctrl.load_kf
        % Kalman filter on the first row (simulation only; Firmware: Adam only): theta a random
        % walk, I_load = [V_load, 1]*theta + noise (the derivative row: see controller_settings)
        h = phi(1, :);
        P = state.P + diag(ctrl.load_kf_q.^2);
        K = (P*h.')/(h*P*h.' + ctrl.load_kf_r^2);
        th = theta_load + K*(I_load - h*theta_load);
        P = (eye(2) - K*h)*P;
        state.P = 0.5*(P + P.');
        theta_load = clamp_val(th, ctrl.load_min(:), ctrl.load_max(:));
        return
    end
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

function [x_hat, x_dot_hat] = block_alg_update(x_hat, z, z_dot, Ts, started)
%BLOCK_ALG_UPDATE Block algebraic estimator (DMA blocks, simulation only): the value and the
%   derivative of each measured signal at the control instant (adc_read_states); I_HIGH (not
%   measured, from the model) by backward difference, as raw_update.
    m = numel(z) - 1;
    x_dot_i = 0;
    if started
        x_dot_i = (z(end) - x_hat(end))/Ts;
    end
    x_hat = z;
    x_dot_hat = [z_dot(1:m); x_dot_i];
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

function [x_hat, x_dot_hat, xm, Pm, theta_load] = mkf_update(xm, Pm, x_hat, x_dot_hat, z, z_old, duty_bot, duty_top, theta_sys, theta_load, ctrl, pwm_mode, load_hv, s, started)
%MKF_UPDATE Model-based Kalman filter: one filter for x = [IL (control direction); V_LV; V_HV],
%   predicted with the averaged converter model (mkf_model) and the duty applied in the last
%   period, R_L and VD from theta_sys (nominal, or the plant identification), the load
%   I_load = G*V_load + IDC from the load identification (load_id_update, always on with this
%   filter, on the differences of the estimates; .mkf_load 0), or the load current as one more
%   state, a random walk (.mkf_load 1, no load identification), or the capacitor balance of the
%   measurements over the last period as a known input (.mkf_load 2, load_balance; on the
%   filter's own estimates it diverged: their derivative feeds its next prediction, 2026-12-08); the source voltage is a random walk.
%   Discretized exactly (expm) every period; measurements IL, V_LV, V_HV. With .mkf_sensor the
%   model also has the sensor RC filters (cutoff .f_sensor, as sensor_noise): the ADC measures
%   their outputs, n + 2 more states, so the filter does not mistake the sensor lag for a
%   change of the voltages. With .mkf_gen (a generator on LV, simulation only; Firmware: not in
%   control.c) the source side follows the rectifier's continuous-conduction average model
%   instead of a random walk: two more states, the bridge current i_g and the no-load voltage V0
%   (a random walk: it follows the speed), L_eq i_g' = V0 - R_eq i_g - V_LV with
%   R_eq = R0 + kR (V0 + 2 Vf) (the reactance grows with the speed), C_LV V_LV' = i_g - I_LV;
%   the product R_eq i_g is linearized at the estimate every period (extended Kalman filter).
%   Not modelled: the diodes' i_g >= 0 (pulse conduction below ~1.4 A) and the commutation modes
%   past I_sc/2 (~82 A; generation_system/docs). With .mkf_var (a variac on LV, its L left out; simulation
%   only) one more state, the amplitude A (a random walk: the variac position), and the bridge's
%   mean current I_g(V_LV, A) from the peak-charging curve (var_curve), C_LV V_LV' = I_g - I_LV,
%   linearized every period; the measurement noise of V_LV and of the currents includes the 360 Hz
%   ripple the curve gives (the currents': the bus ripple across L at 6 f).
%   Returns the observer's x_hat, x_dot_hat (as the other observers).
    n = numel(duty_bot);
    Ts = ctrl.Ts;
    ns = (n + 2)*ctrl.mkf_sensor;
    ng = 2*ctrl.mkf_gen + ctrl.mkf_var;
    nl = double(ctrl.mkf_load == 1);                             % load current state (RandomWalk)
    nx = n + 2 + ns + ng + nl;
    iI = nx;                                                     % load current (if nl)
    k_load = n + 1 + load_hv;                                    % load-side voltage
    iG = n + 2 + ns + 1;  iE = iG + 1;                           % generator states (if any)
    iA = iG;                                                     % variac amplitude (if any)
    q_src = ctrl.mkf_q_gen(1:2*ctrl.mkf_gen);
    if ctrl.mkf_var
        q_src = ctrl.mkf_q_gen(2);
    end
    r_meas = ctrl.mkf_r;
    H = [eye(n + 2)*(1 - ctrl.mkf_sensor), eye(n + 2, ns), zeros(n + 2, ng + nl)];   % measured states
    zm = [z(1:n); z(n + 1); z(n + 2)];
    a = hv_fraction(duty_bot, duty_top, pwm_mode);
    x_old = x_hat;
    if ~started
        % steady state: the sensor filters (if any) at the same values; load identification
        % started at the measured conductance (bumpless; the firmware starts at 0, at zero current)
        xm = [zm; zm(1:ns); zeros(ng + nl, 1)];
        Pm = diag([ctrl.mkf_r.^2; ctrl.mkf_r(1:ns).^2; ones(ng + nl, 1)]);
        if ctrl.mkf_gen
            % steady state: i_g = the current into the legs, V0 from V_LV = V0 - R_eq(V0) i_g
            i0 = max(s*sum(zm(1:n)), 0);
            xm(iG) = i0;
            xm(iE) = (zm(n + 1) + (ctrl.gen_R0 + ctrl.gen_kR*ctrl.gen_2Vf)*i0)/(1 - ctrl.gen_kR*i0);
        end
        if ctrl.mkf_var
            % steady state: A with V_LV + 2 Vf + R I = A phi(I/(C w A)), I = the current into the legs
            i0 = max(s*sum(zm(1:n)), 0);
            u = zm(n + 1) + ctrl.var_2Vf + ctrl.var_R*i0;
            A0 = u;
            for it = 1:20
                A0 = u/interp1(ctrl.var_s, ctrl.var_phi, min(i0/(ctrl.var_Cw*A0), 0.5));
            end
            xm(iA) = A0;
        end
        if load_hv
            I_load0 = s*sum(a.*zm(1:n));  V_load0 = zm(n + 2);
        else
            I_load0 = -s*sum(zm(1:n));  V_load0 = zm(n + 1);
        end
        theta_load = clamp_val([I_load0/V_load0; 0], ctrl.load_min(:), ctrl.load_max(:));
        if nl
            xm(iI) = I_load0;
        end
    else
        % predict from the last update with the duty applied since then
        % load current of the model: identified (G V + IDC), a state, or the balance of the
        % measurements over the last period (a known input)
        theta_m = theta_load;
        if ctrl.mkf_load == 1
            theta_m = zeros(2, 1);
        elseif ctrl.mkf_load == 2
            theta_m = [0; load_balance(z, (z - z_old)/Ts, a, ctrl.C, load_hv, s, n)];
        end
        [A, b] = mkf_model(load_hv, s, a, theta_sys, theta_m, ctrl.L, ctrl.C, ctrl);
        wf = 2*pi*ctrl.f_sensor;
        % with the sensor filters (ns = n + 2, else 0; new variables: code generation does not
        % let a variable change size)
        Ax = [A, zeros(n + 2, ns + ng + nl); wf*eye(ns, n + 2), -wf*eye(ns), zeros(ns, ng + nl); zeros(ng + nl, nx)];
        bx = [b; zeros(ns + ng + nl, 1)];
        if nl
            Ax(k_load, iI) = -1/ctrl.C;            % C V_load' = legs' current - I_load
        end
        if ctrl.mkf_gen
            % rectifier, linearized at the estimate: f = (V0 - R_eq(V0) i_g - V_LV)/L_eq
            ig = xm(iG);  E0 = xm(iE);
            R_eq = ctrl.gen_R0 + ctrl.gen_kR*(E0 + ctrl.gen_2Vf);
            Ax(iG, iG) = -R_eq/ctrl.gen_L;
            Ax(iG, iE) = (1 - ctrl.gen_kR*ig)/ctrl.gen_L;
            Ax(iG, n + 1) = -1/ctrl.gen_L;
            bx(iG) = ctrl.gen_kR*ig*E0/ctrl.gen_L;
            % LV bus: the bridge current in, the legs' current out (s*IL: LV -> switch node)
            Ax(n + 1, iG) = 1/ctrl.gen_C;
            Ax(n + 1, 1:n) = -s/ctrl.gen_C;
        end
        if ctrl.mkf_var
            % variac: I_g(V_LV, A) linearized at the estimate; the ripple of that point in V_LV's noise
            [I_g, dI_dV, dI_dA, pp] = var_curve(xm(n + 1), xm(iA), ctrl);
            Ax(n + 1, n + 1) = Ax(n + 1, n + 1) + dI_dV/ctrl.gen_C;
            Ax(n + 1, iA) = dI_dA/ctrl.gen_C;
            Ax(n + 1, 1:n) = -s/ctrl.gen_C;
            bx(n + 1) = bx(n + 1) + (I_g - dI_dV*xm(n + 1) - dI_dA*xm(iA))/ctrl.gen_C;
            r_meas(n + 1) = sqrt(r_meas(n + 1)^2 + pp^2/12);
            % the bus ripple drives the inductor currents: std (pp/sqrt(12))/(6 w L) per phase,
            % scaled by .var_ripple_I (ModelKalmanCurrentRipple)
            r_meas(1:n) = sqrt(r_meas(1:n).^2 + (ctrl.var_ripple_I*pp/sqrt(12)/(ctrl.var_w6*ctrl.L))^2);
        end
        E = expm([Ax, bx; zeros(1, nx + 1)]*Ts);
        Phi = E(1:nx, 1:nx);  Gam = E(1:nx, nx + 1);
        xm = Phi*xm + Gam;
        Pm = Phi*Pm*Phi.' + diag([ctrl.mkf_q.^2; zeros(ns, 1); q_src.^2; ctrl.mkf_load_q^2*ones(nl, 1)]);
        % update with the measurements
        S = H*Pm*H.' + diag(r_meas.^2);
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
    if nl && load_hv
        x_hat(n + 3) = xm(iI);                     % I_HIGH = the load current state
    elseif ctrl.mkf_load == 2 && load_hv && started
        x_hat(n + 3) = load_balance(z, (z - z_old)/Ts, a, ctrl.C, load_hv, s, n);   % the balance used
    end
    if started
        x_dot_hat(n + 3) = (x_hat(n + 3) - x_old(n + 3))/Ts;
    end
end

function I_load = load_balance(x_hat, x_dot_hat, a, C, load_hv, s, n)
%LOAD_BALANCE Load current from the load-side capacitor's balance on signals x_hat and their
%   derivatives x_dot_hat [IL (control direction); V_LV; V_HV]: load on HV sum(a.*IL_m) - C V_HV',
%   on LV -sum(IL_m) - C V_LV' (simulation only).
    if load_hv
        I_load = s*sum(a.*x_hat(1:n)) - C*x_dot_hat(n + 2);
    else
        I_load = -s*sum(x_hat(1:n)) - C*x_dot_hat(n + 1);
    end
end

function [I_g, dI_dV, dI_dA, pp] = var_curve(V, A, ctrl)
%VAR_CURVE Mean bridge current of an ideal 3-phase source (the variac) on the capacitor C at the
%   mean bus voltage V and amplitude A, the inverse of V + 2 Vf + R I = A phi(s), s = I/(C w A)
%   (tables ctrl.var_s, var_phi, var_psi from rectifier_peak_ideal; continuous conduction from
%   s = 1/2: phi = 3/pi), its slopes dI/dV, dI/dA and the bus ripple pp = A psi(s). Above the
%   peak (V + 2 Vf >= A) the diodes block: I_g = 0.
    u = V + ctrl.var_2Vf;
    sk = ctrl.var_s;  ph = ctrl.var_phi;  ps = ctrl.var_psi;
    h = A*ph - ctrl.var_R*ctrl.var_Cw*A*sk;          % u at each s (decreasing)
    m = numel(sk);
    if u >= h(1)
        I_g = 0;  dI_dV = 0;  dI_dA = 0;  pp = 0;
    elseif u <= h(m)
        I_g = (A*ph(m) - u)/ctrl.var_R;
        dI_dV = -1/ctrl.var_R;  dI_dA = ph(m)/ctrl.var_R;  pp = A*ps(m);
    else
        k = 1;
        while h(k + 1) > u
            k = k + 1;
        end
        t = (h(k) - u)/(h(k) - h(k + 1));
        sv = sk(k) + t*(sk(k + 1) - sk(k));
        dphi = (ph(k + 1) - ph(k))/(sk(k + 1) - sk(k));
        phv = ph(k) + t*(ph(k + 1) - ph(k));
        I_g = sv*ctrl.var_Cw*A;
        dG_dI = dphi/ctrl.var_Cw - ctrl.var_R;        % G(I, A) = A phi(I/(C w A)) - R I - u
        dI_dV = 1/dG_dI;
        dI_dA = -(phv - sv*dphi)/dG_dI;
        pp = A*(ps(k) + t*(ps(k + 1) - ps(k)));
    end
end

function [A, b] = mkf_model(load_hv, s, a, theta_sys, theta_load, L, C, ctrl)
%MKF_MODEL Averaged model x' = A*x + b of the model-based Kalman filter,
%   x = [IL (n, control direction: s*IL measured, s = -1 in the buck mode); V_LV; V_HV],
%   a = fraction of the period each switch node is on HV, load current I_load = G*V_load + IDC,
%   theta_load = [G; IDC], the load on HV (load_hv) or LV. The power flows from the source to
%   the load, so the diode drop VD is in the high diode (while on HV) with the load on HV and
%   in the low diode (while on 0) with the load on LV. Measured current IL_m:
%   L*IL_m' = V_LV - a*V_HV - R_L*IL_m - a*VD (load on HV) or + (1 - a)*VD (load on LV),
%   plus the IGBT's threshold and the switch resistances since 2026-12-15 (device_drops, #73)
%   (boost orientation: C*V_HV' = sum(a_i*IL_i) - I_load; buck orientation: C*V_LV' =
%   sum(IL_i) - I_load).
    n = numel(a);
    A = zeros(n + 2);  b = zeros(n + 2, 1);
    [v0, r0, v1, r1] = device_drops(theta_sys(:, 2), ctrl, load_hv, s);
    for i = 1:n
        R_L = theta_sys(i, 1);
        A(i, i) = -(R_L + (1 - a(i))*r0(i) + a(i)*r1(i))/L;       % device drops: device_drops (#73)
        b(i) = -((1 - a(i))*v0(i) + a(i)*v1(i))/L;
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

function [F_hat, alpha_IL] = model_free_estimate(u_prev, x_hat, theta_sys, ctrl, pwm_mode, IL_blk)
%MODEL_FREE_ESTIMATE F of IL_dot = F + alpha*u from each phase's DMA block of the last period
%   (IL_blk: phase x reading, control direction), all of it under the duty u_prev:
%   F_hat = .mf_blk_c_der*block - alpha*u_prev; alpha .mf_alpha, or measured when NaN
%   (dIL_dot/du of the model, ModelFree_alpha_*). Burst (one reading): F_hat = -alpha*u_prev
%   (the model-free law needs the DMA, controller_settings). .mf_f_model (diagnostic): F of the
%   averaged model from the observer's state (the terms of duty_fb_lin without u_IL).
    n = size(u_prev, 1);
    V_HV = x_hat(n + 2);
    alpha_IL = ctrl.mf_alpha*ones(n, 1);
    if isnan(ctrl.mf_alpha)
        if pwm_mode == 2
            alpha_IL = V_HV/ctrl.L*ones(n, 1);
        else
            alpha_IL = (V_HV + theta_sys(:, 2))/ctrl.L;
        end
    end
    F_hat = sum(ctrl.mf_blk_c_der.*IL_blk, 2) - alpha_IL.*u_prev;
    if ctrl.mf_f_model
        IL = x_hat(1:n);  V_LV = x_hat(n + 1);  R_L = theta_sys(:, 1);  VD = theta_sys(:, 2);
        if pwm_mode == 0          % boost: L IL_dot = V_LV - IL R_L - (1 - u)(V_HV + VD)
            F_hat = (V_LV - IL.*R_L - V_HV - VD)/ctrl.L;
        elseif pwm_mode == 1      % buck: L IL_dot = u (V_HV + VD) - VD - V_LV - IL R_L
            F_hat = -(VD + V_LV + IL.*R_L)/ctrl.L;
        else                      % complementary (VD neglected): L IL_dot = V_LV - IL R_L - (1 - u) V_HV
            F_hat = (V_LV - IL.*R_L - V_HV)/ctrl.L;
        end
    end
end

function [f0, g] = duty_model_free(F_hat, alpha_IL, err_I, ctrl)
%DUTY_MODEL_FREE Model-free feedback linearization (generated controlLawModelFreeExpr):
%   u = (-F_hat + Kp_i*err_I + Ki_i*int_err_I)/alpha_IL, the model's duty (ModelFree_duty), the
%   switched IGBT (complementary: the low IGBT). d = f0 + g*int_err_I.
    f0 = (-F_hat + ctrl.Kp_i*err_I)./alpha_IL;
    g = ctrl.Ki_i./alpha_IL.*ones(size(err_I));
end

function d = mf_discrete_duty(u_IL, F_hat, alpha_IL, u_prev, IL, V_dot, ctrl, load_hv, s)
%MF_DISCRETE_DUTY Model-free law inverted over the hold (Mode "ModelFreeDiscrete", simulation only).
%   With F constant IL_dot = F + alpha*u gives the same duty held or not; what changes from the last
%   hold (where F was measured) to the next is the load-side voltage V. Its mean moves by
%   dV = Ts*(V_dot + dV_dot/2), V_dot its measured slope over the last hold and dV_dot the change of
%   slope the new duty makes (load on HV: C*V' = s*sum(a.*IL) - I_load, a = 1 - u, so dV_dot =
%   -s*sum(Du.*IL)/C; load on LV: the duty is not in C*V', dV_dot = 0). Solved for Du = u - u_prev:
%   load on HV: alpha*Du - s*a/L*dV = u_IL - IL_dot_meas (linear for a given a: 2 passes);
%   load on LV: alpha*Du + s/L*dV = u_IL - IL_dot_meas. IL_dot_meas = F_hat + alpha*u_prev.
%   Uses L and C only: no load current, R_L or device drops. Returns the main switch's duty d.
    n = numel(u_prev);
    r = u_IL - (F_hat + alpha_IL.*u_prev);
    k = ctrl.Ts/ctrl.L;
    if load_hv
        Du = zeros(n, 1);
        for it = 1:2
            a = 1 - (u_prev + Du);
            Du = (diag(alpha_IL) + k/(2*ctrl.C)*a*IL.')\(r + s*k*a*V_dot);
        end
    else
        Du = (r - s*k*V_dot)./alpha_IL;
    end
    d = u_prev + Du;
end

function u = model_duty(duty_bot, duty_top, pwm_mode)
%MODEL_DUTY The model's duty u (the switched IGBT, as p.d0): duty_top in the buck, duty_bot
%   otherwise (the low IGBT; complementary duty_bot = 1 - duty_top).
    u = duty_bot;
    if pwm_mode == 1
        u = duty_top;
    end
end
