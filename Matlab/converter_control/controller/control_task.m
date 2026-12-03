function [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est] = control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, t_dead, T_pwm, ctrl)
%CONTROL_TASK One update of the converter controller, written as the firmware control task (control.c).
%   The code of the Controller > Control logic block of simulink/interleaved_3ph_converter.slx
%   (the block only calls this function) and of the CasADi simulation
%   (simulate_converter, Plant="CasADi"), so both run the same algorithm.
%   It keeps its state in persistent variables (static in the firmware): run
%   "clear control_task" before a new simulation outside Simulink.
%   x_est, x_dot_est: the observer's estimates (value, derivative) of [IL (control
%   direction); V_LOW; V_HIGH; I_HIGH] (optional outputs, for tests); theta_load_est: the
%   identified load [G; IDC]; theta_sys_est: the identified plant [R_L, VD] per phase.
%   d_cmd       duty per phase of the main switch (open loop; also the initial duty of the
%               closed-loop modes: bumpless start)
%   IL_ref      current reference per phase, in the control direction (see below)
%   LV, HV, IL  measurements after the sensors and the ADC; IL from LV to the switch node
%   pwm_mode    0 boost, 1 buck, 2 complementary in the boost orientation (firmware config.h
%               PWM_MODE_*), 3 complementary in the buck orientation (simulation only: no
%               firmware mode); workspace variable pwm_mode (converter_mode)
%   ctrl        controller settings (simulate_converter, default: open loop):
%               .mode 0 open (duty_open), 1 PI, 2 feedback linearization (firmware
%               CTRL_OPEN / CTRL_CASCADE (a PI of the currents) / CTRL_FBLIN);
%               .Kp_i, .Ki_i, .L, .R_L, .VD, .C, .Ts, .int_method; the flags .observer
%               (.observer_method: 0 Kalman filter (firmware), 1 Savitzky-Golay, 2 algebraic
%               estimator: sliding windows, 3 first-order low-pass (.lpf_alpha, per signal),
%               4 model-based Kalman filter (.mkf_q, .mkf_r, see below); 1-4 simulation only),
%               .plant_id (R_L, VD), .load_id (G, IDC) and their settings
%   t_dead, T_pwm  dead time and PWM period (parameters, as MCPWM)
%
%   Orientation: boost (modes 0, 2: source on LV, load on HV) or buck (1, 3: source on HV,
%   load on LV). Control direction of the currents: boost orientation IL as measured; buck
%   orientation -IL (switch node -> LV, toward the load), the sign of the GSSAM buck states.
%   Duty of the main switch d: boost D_bot = d, D_top = 0; buck D_top = d, D_bot = 0;
%   complementary (2, 3) D_top = d - sign(IL)*t_dead/T_pwm (dead-time compensation,
%   simulation only, not in the firmware yet), D_bot = 1 - D_top. Clamped to [DUTY_MIN,
%   DUTY_MAX]. The models below use a = the fraction of the period the switch node is on
%   HV: 1 - d in the boost, d (= d_top) otherwise (firmware: 1 - duty_bot).
%   Anti-windup as the firmware: the current error is integrated only while the duty of
%   the previous update is inside its limits. The laws are in current_control_duty.
%   The models, the observer and the identification use the uncompensated duty.
%   Differences from the firmware: the plant ID regresses on the observer's derivative
%   (the firmware uses the model's own derivative, which makes its residual zero), and
%   with the observer off the derivatives are backward differences.
%   Model-based Kalman filter (observer_method 4): one filter for x = [IL (control direction);
%   V_LV; V_HV], predicted with the averaged converter model and the duty applied in the last
%   period (boost orientation: L*IL_i' = V_LV - R_L*IL_i - a_i*(V_HV + VD),
%   C*V_HV' = sum(a_i*IL_i) - I_load; buck orientation: L*IL_i' = a_i*V_HV - R_L*IL_i
%   - (1 - a_i)*VD - V_LV, C*V_LV' = sum(IL_i) - I_load), R_L and VD from theta_sys (nominal,
%   or the plant identification), the load I_load = G*V_load + IDC from the load
%   identification (Adam, as the firmware's load_id_update; it runs whenever this filter is
%   on, on the differences of the estimates); the source voltage is a random walk.
%   Discretized exactly (expm) every period; measurements IL, V_LV, V_HV. With .mkf_sensor the
%   model also has the sensor RC filters (cutoff .f_sensor, as sensor_noise): the ADC measures
%   their outputs, n + 2 more states, so the filter does not mistake the sensor lag for a
%   change of the voltages.
%#codegen
    % ===== config.h / types.h =====
    PWM_MODE_BOOST = 0;
    PWM_MODE_BUCK = 1;
    PWM_MODE_COMPLEMENTARY = 2;
    PWM_MODE_COMPLEMENTARY_BUCK = 3;    % simulation only
    CTRL_OPEN = 0;
    INT_METHOD_FORWARD = 0;
    INT_METHOD_BACKWARD = 1;
    OBS_KALMAN = 0;
    OBS_LOWPASS = 3;
    OBS_MODEL_KALMAN = 4;
    DUTY_MIN = 0.0;
    DUTY_MAX = 0.7;
    n = numel(IL);
    SIG_IL = 1:n;  SIG_V_LOW = n + 1;  SIG_V_HIGH = n + 2;  SIG_I_HIGH = n + 3;  SIG_COUNT = n + 3;
    Ts = ctrl.Ts;
    boost_side = pwm_mode == PWM_MODE_BOOST || pwm_mode == PWM_MODE_COMPLEMENTARY;   % load on HV
    a_boost = double(pwm_mode == PWM_MODE_BOOST);
    hv_frac = @(d) a_boost + (1 - 2*a_boost)*d;   % a: fraction of the period on HV (boost 1 - d, else d)

    % ===== state kept between updates (static in the firmware) =====
    persistent started duty_ant int_err_I err_I_ant x_hat x_dot_hat x_pred x_dot_pred p11 p12 p22
    persistent theta_sys plant_m plant_v plant_step theta_load load_m load_v load_step y_win
    persistent xm Pm
    if isempty(started)
        started = false;
        duty_ant = d_cmd(:);
        int_err_I = zeros(n, 1);  err_I_ant = zeros(n, 1);
        x_hat = zeros(SIG_COUNT, 1);  x_dot_hat = zeros(SIG_COUNT, 1);
        x_pred = zeros(SIG_COUNT, 1);  x_dot_pred = zeros(SIG_COUNT, 1);
        p11 = ones(SIG_COUNT, 1);  p12 = zeros(SIG_COUNT, 1);  p22 = ones(SIG_COUNT, 1);
        theta_sys = repmat([ctrl.R_L, ctrl.VD], n, 1);
        plant_m = zeros(n, 2);  plant_v = zeros(n, 2);  plant_step = 0;
        theta_load = zeros(2, 1);  load_m = zeros(2, 1);  load_v = zeros(2, 1);  load_step = 0;
        y_win = zeros(size(ctrl.fir_coeffs, 2), SIG_COUNT);   % window of the samples, oldest first
        nx = n + 2 + (n + 2)*ctrl.mkf_sensor;                  % model-based Kalman filter
        xm = zeros(nx, 1);  Pm = eye(nx);
    end

    % ===== measurements (control direction) =====
    s = 1;
    if ~boost_side
        s = -1;
    end
    z = zeros(SIG_COUNT, 1);
    z(SIG_IL) = s*IL(:);
    z(SIG_V_LOW) = LV;
    z(SIG_V_HIGH) = HV;
    % I_HIGH is not measured: estimated from the model (model_estimate_i_high)
    if boost_side
        z(SIG_I_HIGH) = sum(x_hat(SIG_IL).*hv_frac(duty_ant)) - ctrl.C*x_dot_hat(SIG_V_HIGH);
    else
        z(SIG_I_HIGH) = sum(x_hat(SIG_IL).*duty_ant);
    end

    % ===== observer (value + derivative per signal) =====
    use_mkf = ctrl.observer && ctrl.observer_method == OBS_MODEL_KALMAN;
    if use_mkf
        % model-based Kalman filter, x = [IL; V_LV; V_HV] (n + 2) [+ the sensor filter outputs
        % of IL, V_LV, V_HV (n + 2)], measurements n + 2; load I_load = G*V_load + IDC with
        % [G, IDC] = theta_load of the load identification (Adam, below)
        ns = (n + 2)*ctrl.mkf_sensor;
        nx = n + 2 + ns;
        H = [eye(n + 2)*(1 - ctrl.mkf_sensor), eye(n + 2, ns)];   % measured states
        zm = [z(SIG_IL); z(SIG_V_LOW); z(SIG_V_HIGH)];
        x_old = x_hat;
        if ~started
            % steady state: the sensor filters (if any) at the same values; load
            % identification started at the measured conductance (bumpless; the firmware
            % starts at 0, at zero current)
            xm = [zm; zm(1:ns)];
            Pm = diag([ctrl.mkf_r.^2; ctrl.mkf_r(1:ns).^2]);
            if boost_side
                I_load0 = sum(hv_frac(duty_ant).*zm(1:n));  V_load0 = zm(n + 2);
            else
                I_load0 = sum(zm(1:n));  V_load0 = zm(n + 1);
            end
            theta_load = min(max([I_load0/V_load0; 0], ctrl.load_min(:)), ctrl.load_max(:));
        else
            % predict from the last update with the duty applied since then
            [A, b] = mkf_model(boost_side, hv_frac(duty_ant), theta_sys, theta_load, ctrl.L, ctrl.C);
            wf = 2*pi*ctrl.f_sensor;
            % with the sensor filters (ns = n + 2, else 0; new variables: code generation
            % does not let a variable change size)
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
        x_hat(SIG_IL) = xm(1:n);  x_hat(SIG_V_LOW) = xm(n + 1);  x_hat(SIG_V_HIGH) = xm(n + 2);
        % derivatives: differences of the estimates (they include the measurement
        % corrections; the model's own derivative would make the load identification
        % regress on its own prediction)
        if started
            x_dot_hat(1:n + 2) = (x_hat(1:n + 2) - x_old(1:n + 2))/Ts;
        end
        % HV-side current: boost the load current (firmware model_estimate_i_high), buck the
        % source current
        if boost_side
            x_hat(SIG_I_HIGH) = sum(hv_frac(duty_ant).*x_hat(SIG_IL)) - ctrl.C*x_dot_hat(SIG_V_HIGH);
        else
            x_hat(SIG_I_HIGH) = sum(duty_ant.*x_hat(SIG_IL));
        end
        if started
            x_dot_hat(SIG_I_HIGH) = (x_hat(SIG_I_HIGH) - x_old(SIG_I_HIGH))/Ts;
        end
    elseif ctrl.observer && ctrl.observer_method == OBS_LOWPASS
        % first-order low-pass on every signal, y[k] = y[k-1] + alpha*(z[k] - y[k-1]),
        % starting at the first sample; derivative: backward difference of the filtered value
        if ~started
            x_hat = z;
        else
            x_new = x_hat + ctrl.lpf_alpha.*(z - x_hat);
            x_dot_hat = (x_new - x_hat)/Ts;
            x_hat = x_new;
        end
    elseif ctrl.observer && ctrl.observer_method ~= OBS_KALMAN
        % Savitzky-Golay / algebraic estimator: fixed coefficients on a sliding window
        % (filled with the first sample at the start: the converter starts in steady state)
        if ~started
            y_win = repmat(z.', size(y_win, 1), 1);
        else
            y_win = [y_win(2:end, :); z.'];
        end
        est = ctrl.fir_coeffs*y_win;
        x_hat = est(1, :).';
        x_dot_hat = est(2, :).';
    elseif ctrl.observer
        % Kalman filter (firmware observer.c)
        if ~started
            x_pred = z;
        end
        innov = z - x_pred;
        S = p11 + ctrl.R_meas;
        k1 = p11./S;  k2 = p12./S;
        x_hat = x_pred + k1.*innov;
        x_dot_hat = x_dot_pred + k2.*innov;
        p22 = p22 - k2.*p12;
        p12 = p12 - k1.*p12;
        p11 = p11 - k1.*p11;
    else
        if started
            x_dot_hat = (z - x_hat)/Ts;
        end
        x_hat = z;
    end
    IL_hat = x_hat(SIG_IL);
    V_LV = x_hat(SIG_V_LOW);
    V_HV = x_hat(SIG_V_HIGH);

    % ===== plant identification (R_L, VD per phase, Adam) =====
    if ctrl.plant_id && started
        plant_step = plant_step + 1;
        bc1 = 1 - ctrl.plant_beta1^(plant_step*Ts);
        bc2 = 1 - ctrl.plant_beta2^(plant_step*Ts);
        % voltages of the regression: the observer's estimates, except with the model-based
        % filter, whose voltages depend on theta_sys itself (it would regress on its own
        % prediction and drift): there the measured voltages
        V_LV_id = V_LV;  V_HV_id = V_HV;
        if use_mkf
            V_LV_id = z(SIG_V_LOW);  V_HV_id = z(SIG_V_HIGH);
        end
        for i = 1:n
            IL_dot = x_dot_hat(SIG_IL(i));
            a = hv_frac(duty_ant(i));
            if boost_side
                % L*IL_dot = V_LV - (V_HV + VD)*a - R_L*IL
                phi = [IL_hat(i), a];
                y = V_LV_id - V_HV_id*a - ctrl.L*IL_dot;
            else
                % L*IL_dot = V_HV*a - VD*(1 - a) - R_L*IL - V_LV
                phi = [IL_hat(i), 1 - a];
                y = V_HV_id*a - V_LV_id - ctrl.L*IL_dot;
            end
            grad = (y - phi*theta_sys(i, :).')*phi;
            [th, plant_m(i, :), plant_v(i, :)] = adam_update(theta_sys(i, :), plant_m(i, :), plant_v(i, :), grad, ...
                ctrl.plant_alpha, ctrl.plant_beta1, ctrl.plant_beta2, bc1, bc2);
            theta_sys(i, :) = min(max(th, ctrl.plant_min), ctrl.plant_max);
        end
    end

    % ===== load identification (G, IDC: I_load = G*V_load + IDC, Adam) =====
    if (ctrl.load_id || use_mkf) && started
        load_step = load_step + 1;
        bc1 = 1 - ctrl.load_beta1^(load_step*Ts);
        bc2 = 1 - ctrl.load_beta2^(load_step*Ts);
        if boost_side
            V_load = V_HV;  V_load_dot = x_dot_hat(SIG_V_HIGH);
            I_load = x_hat(SIG_I_HIGH);  I_load_dot = x_dot_hat(SIG_I_HIGH);
        else
            V_load = V_LV;  V_load_dot = x_dot_hat(SIG_V_LOW);
            I_load = sum(IL_hat) - ctrl.C*V_load_dot;  I_load_dot = sum(x_dot_hat(SIG_IL));
        end
        phi = [V_load, 1; V_load_dot, 0];
        res = [I_load; I_load_dot] - phi*theta_load;
        grad = (phi.'*(ctrl.load_w(:).*res)).';
        [th, m_row, v_row] = adam_update(theta_load.', load_m.', load_v.', grad, ...
            ctrl.load_alpha, ctrl.load_beta1, ctrl.load_beta2, bc1, bc2);
        load_m = m_row.';  load_v = v_row.';
        theta_load = min(max(th.', ctrl.load_min(:)), ctrl.load_max(:));
    end

    % ===== current error and its integral (anti-windup) =====
    err_I = IL_ref(:) - IL_hat;
    if ctrl.mode ~= CTRL_OPEN && started
        for i = 1:n
            if duty_ant(i) > DUTY_MIN && duty_ant(i) < DUTY_MAX
                if ctrl.int_method == INT_METHOD_FORWARD
                    int_err_I(i) = int_err_I(i) + Ts*err_I_ant(i);
                elseif ctrl.int_method == INT_METHOD_BACKWARD
                    int_err_I(i) = int_err_I(i) + Ts*err_I(i);
                else % INT_METHOD_TUSTIN
                    int_err_I(i) = int_err_I(i) + 0.5*Ts*(err_I(i) + err_I_ant(i));
                end
            end
        end
    end
    err_I_ant = err_I;

    % ===== duty of the main switch for the selected mode =====
    if ctrl.mode == CTRL_OPEN
        d = d_cmd(:);
    else
        [d, f0, g] = current_control_duty(ctrl.mode, pwm_mode, IL_hat, IL_ref(:), int_err_I, ...
                                          V_LV, V_HV, theta_sys, ctrl);
        if ~started
            % bumpless start: preload the integrator so that the first duty is d_cmd
            int_err_I = (d_cmd(:) - f0)./g;
            d = d_cmd(:);
        end
    end
    d = min(max(d, DUTY_MIN), DUTY_MAX);

    D_bot = zeros(n, 1);
    D_top = zeros(n, 1);
    switch pwm_mode
        case PWM_MODE_BOOST
            D_bot = d;
        case PWM_MODE_BUCK
            D_top = d;
        case {PWM_MODE_COMPLEMENTARY, PWM_MODE_COMPLEMENTARY_BUCK}
            D_top = d - sign(IL(:))*t_dead/T_pwm;   % dead-time compensation (measured IL sign)
            D_top = min(max(D_top, DUTY_MIN), DUTY_MAX);
            D_bot = 1 - D_top;
        otherwise
            % unknown mode: both switches off (as the firmware default)
    end
    duty_ant = d;

    % ===== observer prediction (Kalman) =====
    if ctrl.observer && ctrl.observer_method == OBS_KALMAN
        x_dot_pred = x_dot_hat;
        x_pred = x_hat + Ts*x_dot_hat;
        p11 = p11 + 2*Ts*p12 + p22*Ts^2 + ctrl.Q_val;
        p12 = p12 + Ts*p22;
        p22 = p22 + ctrl.Q_dot;
    end
    started = true;
    x_est = x_hat;
    x_dot_est = x_dot_hat;
    theta_load_est = theta_load;
    theta_sys_est = theta_sys;
end

function [A, b] = mkf_model(boost_side, a, theta_sys, theta_load, L, C)
%MKF_MODEL Averaged model x' = A*x + b of the model-based Kalman filter,
%   x = [IL (n, control direction); V_LV; V_HV], a = fraction of the period each switch node
%   is on HV, load current I_load = G*V_load + IDC, theta_load = [G; IDC]. The diode drop VD
%   is in the device that conducts toward the load: the high diode in the boost orientation
%   (while on HV), the low diode in the buck orientation (while on 0).
    n = numel(a);
    A = zeros(n + 2);  b = zeros(n + 2, 1);
    for i = 1:n
        R_L = theta_sys(i, 1);  VD = theta_sys(i, 2);
        A(i, i) = -R_L/L;
        if boost_side         % IL from LV to the switch node, load on HV
            b(i) = -a(i)*VD/L;
            A(i, n + 1) = 1/L;
            A(i, n + 2) = -a(i)/L;
            A(n + 2, i) = a(i)/C;
        else                  % IL toward the load (LV)
            b(i) = -(1 - a(i))*VD/L;
            A(i, n + 2) = a(i)/L;
            A(i, n + 1) = -1/L;
            A(n + 1, i) = 1/C;
        end
    end
    k = n + 1 + boost_side;                % load side: HV in the boost orientation, LV otherwise
    A(k, k) = A(k, k) - theta_load(1)/C;
    b(k) = b(k) - theta_load(2)/C;
end

function [theta, m, v] = adam_update(theta, m, v, grad, alpha, beta1, beta2, bc1, bc2)
%ADAM_UPDATE One Adam step (optim.c adam_update; theta moves along +grad of the residual).
    eps = 1e-8;
    m = beta1*m + (1 - beta1)*grad;
    v = beta2*v + (1 - beta2)*(grad - m).^2;
    theta = theta + alpha.*(m/bc1)./(sqrt(v/bc2) + eps);
end
