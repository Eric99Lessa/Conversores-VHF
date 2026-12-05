function ctrl = controller_settings(p, options)
%CONTROLLER_SETTINGS Settings of the Controller of simulink/interleaved_3ph_converter.slx.
%   ctrl = CONTROLLER_SETTINGS(p) is the open-loop controller (firmware duty_open), the
%   default of simulate_converter. CONTROLLER_SETTINGS(p, Mode="PI", Kp_i=.., Ki_i=..,
%   IL_ref=5) is a closed-loop current controller (Mode "PI" or "FeedbackLinearization",
%   firmware CTRL_CASCADE / CTRL_FBLIN); the gains come from the generated gain functions
%   of control_design (see current_control_test). Mode="ModelFree" (simulation only):
%   model-free feedback linearization (control_design/script_modelFree), the FL's gains;
%   F of IL_dot = F + alpha*d estimated on the last 2*ModelFreeWindow control periods
%   (default 25: 50 periods, 51 IL samples) with ModelFreeEstimator "Algebraic" or
%   "SavitzkyGolay" (modelFreeEstimatorCoeffs); alpha from the measured voltages
%   (ModelFreeAlpha="Measured") or fixed at the nominal V_HV (ModelFreeAlpha="Fixed",
%   ModelFreeVHV=V_HV). The reference is a profile,
%   ctrl.IL_ref_profile (profile_steps): the current of the initial steady state until the
%   first of t_ref (simulate_converter sets it, ctrl.IL_ref0, so the start is bumpless),
%   then IL_ref(k) per phase from t_ref(k) (+ T/2). Default one step at 20 ms; a staircase:
%   IL_ref=[10 14 16], t_ref=[0.02 0.04 0.06].
%
%   Model parameters of the laws and of the estimators: nominal values of p (p.L,
%   p.R_L, p.VD; C: the load-side capacitance). Observer and identification settings:
%   firmware calibration.h (R_MEAS, Q_VAL, Q_DOT, RL/VD limits) and observer.c (Adam).
%   Observer=true, PlantID=true, LoadID=true switch them on (firmware flags; all off by
%   default).
%   ObserverMethod chooses the observer (value + derivative of each signal):
%     "Kalman" (default, the firmware's), "SavitzkyGolay" or "AlgebraicEstimator" (sliding
%     window of 2*ObserverWindow + 1 samples, estimate at the newest sample;
%     observers/derivative_filters, savgol_coeffs (degree 1) / alg_est_coeffs; simulation
%     only, not in the firmware). ObserverWindow default 12 (SG_alg_est_filter_test).
%     "LowPass": first-order digital low-pass on every signal, alpha = 1 - exp(-2*pi*fc*T_ctrl);
%     cutoff LowPassCutoff (default 200 Hz) for the currents (IL, I_HIGH) and LowPassCutoffV
%     (default: LowPassCutoff) for the voltages (V_LOW, V_HIGH); derivative by backward
%     difference of the filtered value (simulation only).
%     "ModelKalman": one Kalman filter on the averaged converter model (control_task),
%     x = [IL; V_LV; V_HV], load current G*V_load + IDC from the load identification (Adam,
%     run with this filter even if LoadID is false). Process noise ModelKalmanQ = std per
%     update of [IL, source voltage, load-side voltage]; measurement noise from the ADC noise of p
%     (std of the averaged reading, p.var_*/p.adc_samples). ModelKalmanSensor (default true):
%     the model includes the sensor RC filters (p.f_sensor), measured by the ADC.

    arguments
        p (1,1) struct
        options.Mode (1,1) string {mustBeMember(options.Mode, ["Open", "PI", "FeedbackLinearization", "ModelFree"])} = "Open"
        options.ModelFreeEstimator (1,1) string {mustBeMember(options.ModelFreeEstimator, ["Algebraic", "SavitzkyGolay"])} = "Algebraic"
        options.ModelFreeWindow (1,1) double {mustBeInteger, mustBePositive} = 25
        options.ModelFreeAlpha (1,1) string {mustBeMember(options.ModelFreeAlpha, ["Measured", "Fixed"])} = "Measured"
        options.ModelFreeVHV (1,1) double = NaN
        options.Kp_i (1,1) double = 0
        options.Ki_i (1,1) double = 0
        options.IL_ref (1,:) double = 0
        options.t_ref (1,:) double = 0.02
        options.Observer (1,1) logical = false
        options.ObserverMethod (1,1) string {mustBeMember(options.ObserverMethod, ["Kalman", "SavitzkyGolay", "AlgebraicEstimator", "LowPass", "ModelKalman"])} = "Kalman"
        options.ObserverWindow (1,1) double {mustBeInteger, mustBePositive} = 12
        options.LowPassCutoff (1,1) double {mustBePositive} = 200
        options.LowPassCutoffV (1,1) double = NaN
        options.ModelKalmanQ (1,3) double {mustBeNonnegative} = [0.05, 0.0005, 0.01]
        options.ModelKalmanSensor (1,1) logical = true
        options.PlantID (1,1) logical = false
        options.LoadID (1,1) logical = false
    end

    modes = dictionary("Open", 0, "PI", 1, "FeedbackLinearization", 2, "ModelFree", 3);   % firmware control_mode_t (3: simulation only)
    ctrl.name = char(options.Mode);   % char: the struct is a parameter of a MATLAB Function block
    ctrl.mode = modes(options.Mode);
    ctrl.Kp_i = options.Kp_i;
    ctrl.Ki_i = options.Ki_i;
    assert(numel(options.IL_ref) == numel(options.t_ref), "controller_settings: one t_ref per IL_ref.");
    ctrl.IL_ref0 = NaN;            % set by simulate_converter (current of the initial state)
    ctrl.IL_ref_profile = profile_steps(p, NaN, options.t_ref, options.IL_ref(:));   % v(1) = IL_ref0

    % Model (nominal) and control period
    ctrl.L = p.L;
    ctrl.R_L = p.R_L;
    ctrl.VD = p.VD;
    ctrl.C = load_capacitance(p);
    % Connections: the load (its capacitor) on HV or LV, and the sign that converts the
    % reference (source -> load direction, as the results) to the controller's direction
    % (measured LV -> switch node, flipped in the buck mode as the firmware): -1 only for the
    % complementary mode with the source on HV (simulation only)
    [~, load_side] = bus_sides(p);
    ctrl.load_hv = double(load_side == "HV");
    mode = converter_mode(p);
    ctrl.ref_sign = (1 - 2*(mode.pwm_mode == 1))*gssam_leg(p).i_dir;
    ctrl.Ts = p.T_ctrl;
    ctrl.int_method = 2;           % INT_METHOD_TUSTIN (config.h)

    % Observer per signal [IL1..ILn, V_LOW, V_HIGH, I_HIGH]
    n_sig = p.n_phases + 3;
    ctrl.observer = options.Observer;
    methods = dictionary("Kalman", 0, "SavitzkyGolay", 1, "AlgebraicEstimator", 2, "LowPass", 3, ...
                         "ModelKalman", 4);
    ctrl.observer_name = char(options.ObserverMethod);
    ctrl.observer_method = methods(options.ObserverMethod);
    % Window estimators: [value; derivative] = fir_coeffs*window (window oldest first)
    m = options.ObserverWindow;
    switch options.ObserverMethod
        case "SavitzkyGolay"
            [c_val, c_der] = savgol_coeffs(m, 1, m, p.T_ctrl);
        case "AlgebraicEstimator"
            [c_val, c_der] = alg_est_coeffs(m, 2*m*p.T_ctrl, p.T_ctrl);
        otherwise
            c_val = zeros(1, 2*m + 1);  c_der = c_val;      % not used
    end
    ctrl.fir_coeffs = [c_val; c_der];
    % Model-free law: F_hat = mf_c_y*IL_window - alpha*(mf_c_d*duty_window); alpha NaN: measured
    [ctrl.mf_c_y, ctrl.mf_c_d] = modelFreeEstimatorCoeffs(options.ModelFreeEstimator, options.ModelFreeWindow, p.T_ctrl);
    ctrl.mf_alpha = NaN;
    if options.ModelFreeAlpha == "Fixed"
        assert(~isnan(options.ModelFreeVHV), "controller_settings: ModelFreeAlpha=""Fixed"" needs ModelFreeVHV.");
        if p.converter == "Bidirectional"
            ctrl.mf_alpha = ModelFree_alpha_Bidirectional(p.L, p.VD, options.ModelFreeVHV);
        else
            ctrl.mf_alpha = ModelFree_alpha_Boost_Buck(p.L, p.VD, options.ModelFreeVHV);
        end
    end
    % Low-pass per signal [IL1..ILn, V_LOW, V_HIGH, I_HIGH]: y[k] = y[k-1] + lpf_alpha.*(z[k] - y[k-1])
    fc_V = options.LowPassCutoffV;
    if isnan(fc_V)
        fc_V = options.LowPassCutoff;
    end
    ctrl.lpf_fc = [options.LowPassCutoff*ones(p.n_phases, 1); fc_V; fc_V; options.LowPassCutoff];
    ctrl.lpf_alpha = 1 - exp(-2*pi*ctrl.lpf_fc*p.T_ctrl);
    % Model-based Kalman filter: process noise of [IL (n); V_LV; V_HV] and measurement
    % noise of [IL (n); V_LV; V_HV] (std per update)
    q = options.ModelKalmanQ;
    [source_side, ~] = bus_sides(p);
    q_V = [q(3), q(3)];  q_V(1 + (source_side == "HV")) = q(2);   % [LV, HV]
    ctrl.mkf_q = [q(1)*ones(p.n_phases, 1); q_V(:)];
    ctrl.mkf_sensor = options.ModelKalmanSensor;
    ctrl.f_sensor = p.f_sensor;
    r_min = 1e-3;                  % floor: no ADC noise would make the filter trust the samples blindly
    ctrl.mkf_r = max(r_min, sqrt([p.var_IL*ones(p.n_phases, 1); p.var_LV; p.var_HV]/p.adc_samples));
    % Kalman filter (calibration.h)
    ctrl.R_meas = 0.01*ones(n_sig, 1);
    ctrl.Q_val = 1e-4*ones(n_sig, 1);
    ctrl.Q_dot = ones(n_sig, 1);

    % Plant identification [R_L, VD] (observer.c, calibration.h)
    ctrl.plant_id = options.PlantID;
    % 10x the first firmware rates (0.08, 0.1): at those VD was still converging after 30 s
    % (CasADi and GSSAM 30 s runs, README); observer.c has the same since 2026-12-01
    ctrl.plant_alpha = [0.8, 1.0]*p.T_ctrl;
    ctrl.plant_beta1 = 0.94;
    ctrl.plant_beta2 = 0.999;
    ctrl.plant_min = [0.001, 0.7];
    ctrl.plant_max = [1.0, 2.0];

    % Load identification [G, IDC] (observer.c, calibration.h)
    ctrl.load_id = options.LoadID;
    ctrl.load_alpha = [0.1, 10.0]*p.T_ctrl;   % observer.c (recalibrated 2026-12-01, were [1, 100])
    ctrl.load_beta1 = 0.94;
    ctrl.load_beta2 = 0.99;
    ctrl.load_w = [1.0, 0.0003];
    ctrl.load_min = [0, 0];
    ctrl.load_max = [2.0, 150.0];
end
