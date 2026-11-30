function ctrl = controller_settings(p, options)
%CONTROLLER_SETTINGS Settings of the Controller of simulink/interleaved_3ph_converter.slx.
%   ctrl = CONTROLLER_SETTINGS(p) is the open-loop controller (firmware duty_open), the
%   default of simulate_switching. CONTROLLER_SETTINGS(p, Mode="PI", Kp_i=.., Ki_i=..,
%   IL_ref=5) is a closed-loop current controller (Mode "PI" or "FeedbackLinearization",
%   firmware CTRL_CASCADE / CTRL_FBLIN); the gains come from the generated gain functions
%   of control_design (see compare_current_control). IL_ref is the current per phase
%   after p.t_step; before it the reference is the current of the initial steady state
%   (simulate_switching sets ctrl.IL_ref0), so the start is bumpless.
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

    arguments
        p (1,1) struct
        options.Mode (1,1) string {mustBeMember(options.Mode, ["Open", "PI", "FeedbackLinearization"])} = "Open"
        options.Kp_i (1,1) double = 0
        options.Ki_i (1,1) double = 0
        options.IL_ref (1,1) double = 0
        options.Observer (1,1) logical = false
        options.ObserverMethod (1,1) string {mustBeMember(options.ObserverMethod, ["Kalman", "SavitzkyGolay", "AlgebraicEstimator"])} = "Kalman"
        options.ObserverWindow (1,1) double {mustBeInteger, mustBePositive} = 12
        options.PlantID (1,1) logical = false
        options.LoadID (1,1) logical = false
    end

    modes = dictionary("Open", 0, "PI", 1, "FeedbackLinearization", 2);   % firmware control_mode_t
    ctrl.name = char(options.Mode);   % char: the struct is a parameter of a MATLAB Function block
    ctrl.mode = modes(options.Mode);
    ctrl.Kp_i = options.Kp_i;
    ctrl.Ki_i = options.Ki_i;
    ctrl.IL_ref0 = NaN;            % set by simulate_switching (current of the initial state)
    ctrl.IL_ref1 = options.IL_ref; % after p.t_step

    % Model (nominal) and control period
    ctrl.L = p.L;
    ctrl.R_L = p.R_L;
    ctrl.VD = p.VD;
    ctrl.C = load_capacitance(p);
    ctrl.Ts = p.T_ctrl;
    ctrl.int_method = 2;           % INT_METHOD_TUSTIN (config.h)

    % Observer per signal [IL1..ILn, V_LOW, V_HIGH, I_HIGH]
    n_sig = p.n_phases + 3;
    ctrl.observer = options.Observer;
    methods = dictionary("Kalman", 0, "SavitzkyGolay", 1, "AlgebraicEstimator", 2);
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
    % Kalman filter (calibration.h)
    ctrl.R_meas = 0.01*ones(n_sig, 1);
    ctrl.Q_val = 1e-4*ones(n_sig, 1);
    ctrl.Q_dot = ones(n_sig, 1);

    % Plant identification [R_L, VD] (observer.c, calibration.h)
    ctrl.plant_id = options.PlantID;
    ctrl.plant_alpha = [0.08, 0.1]*p.T_ctrl;
    ctrl.plant_beta1 = 0.94;
    ctrl.plant_beta2 = 0.999;
    ctrl.plant_min = [0.001, 0.7];
    ctrl.plant_max = [1.0, 2.0];

    % Load identification [G, IDC] (observer.c, calibration.h)
    ctrl.load_id = options.LoadID;
    ctrl.load_alpha = [1.0, 100.0]*p.T_ctrl;
    ctrl.load_beta1 = 0.94;
    ctrl.load_beta2 = 0.99;
    ctrl.load_w = [1.0, 0.0003];
    ctrl.load_min = [0, 0];
    ctrl.load_max = [2.0, 150.0];
end
