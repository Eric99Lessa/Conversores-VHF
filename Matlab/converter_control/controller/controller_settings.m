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
%   RefPrefilter=true (simulation only, not in control.c yet): the reference through
%   Ki_i/(Kp_i s + Ki_i) before the error, a pole on the zero of the PI on the error, so the
%   linearized loop s^2 + Kp_i s + Ki_i of feedback linearization (and model-free) follows
%   the reference as its poles alone (pole placement by zeta and ts); discrete, matched pole:
%   r_f(k) = beta r_f(k-1) + (1 - beta) r(k), beta = exp(-Ki_i/Kp_i T_ctrl) (ctrl.ref_beta; 0 off).
%   Mode="FeedbackLinearizationDiscrete" (simulation only, not in control.c): feedback
%   linearization with a discrete-time inversion (firmware mode CTRL_FBLIN, ctrl.discrete_inv): the
%   continuous law's duty is corrected so that the averaged model (the model Kalman's, exact over
%   the hold) started at the estimates gives IL(k+1) - IL(k) = T_ctrl*u_IL (Newton, 2
%   iterations); the continuous law inverts the model at the sample and the plant then gave only
%   about half the commanded change over each 1 ms hold (findings.md). The load current of the
%   prediction comes from the load identification, so this mode switches LoadID on.
%
%   Model parameters of the laws and of the estimators: nominal values of p (p.L,
%   p.R_L, p.VD; C: the load-side capacitance). Observer and identification settings:
%   firmware calibration.h (R_MEAS, Q_VAL, Q_DOT, RL/VD limits) and observer.c (Adam).
%   KalmanQScale (default 1: calibration.h) multiplies Q_VAL and Q_DOT of the "Kalman" observer
%   (simulation tuning; 100 follows the steps better, compare_filters 2026-12-05).
%   LoadIdMethod "Kalman" (default since 2026-12-08, the filter study's choice; simulation only: random-walk parameters,
%   LoadIdKalmanQ [S, A] per sqrt(s), LoadIdKalmanR [A]; on I_load = G V_load + IDC only; see the load
%   identification below) | "Adam" (the firmware's observer.c).
%   Observer=true, PlantID=true, LoadID=true switch them on (firmware flags; all off by
%   default).
%   ObserverMethod chooses the observer (value + derivative of each signal):
%     "ModelKalman" (default since 2026-12-08, the filter study's choice; simulation only: Firmware: observer.c
%     runs the per-signal "Kalman"), "Kalman" (the firmware's), "SavitzkyGolay" or "AlgebraicEstimator" (sliding
%     window of 2*ObserverWindow + 1 samples, estimate at the newest sample;
%     observers/derivative_filters, savgol_coeffs / alg_est_coeffs; simulation only, not in
%     the firmware). ObserverWindow default: a 2*6 ms window, round(6 ms/T_ctrl) (12 at 2 kHz,
%     as tuned in SG_alg_est_filter_test; 6 at the firmware's 1 kHz). ObserverOrder: degree
%     of their ultra-local model (default 1: y = a t + b; 2: y = a t^2 + b t + c), value and
%     derivative of the fitted polynomial at the newest sample.
%     "ModelKalman": one Kalman filter on the averaged converter model (control_task),
%     x = [IL; V_LV; V_HV], load current G*V_load + IDC from the load identification (Adam,
%     run with this filter even if LoadID is false). Process noise ModelKalmanQ = std per
%     update of [IL, source voltage, load-side voltage]; measurement noise from the ADC noise of p
%     (std of the averaged reading, p.var_*/p.adc_samples). ModelKalmanQ(2) NaN (default): 0.0005 V
%     for a DC source, 0.05 V for a generator or variac (it follows their sag and ripple). ModelKalmanSensor (default true):
%     the model includes the sensor RC filters (p.f_sensor), measured by the ADC.
%     ModelKalmanSource: "Auto" (default since 2026-12-08: "Rectifier" with a variac on LV, else "RandomWalk"),
%     the source-side voltage as a random walk ("RandomWalk") or the
%     rectifier's average model ("Rectifier", source on LV; generation_system/scripts/
%     rectifier_average_model; extended Kalman filter, simulation only):
%       generator: continuous conduction, L_eq i_g' = V0 - R_eq(V0) i_g - V_LV, C_LV V_LV' =
%         i_g - I_LV, V0 a random walk (it follows the speed), R_eq = 3 w L_s/pi + 2 R_s + 2 R_on
%         with w from V0;
%       variac (ideal source): peak charging, C_LV V_LV' = I_g(V_LV, A) - I_LV, I_g the inverse of
%         the mean-voltage curve V + 2 Vf + R I = A phi(I/(C A w)) (common/rectifier_peak_ideal, R = 2 R_on),
%         the amplitude A a random walk (it follows the variac position); the 360 Hz ripple,
%         pp = A psi(s), is added to the measurement noise of V_LV (std pp/sqrt(12)) and, across
%         L at 6 w, of the currents (std pp/sqrt(12)/(6 w L)).
%     Process noise ModelKalmanSourceQ = std per update of [i_g, V0] (generator) or [-, A]
%     (variac); V_LV then gets ModelKalmanQ(3). ModelKalmanCurrentRipple (variac, default 1) scales
%     the currents' ripple std (0: none, the currents weighted as with a DC source).

    arguments
        p (1,1) struct
        options.Mode (1,1) string {mustBeMember(options.Mode, ["Open", "PI", "FeedbackLinearization", "FeedbackLinearizationDiscrete", "ModelFree"])} = "Open"
        options.ModelFreeEstimator (1,1) string {mustBeMember(options.ModelFreeEstimator, ["Algebraic", "SavitzkyGolay"])} = "Algebraic"
        options.ModelFreeWindow (1,1) double {mustBeInteger, mustBePositive} = 25
        options.ModelFreeAlpha (1,1) string {mustBeMember(options.ModelFreeAlpha, ["Measured", "Fixed"])} = "Measured"
        options.ModelFreeVHV (1,1) double = NaN
        options.Kp_i (1,1) double = 0
        options.Ki_i (1,1) double = 0
        options.IL_ref (1,:) double = 0
        options.RefPrefilter (1,1) logical = false
        options.t_ref (1,:) double = 0.02
        options.Observer (1,1) logical = false
        options.ObserverMethod (1,1) string {mustBeMember(options.ObserverMethod, ["Kalman", "SavitzkyGolay", "AlgebraicEstimator", "ModelKalman"])} = "ModelKalman"
        options.ObserverWindow (1,1) double {mustBeInteger, mustBePositive} = max(1, round(6e-3/p.T_ctrl))
        options.ObserverOrder (1,1) double {mustBeInteger, mustBePositive} = 1
        options.ModelKalmanQ (1,3) double = [0.05, NaN, 0.01]
        options.KalmanQScale (1,1) double {mustBePositive} = 1
        options.ModelKalmanSensor (1,1) logical = true
        options.ModelKalmanSource (1,1) string {mustBeMember(options.ModelKalmanSource, ["Auto", "RandomWalk", "Rectifier"])} = "Auto"
        options.ModelKalmanSourceQ (1,2) double = [0.2, 0.02]
        options.ModelKalmanCurrentRipple (1,1) double {mustBeNonnegative} = 1
        options.PlantID (1,1) logical = false
        options.LoadID (1,1) logical = false
        options.LoadIdMethod (1,1) string {mustBeMember(options.LoadIdMethod, ["Adam", "Kalman"])} = "Kalman"
        options.LoadIdKalmanQ (1,2) double {mustBePositive} = [0.02, 1]
        options.LoadIdKalmanR (1,1) double {mustBePositive} = 10
    end

    modes = dictionary("Open", 0, "PI", 1, "FeedbackLinearization", 2, "FeedbackLinearizationDiscrete", 2, ...
                       "ModelFree", 3);   % firmware control_mode_t (3: simulation only)
    ctrl.name = char(options.Mode);   % char: the struct is a parameter of a MATLAB Function block
    ctrl.mode = modes(options.Mode);
    ctrl.Kp_i = options.Kp_i;
    ctrl.Ki_i = options.Ki_i;
    assert(numel(options.IL_ref) == numel(options.t_ref), "controller_settings: one t_ref per IL_ref.");
    ctrl.IL_ref0 = NaN;            % set by simulate_converter (current of the initial state)
    ctrl.IL_ref_profile = profile_steps(p, NaN, options.t_ref, options.IL_ref(:));   % v(1) = IL_ref0
    ctrl.ref_beta = 0;             % reference prefilter pole (RefPrefilter; 0: none)
    ctrl.discrete_inv = options.Mode == "FeedbackLinearizationDiscrete";   % FBLIN inverted over the hold
    if options.RefPrefilter
        assert(options.Kp_i > 0 && options.Ki_i > 0, "controller_settings: RefPrefilter needs Kp_i, Ki_i > 0.");
        ctrl.ref_beta = exp(-options.Ki_i/options.Kp_i*p.T_ctrl);
    end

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
    methods = dictionary("Kalman", 0, "SavitzkyGolay", 1, "AlgebraicEstimator", 2, ...
                         "ModelKalman", 4);   % 3: the low-pass, removed 2026-12-05
    ctrl.observer_name = char(options.ObserverMethod);
    ctrl.observer_method = methods(options.ObserverMethod);
    % Window estimators: [value; derivative] = fir_coeffs*window (window oldest first)
    m = options.ObserverWindow;
    switch options.ObserverMethod
        case "SavitzkyGolay"
            [c_val, c_der] = savgol_coeffs(m, options.ObserverOrder, m, p.T_ctrl);
        case "AlgebraicEstimator"
            [c_val, c_der] = alg_est_coeffs(m, 2*m*p.T_ctrl, p.T_ctrl, options.ObserverOrder);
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
    % Model-based Kalman filter: process noise of [IL (n); V_LV; V_HV] and measurement
    % noise of [IL (n); V_LV; V_HV] (std per update)
    q = options.ModelKalmanQ;
    [source_side, ~] = bus_sides(p);
    % "Auto" (default, the filter study's choice, 2026-12-08): the rectifier model with a variac on LV (it
    % removes the 360 Hz ripple), the random walk otherwise (DC; generator: a near tie, kept simple)
    src_lv = p.(lower(source_side) + "_circuit");
    gen_model = options.ModelKalmanSource == "Rectifier" || ...
                (options.ModelKalmanSource == "Auto" && source_side == "LV" && src_lv == "Variac");
    if isnan(q(2))                 % source voltage: nearly constant (DC) or following an AC
        q(2) = 0.0005;             %   source's sag and ripple (compare_filters 2026-12-05)
        if ismember(p.(lower(source_side) + "_circuit"), ["Generator", "Variac"])
            q(2) = 0.05;
        end
        if gen_model
            q(2) = q(3);           %   modelled (rectifier): as the load-side voltage
        end
    end
    % Rectifier model of a generator source (ModelKalmanSource "Rectifier"; zeros when off: the
    % struct's fields are fixed, it is a parameter of a MATLAB Function block). R_eq = R0 + kR (V0 + 2 Vf):
    % w = 2 pi pp N/60, V0 + 2 Vf = 3 sqrt(6)/pi K_e N (K_e phase RMS)
    src_circuit = p.(lower(source_side) + "_circuit");
    ctrl.mkf_gen = gen_model && src_circuit == "Generator";
    ctrl.mkf_var = gen_model && src_circuit == "Variac";
    ctrl.gen_L = 0;  ctrl.gen_R0 = 0;  ctrl.gen_kR = 0;  ctrl.gen_2Vf = 0;  ctrl.gen_C = 1;
    ctrl.mkf_q_gen = options.ModelKalmanSourceQ(:);
    % variac: tables of the normalized curve (A = 1, no Vf, no R) over s = I/(C A w) in [0, 1/2]
    % (continuous conduction from 1/2: phi = 3/pi, psi = 1 - cos(pi/6)); fixed size, filled always
    ctrl.var_s = linspace(0, 0.5, 41);
    ctrl.var_phi = ones(1, 41);  ctrl.var_psi = zeros(1, 41);
    ctrl.var_Cw = 1;  ctrl.var_R = 0;  ctrl.var_2Vf = 0;  ctrl.var_w6 = 1;
    ctrl.var_ripple_I = options.ModelKalmanCurrentRipple;
    if gen_model
        assert(source_side == "LV" && ismember(src_circuit, ["Generator", "Variac"]), ...
               "controller_settings: ModelKalmanSource ""Rectifier"" needs a generator or variac on LV.");
    end
    if ctrl.mkf_var
        ac = ac_source_values(p);
        assert(ac.L == 0 && ac.R == 0, "controller_settings: the variac model is for an ideal source.");
        w = 2*pi*ac.f;
        [ctrl.var_phi, ctrl.var_psi] = rectifier_peak_ideal(ctrl.var_s*p.C_LV*w, 1/sqrt(2), ac.f, 0, p.C_LV);
        ctrl.var_Cw = p.C_LV*w;
        ctrl.var_w6 = 6*w;
        ctrl.var_R = 2*p.components.rectifier.R_on;
        ctrl.var_2Vf = 2*p.components.rectifier.Vf;
        ctrl.gen_C = p.C_LV;
    end
    if ctrl.mkf_gen
        g = p.components.generator;  r = p.components.rectifier;
        ctrl.gen_L = 2*g.L;
        ctrl.gen_R0 = 2*g.R + 2*r.R_on;
        ctrl.gen_kR = g.L*2*pi*g.pole_pairs/(60*sqrt(6)*g.K_e);
        ctrl.gen_2Vf = 2*r.Vf;
        ctrl.gen_C = p.C_LV;
    end
    q_V = [q(3), q(3)];  q_V(1 + (source_side == "HV")) = q(2);   % [LV, HV]
    ctrl.mkf_q = [q(1)*ones(p.n_phases, 1); q_V(:)];
    ctrl.mkf_sensor = options.ModelKalmanSensor;
    ctrl.f_sensor = p.f_sensor;
    r_min = 1e-3;                  % floor: no ADC noise would make the filter trust the samples blindly
    ctrl.mkf_r = max(r_min, sqrt([p.var_IL*ones(p.n_phases, 1); p.var_LV; p.var_HV]/p.adc_samples));
    % Kalman filter (calibration.h)
    ctrl.R_meas = 0.01*ones(n_sig, 1);
    ctrl.Q_val = 1e-4*options.KalmanQScale*ones(n_sig, 1);
    ctrl.Q_dot = options.KalmanQScale*ones(n_sig, 1);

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
    ctrl.load_id = options.LoadID || ctrl.discrete_inv;   % the discrete inversion predicts with the load model
    ctrl.load_alpha = [0.1, 10.0]*p.T_ctrl;   % observer.c (recalibrated 2026-12-01, were [1, 100])
    ctrl.load_beta1 = 0.94;
    ctrl.load_beta2 = 0.99;
    ctrl.load_w = [1.0, 0.0003];
    ctrl.load_min = [0, 0];
    % Kalman alternative to Adam (LoadIdMethod "Kalman", simulation only; Firmware: observer.c has
    % Adam only): theta = [G; IDC] a random walk, std per sqrt(second) LoadIdKalmanQ (per update:
    % x sqrt(Ts), so the same drift at every rate); measurement the first row of the Adam regression,
    % I_load = G V_load + IDC (std LoadIdKalmanR). Not the derivative row I_load' = G V_load': both
    % sides are differences of the same estimates (I_load holds -C V_load'), their noise correlated,
    % and the filter (much faster than Adam) drove G to 0 within 30 ms, then IDC to its limit
    % (2026-12-07); the covariance separates G from IDC as V_load changes
    ctrl.load_kf = options.LoadIdMethod == "Kalman";
    ctrl.load_kf_q = options.LoadIdKalmanQ(:)*sqrt(p.T_ctrl);
    ctrl.load_kf_r = options.LoadIdKalmanR;
    ctrl.load_kf_p0 = [0.05; 2];   % initial std of [G, IDC] (G starts at the measured conductance, IDC at 0)
    ctrl.load_max = [2.0, 150.0];
end
