function ctrl = controller_settings(p, options)
%CONTROLLER_SETTINGS Settings of the Controller of simulink/interleaved_3ph_converter.slx.
%   ctrl = CONTROLLER_SETTINGS(p) is the open-loop controller (firmware duty_open), the
%   default of simulate_converter. CONTROLLER_SETTINGS(p, Mode="PI", Kp_i=.., Ki_i=..,
%   IL_ref=5) is a closed-loop current controller (Mode "PI" or "FeedbackLinearization",
%   firmware CTRL_CASCADE / CTRL_FBLIN); the gains come from the generated gain functions
%   of control_design (see current_control_test). Mode="ModelFree" (simulation only):
%   model-free feedback linearization (control_design/script_modelFree), the FL's gains;
%   needs the DMA (p.adc_mode = "DMA"; the burst windows dropped 2026-12-09, user): F of
%   IL_dot = F + alpha*d estimated on each phase's DMA block of the last control period, all
%   its readings under one duty (algebraic estimator, alg_est_coeffs): ModelFreeF "Constant"
%   (default, the ultra-local model: degree 1) or "Linear" (F = a + b*t: degree 2, F predicted
%   to the middle of the next hold) or "Model" (diagnostic: F from the averaged model with the
%   observer's state, as the feedback linearization: isolates the estimate). F and the current error use the raw readings (a
%   model-based estimate would make the law model-based); alpha from the voltages
%   (ModelFreeAlpha="Measured": the observer's V_HV when Observer is on, the raw sample
%   otherwise) or fixed at the nominal V_HV (ModelFreeAlpha="Fixed", ModelFreeVHV=V_HV). The reference is a profile,
%   ctrl.IL_ref_profile (profile_steps): the current of the initial steady state until the
%   first of t_ref (simulate_converter sets it, ctrl.IL_ref0, so the start is bumpless),
%   then IL_ref(k) per phase from t_ref(k) (+ T/2). Default one step at 20 ms; a staircase:
%   IL_ref=[10 14 16], t_ref=[0.02 0.04 0.06].
%   OpenLoopStart=true (simulation only): the plant runs open loop at the duty command until
%   t_ref(1), as the open-loop steady state: control_task holds d_cmd while the observer runs and
%   the law tracks the current, and closes the loop when the reference first changes (bumpless).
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
%   Mode="ModelFreeDiscrete" (simulation only, 2026-12-16): the model-free law with the change of the load-side
%   voltage from the last hold to the next (its measured slope, and the new duty's effect through C) taken into
%   account; needs L and C, no load identification (control_task mf_discrete_duty). ModelFreeF "Constant" only.
%
%   Model parameters of the laws and of the estimators: nominal values of p (p.L,
%   p.R_L, p.VD; C: the load-side capacitance). Observer and identification settings:
%   firmware calibration.h (R_MEAS, Q_VAL, Q_DOT, RL/VD limits) and observer.c (Adam).
%   KalmanQScale (default 1: calibration.h; its Q is 100x the first one since 2026-12-18, user, #102: the old 100 is
%   now 1) multiplies Q_VAL and Q_DOT of the "Kalman" observer
%   (simulation tuning; 100 follows the steps better, compare_filters 2026-12-05).
%   LoadIdMethod "Kalman" (default since 2026-12-08, the filter study's choice; simulation only: random-walk parameters,
%   LoadIdKalmanQ [S, A] per sqrt(s), LoadIdKalmanR [A]; on I_load = G V_load + IDC only; see the load
%   identification below) | "Adam" (the firmware's observer.c).
%   Observer=true, PlantID=true, LoadID=true switch them on (firmware flags; all off by
%   default).
%   ObserverMethod chooses the observer (value + derivative of each signal):
%     "ModelKalman" (default since 2026-12-08, the filter study's choice; in the firmware since 2026-12-18 with
%     ModelKalmanLoad "RandomWalk", ModelKalmanSensor false: OBS_MODEL_KF), "Kalman" (OBS_KF, the firmware's at boot), "SavitzkyGolay" or "AlgebraicEstimator" (sliding
%     window of 2*ObserverWindow + 1 samples, estimate at the newest sample;
%     observers/derivative_filters, savgol_coeffs / alg_est_coeffs; simulation only, not in
%     the firmware). ObserverWindow default: a 2*6 ms window, round(6 ms/T_ctrl) (12 at 2 kHz,
%     as tuned in SG_alg_est_filter_test; 6 at the firmware's 1 kHz). ObserverOrder: degree
%     of their ultra-local model (default 1: y = a t + b; 2: y = a t^2 + b t + c), value and
%     derivative of the fitted polynomial at the newest sample.
%     "BlockAlgebraic" (simulation only, needs p.adc_mode = "DMA"): the algebraic estimator
%     (alg_est_coeffs, degree ObserverOrder) on each channel's DMA block of the last control
%     period, during which the duty was constant: value and derivative at the control instant,
%     extrapolated over the channel's place in the scan, so neither lags. With the DMA the other
%     observers, and the model-free law, take the block mean (lag T_ctrl/2, not modelled).
%     "ModelKalman": one Kalman filter on the averaged converter model (control_task),
%     x = [IL; V_LV; V_HV], load current G*V_load + IDC from the load identification (Adam,
%     run with this filter even if LoadID is false). Process noise ModelKalmanQ = std per
%     update of [IL, source voltage, load-side voltage]; measurement noise from the ADC noise of p
%     (std of the averaged reading, p.var_*/p.adc_samples). ModelKalmanQ(2) NaN (default): 0.0005 V
%     for a DC source, 0.05 V for a generator or variac (it follows their sag and ripple). ModelKalmanSensor (default true):
%     the model includes the sensor RC filters (p.f_sensor), measured by the ADC.
%     ModelKalmanSource: "Auto" (default: "Rectifier" with a generator or variac on LV, else "RandomWalk"),
%     the source-side voltage as a random walk ("RandomWalk") or the
%     rectifier's average model ("Rectifier", source on LV; generation_system/scripts/
%     rectifier_average_model; extended Kalman filter, simulation only):
%       generator: continuous conduction, L_eq i_g' = V0 - R_eq(V0) i_g - V_LV, C_LV V_LV' =
%         i_g - I_LV, V0 a random walk (it follows the speed), R_eq = 3 w L_s/pi + 2 R_s + 2 R_on
%         with w from V0;
%       variac: peak charging, C_LV V_LV' = I_g(V_LV, A) - I_LV, I_g the inverse of
%         the mean-voltage curve V + 2 Vf + R I = A phi(I/(C A w)) (common/rectifier_peak_ideal,
%         R = 2 R_on + 2 R of the variac; its L left out: at ~50 A the load is far below the
%         bridge's short-circuit current, the conduction stays in pulses),
%         the amplitude A a random walk (it follows the variac position); the 360 Hz ripple,
%         pp = A psi(s), is added to the measurement noise of V_LV (std pp/sqrt(12)) and, across
%         L at 6 w, of the currents (std pp/sqrt(12)/(6 w L)).
%     Process noise ModelKalmanSourceQ = std per update of [i_g, V0] (generator) or [-, A]
%     (variac); V_LV then gets ModelKalmanQ(3). ModelKalmanCurrentRipple (variac, default 1) scales
%     the currents' ripple std (0: none, the currents weighted as with a DC source).
%     ModelKalmanLoad, the load current of the model (observer study 2026-12-08; firmware: "RandomWalk"):
%       "LoadId" (default): G*V_load + IDC from the load identification (LoadIdMethod);
%       "RandomWalk": one more state, the load current, a random walk of std ModelKalmanLoadQ
%         [A/sqrt(s)] (per update x sqrt(Ts)); no load identification in the filter;
%       "Balance": the capacitor balance, I_load = sum(a IL) - C V_HV' (load on HV; on LV
%         -sum(IL) - C V_LV'), on the measurements over the last period (V' = the difference of
%         the last two samples), a known input of the model.

    arguments
        p (1,1) struct
        options.Mode (1,1) string {mustBeMember(options.Mode, ["Open", "PI", "FeedbackLinearization", "FeedbackLinearizationDiscrete", "ModelFree", "ModelFreeDiscrete"])} = "Open"
        options.ModelFreeF (1,1) string {mustBeMember(options.ModelFreeF, ["Constant", "Linear", "Model"])} = "Constant"
        options.ModelFreeAlpha (1,1) string {mustBeMember(options.ModelFreeAlpha, ["Measured", "Fixed"])} = "Measured"
        options.ModelFreeVHV (1,1) double = NaN
        options.Kp_i (1,1) double = 0
        options.Ki_i (1,1) double = 0
        options.IL_ref (1,:) double = 0
        options.RefPrefilter (1,1) logical = false
        options.t_ref (1,:) double = 0.02
        options.OpenLoopStart (1,1) logical = false
        options.Observer (1,1) logical = false
        options.ObserverMethod (1,1) string {mustBeMember(options.ObserverMethod, ["Kalman", "SavitzkyGolay", "AlgebraicEstimator", "ModelKalman", "BlockAlgebraic"])} = "ModelKalman"
        options.ObserverWindow (1,1) double {mustBeInteger, mustBePositive} = max(1, round(6e-3/p.T_ctrl))
        options.ObserverOrder (1,1) double {mustBeInteger, mustBePositive} = 1
        options.ModelKalmanQ (1,3) double = [0.05, NaN, 0.01]
        options.KalmanQScale (1,1) double {mustBePositive} = 1
        options.ModelKalmanSensor (1,1) logical = true
        options.ModelKalmanSource (1,1) string {mustBeMember(options.ModelKalmanSource, ["Auto", "RandomWalk", "Rectifier"])} = "Auto"
        options.ModelKalmanSourceQ (1,2) double = [0.2, 0.02]
        options.ModelKalmanCurrentRipple (1,1) double {mustBeNonnegative} = 1
        options.ModelKalmanLoad (1,1) string {mustBeMember(options.ModelKalmanLoad, ["LoadId", "RandomWalk", "Balance"])} = "LoadId"
        options.ModelKalmanLoadQ (1,1) double {mustBePositive} = 3
        options.PlantID (1,1) logical = false
        options.LoadID (1,1) logical = false
        options.LoadIdMethod (1,1) string {mustBeMember(options.LoadIdMethod, ["Adam", "Kalman"])} = "Kalman"
        options.LoadIdKalmanQ (1,2) double {mustBePositive} = [0.02, 1]
        options.LoadIdKalmanR (1,1) double {mustBePositive} = 10
    end

    modes = dictionary("Open", 0, "PI", 1, "FeedbackLinearization", 2, "FeedbackLinearizationDiscrete", 2, ...
                       "ModelFree", 3, "ModelFreeDiscrete", 3);   % firmware control_mode_t (3: simulation only)
    ctrl.name = char(options.Mode);   % char: the struct is a parameter of a MATLAB Function block
    ctrl.mode = modes(options.Mode);
    ctrl.code = 0;   % 0: control_task.m, 1: the firmware's C code (simulate_converter ControllerCode="Firmware")
    ctrl.Kp_i = options.Kp_i;
    ctrl.Ki_i = options.Ki_i;
    assert(numel(options.IL_ref) == numel(options.t_ref), "controller_settings: one t_ref per IL_ref.");
    ctrl.IL_ref0 = NaN;            % set by simulate_converter (current of the initial state)
    ctrl.IL_ref_profile = profile_steps(p, NaN, options.t_ref, options.IL_ref(:));   % v(1) = IL_ref0
    ctrl.open_start = double(options.OpenLoopStart);   % 1: open loop (duty d_cmd) until t_ref(1)
    ctrl.ref_beta = 0;             % reference prefilter pole (RefPrefilter; 0: none)
    ctrl.discrete_inv = endsWith(options.Mode, "Discrete");   % FBLIN / model-free inverted over the hold
    if options.RefPrefilter
        assert(options.Kp_i > 0 && options.Ki_i > 0, "controller_settings: RefPrefilter needs Kp_i, Ki_i > 0.");
        ctrl.ref_beta = exp(-options.Ki_i/options.Kp_i*p.T_ctrl);
    end

    % Model (nominal) and control period
    ctrl.L = p.L;
    ctrl.R_L = p.R_L;
    ctrl.VD = p.VD;
    % the other device drops, known to the model-based laws and estimators (#73, user 2026-12-15;
    % control_task device_drops): IGBT threshold and on-resistance, diode resistance. The
    % model-free law does not use them
    ctrl.VI = p.VI;
    ctrl.R_igbt = p.R_closed;
    ctrl.R_diode = p.R_open;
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
    % The model-free law: F and the current error on the raw ADC readings (user, 2026-12-08: a
    % model-free law fed by a model-based estimate is not model-free); the observer, when on,
    % gives only alpha's V_HV (2026-12-09, user; control_task)
    ctrl.observer = options.Observer;
    methods = dictionary("Kalman", 0, "SavitzkyGolay", 1, "AlgebraicEstimator", 2, ...
                         "ModelKalman", 4, "BlockAlgebraic", 5);   % 3: the low-pass, removed 2026-12-05
    ctrl.observer_name = char(options.ObserverMethod);
    ctrl.observer_method = methods(options.ObserverMethod);
    % ADC readings per channel and control period (control_task adc_read_states): the burst gives
    % one; the DMA (p.adc_mode = "DMA", simulation only) a block of adc_block readings, reduced to
    % their mean or, with ObserverMethod "BlockAlgebraic", to the algebraic estimate of the value
    % and derivative at the control instant (per channel: its place in the scan)
    [ctrl.adc_block, ctrl.blk_c_val, ctrl.blk_c_der] = adc_block_coeffs(p, ...
        ctrl.observer && options.ObserverMethod == "BlockAlgebraic", options.ObserverOrder);
    if options.Observer && options.ObserverMethod == "BlockAlgebraic" && ctrl.adc_block == 1
        error("controller_settings: ObserverMethod ""BlockAlgebraic"" needs the DMA sampling (p.adc_mode = ""DMA"").");
    end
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
    % Model-free law (DMA only, 2026-12-09, user): F_hat = mf_blk_c_der*IL_block - alpha*u_prev,
    % the derivative over each phase's DMA block of the last control period (every reading under
    % the duty u_prev) by the algebraic estimator (any number of readings) of degree 1 (F
    % constant) or 2 (F linear, evaluated at the middle of the next hold); alpha NaN: measured
    ctrl.mf_blk_c_der = zeros(p.n_phases, ctrl.adc_block);
    ctrl.mf_f_model = options.ModelFreeF == "Model";   % F of the averaged model (diagnostic, 2026-12-09)
    if ctrl.mode == 3
        assert(~ctrl.discrete_inv || options.ModelFreeF == "Constant", ...
               "controller_settings: ""ModelFreeDiscrete"" predicts the next hold itself: ModelFreeF ""Constant"".");
        assert(ctrl.adc_block > 2, "controller_settings: Mode ""ModelFree"" needs the DMA sampling (p.adc_mode = ""DMA"").");
        M = ctrl.adc_block;  T_dma = 1/p.f_dma;  n_ch = p.n_phases + 2;
        lin = options.ModelFreeF == "Linear";
        for c = 1:p.n_phases
            tau = mod(1 - c, n_ch)*T_dma/n_ch;                 % age of the newest reading (adc_block_coeffs)
            [~, ctrl.mf_blk_c_der(c, :)] = alg_est_coeffs((M - 1)/2, (M - 1)*T_dma + tau + lin*p.T_ctrl/2, T_dma, 1 + lin);
        end
    end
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
    % "Auto" (default; the observer study's choice, user 2026-12-08: KF + source model + load ID for
    % every AC source): the rectifier model with a generator or a variac on LV, the random walk otherwise (DC)
    src_lv = p.(lower(source_side) + "_circuit");
    gen_model = options.ModelKalmanSource == "Rectifier" || ...
                (options.ModelKalmanSource == "Auto" && source_side == "LV" && ismember(src_lv, ["Generator", "Variac"]));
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
        w = 2*pi*ac.f;
        [ctrl.var_phi, ctrl.var_psi] = rectifier_peak_ideal(ctrl.var_s*p.C_LV*w, 1/sqrt(2), ac.f, 0, p.C_LV);
        ctrl.var_Cw = p.C_LV*w;
        ctrl.var_w6 = 6*w;
        ctrl.var_R = 2*p.components.rectifier.R_on + 2*ac.R;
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
    ctrl.mkf_load = double(find(options.ModelKalmanLoad == ["LoadId", "RandomWalk", "Balance"]) - 1);   % 0 / 1 / 2
    ctrl.mkf_load_q = options.ModelKalmanLoadQ*sqrt(p.T_ctrl);
    ctrl.f_sensor = p.f_sensor;
    r_min = 1e-3;                  % floor: no ADC noise would make the filter trust the samples blindly
    ctrl.mkf_r = max(r_min, sqrt([p.var_IL*ones(p.n_phases, 1); p.var_LV; p.var_HV]/max(p.adc_samples, ctrl.adc_block)));
    % Kalman filter (calibration.h)
    ctrl.R_meas = 0.01*ones(n_sig, 1);
    ctrl.Q_val = 1e-2*options.KalmanQScale*ones(n_sig, 1);
    ctrl.Q_dot = 100*options.KalmanQScale*ones(n_sig, 1);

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
    ctrl.load_id = options.LoadID || (ctrl.discrete_inv && ctrl.mode == 2);   % the FL's discrete inversion predicts with the load model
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

function [M, c_val, c_der] = adc_block_coeffs(p, block_alg, order)
%ADC_BLOCK_COEFFS Reduction of each channel's ADC readings of one control period (control_task
%   adc_read_states): value = sum(c_val.*block, 2), derivative = sum(c_der.*block, 2), one row
%   per channel [IL_1..IL_n, V_LV, V_HV], one column per reading (oldest first).
%   Burst (p.adc_mode "Burst"): one reading. DMA: M = f_dma/f_ctrl readings at T_dma = 1/f_dma,
%   the channels converted in turn every T_dma/(n + 2) (sensor_noise, DMA scan: channel c at
%   ticks c - 1, c - 1 + (n + 2), ...; the control instant is a tick of channel 1), so the newest
%   reading of channel c is tau_c = mod(1 - c, n + 2)*T_dma/(n + 2) old. Mean (c_der = 0), or
%   with block_alg the algebraic estimator of degree order, evaluated tau_c after the newest
%   reading.
    n_ch = p.n_phases + 2;
    if ~isfield(p, 'adc_mode') || p.adc_mode ~= "DMA"      % (p saved before 2026-12-08: burst)
        M = 1;  c_val = ones(n_ch, 1);  c_der = zeros(n_ch, 1);
        return
    end
    M = round(p.f_dma*p.T_ctrl);
    assert(abs(M - p.f_dma*p.T_ctrl) < 1e-9 && M >= 2, ...
           "controller_settings: f_dma = %g Hz must be a multiple of the control rate (at least 2 readings).", p.f_dma);
    c_val = ones(n_ch, M)/M;  c_der = zeros(n_ch, M);
    if block_alg
        T_dma = 1/p.f_dma;
        tau = mod(1 - (1:n_ch), n_ch)*T_dma/n_ch;
        for c = 1:n_ch
            [c_val(c, :), c_der(c, :)] = alg_est_coeffs((M - 1)/2, (M - 1)*T_dma + tau(c), T_dma, order);
        end
    end
end
