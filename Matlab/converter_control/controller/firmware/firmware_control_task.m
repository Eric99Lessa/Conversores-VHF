function [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est, tv] = firmware_control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, ctrl)
%FIRMWARE_CONTROL_TASK One control period of the firmware's own C code (Firmware/main/control_step.c, as a MEX),
%   with the interface of control_task (same arguments and outputs). control_task calls it when ctrl.code = 1
%   (simulate_converter(..., ControllerCode="Firmware"), any plant: the Simulink Controller block through
%   coder.extrinsic, the CasADi loop directly). Run "clear firmware_control_task" before a new simulation
%   (simulate_converter does; the C state is re-initialised on the next call).
%
%   What maps from the simulation (control_task's conventions):
%     z         [ref direction IL; V_LV; V_HV]: IL in the control direction, s*IL measured (s = -1 in the
%               buck), as control_task's adc_read_states (the firmware's adc.c reads the sensors as they are)
%     d_cmd     the switched IGBT's duty (p.d0), the firmware's D command (low IGBT; buck: high IGBT)
%     IL_ref    ctrl.ref_sign*IL_ref, one value (the firmware has one reference for every phase)
%     ctrl.mode 0 open, 1 PI, 2 feedback linearization (CTRL_OPEN / CTRL_CASCADE / CTRL_FBLIN)
%     gains     PI: duty = Kp_i err + Ki_i int, firmware Kp (err + int/Ti): Kp = Kp_i, Ti = Kp_i/Ki_i; the
%               same for the feedback linearization's imposed IL'
%     observer  ctrl.observer false: none (OBS_NONE); "Kalman": the model-free filter (OBS_KF), ctrl.R_meas, Q_val, Q_dot;
%               "ModelKalman": the model-based one (OBS_MODEL_KF), ctrl.mkf_r, mkf_q, mkf_load_q. Until 2026-12-18 the
%               firmware had the model-free filter only and the setting was ignored
%     model     ctrl.L, ctrl.C, ctrl.R_L, ctrl.VD; ctrl.plant_id, load_id
%   Not in the firmware (the other observers: error; the rest warned once, then ignored): the model-based filter's load
%   current from the load identification or the balance, its sensor states and rectifier models (the firmware's has the
%   load current as a state: ModelKalmanLoad "RandomWalk", ModelKalmanSensor false), the load identification's Kalman method (the firmware's is Adam), the reference prefilter,
%   the open-loop start and the bumpless start (the firmware starts with duty 0 and the integrators at 0),
%   the discrete-time inversion, the model-free law (error), the DMA blocks (error), the load on LV in the complementary mode (error).
%   tv: the step's telemetry values (firmware_control_mex), for tests.
%   Emulated bench (run_bench_emulator, bench_link not empty): the mode and references come from the link's commands
%   (as the board's: M, O, D, I, V) instead of d_cmd, IL_ref, ctrl.mode and ctrl.observer, every parameter and gain is the firmware's own (calibration.h, gains.c; ctrl is not used), and each period's telemetry frame goes to it.

    persistent fw observer
    n = size(IL, 1);
    s = 1 - 2*(pwm_mode == 1);
    if isempty(fw)
        [fw, observer] = start(ctrl, pwm_mode, n);
    end
    if size(IL, 2) ~= 1
        error("firmware_control_task:dma", "The firmware reads a burst (one reading per channel): no DMA blocks.");
    end
    ref = ctrl.ref_sign*IL_ref(:);
    if any(abs(ref - ref(1)) > 1e-12)
        error("firmware_control_task:ref", "The firmware has one current reference for every phase.");
    end
    z = [s*IL(:); LV; HV];
    link = bench_link();
    if isempty(link)
        [D_bot, D_top, tv] = fw('step', z, ctrl.mode, ref(1), d_cmd(:).*ones(n, 1), 0, observer);
    else   % the emulated bench (run_bench_emulator): mode and references from its link, telemetry to it
        [mode, IL_ref1, d_cmd1, Vout_ref, observer] = link.before_step();
        t_exec = tic;
        [D_bot, D_top, tv] = fw('step', z, mode, IL_ref1, d_cmd1, Vout_ref, observer);
        link.after_step(1e6*toc(t_exec));
    end
    x_est = tv.x;
    x_dot_est = tv.x_dot;
    theta_load_est = tv.theta_load;
    theta_sys_est = tv.theta_sys;
end

function [fw, observer] = start(ctrl, pwm_mode, n)
%START Build / load the MEX for this mode and rate, set its parameters from ctrl, warn about what it ignores.
%   observer: the firmware's observer_type_t (control_types.h) of ctrl's observer setting.
    assert(n == 3, "firmware_control_task: the firmware has PHASES_COUNT = 3.");
    link = bench_link();
    if ~isempty(link)          % the emulated bench: the firmware as it is flashed (its own parameters and gains)
        fw = link.fw;  observer = link.observer;
        fw('init');
        return
    end
    if ctrl.mode == 3
        error("firmware_control_task:mode", "The model-free law is simulation only (not in the firmware).");
    end
    if pwm_mode == 2 && ~ctrl.load_hv
        error("firmware_control_task:load", "The firmware's complementary mode has the load on HV.");
    end
    observer = 0;                                % OBS_NONE
    if ctrl.observer
        methods = [0, 4];                        % control_task's OBS_KALMAN, OBS_MODEL_KALMAN -> OBS_KF, OBS_MODEL_KF
        observer = find(ctrl.observer_method == methods);
        if isempty(observer)
            error("firmware_control_task:observer", "Observer %s is simulation only: the firmware has none, " + ...
                  "Kalman and ModelKalman.", ctrl.observer_name);
        end
    end
    mkf_q = ctrl.mkf_q(:);
    if ctrl.mkf_gen || ctrl.mkf_var              % no rectifier model in the firmware: the source voltage a random walk
        mkf_q(n + 1) = 0.05;                     %   that follows its sag and ripple (controller_settings, AC sources)
    end
    name = build_firmware_control(pwm_mode, round(1/ctrl.Ts));
    fw = str2func(name);
    P = struct("Ts", ctrl.Ts, "L", ctrl.L*ones(n, 1), "C", ctrl.C, "RL0", ctrl.R_L, "VD0", ctrl.VD, "VI", ctrl.VI, "R_igbt", ctrl.R_igbt, "R_diode", ctrl.R_diode, ...
               "R_meas", ctrl.R_meas(:), "Q_val", ctrl.Q_val(:), "Q_dot", ctrl.Q_dot(:), ...
               "mkf_r", [ctrl.mkf_r(:); ctrl.mkf_r(1)], "mkf_q", [mkf_q; ctrl.mkf_load_q], ...
               "plant_id", logical(ctrl.plant_id), "load_id", logical(ctrl.load_id));
    if ctrl.mode ~= 0
        if ~(ctrl.Kp_i > 0 && ctrl.Ki_i > 0)
            error("firmware_control_task:gains", "Closed loop needs Kp_i > 0 and Ki_i > 0 (controller_settings).");
        end
        P.Kp_i = ctrl.Kp_i;  P.Ti_i = ctrl.Kp_i/ctrl.Ki_i;   % fixed: the study's, not the firmware's own (gains.c)
    end
    fw('init', P);

    ignored = strings(0);
    if observer == 2 && (ctrl.mkf_load ~= 1 || ctrl.mkf_sensor || ctrl.mkf_gen || ctrl.mkf_var)
        ignored(end + 1) = "the model-based filter's load identification, sensor states and rectifier models";
    end
    if (ctrl.load_id && isfield(ctrl, "load_kf") && ctrl.load_kf)
        ignored(end + 1) = "the load identification's Kalman method (the firmware's is Adam)";
    end
    if ctrl.ref_beta ~= 0
        ignored(end + 1) = "the reference prefilter";
    end
    if ctrl.mode ~= 0
        ignored(end + 1) = "the bumpless / open-loop start (the firmware starts at duty 0, integrators 0)";
    end
    if ctrl.discrete_inv
        ignored(end + 1) = "the discrete-time inversion";
    end
    if ~isempty(ignored)
        warning("firmware_control_task:ignored", "Firmware controller: not in the firmware, ignored: %s.", ...
                strjoin(ignored, "; "));
    end
end
