function [D_bot, D_top, x_est, x_dot_est, theta_load_est, theta_sys_est, tv] = firmware_control_task(d_cmd, IL_ref, LV, HV, IL, pwm_mode, t_dead, T_pwm, ctrl)
%FIRMWARE_CONTROL_TASK One control period of the firmware's own C code (Firmware/main/control_step.c, as a MEX),
%   with the interface of control_task (same arguments and outputs). control_task calls it when ctrl.code = 1
%   (simulate_converter(..., ControllerCode="Firmware"), any plant: the Simulink Controller block through
%   coder.extrinsic, the CasADi loop directly). Run "clear firmware_control_task" before a new simulation
%   (simulate_converter does; the C state is re-initialised on the next call).
%
%   What maps from the simulation (control_task's conventions):
%     z         [ref direction IL; V_LV; V_HV]: IL in the control direction, s*IL measured (s = -1 in the
%               buck), as control_task's adc_read_states (the firmware's adc.c reads the sensors as they are)
%     d_cmd     the switched IGBT's duty (p.d0); complementary: d_top = 1 - d_cmd (the firmware's D command)
%     IL_ref    ctrl.ref_sign*IL_ref, one value (the firmware has one reference for every phase)
%     ctrl.mode 0 open, 1 PI, 2 feedback linearization (CTRL_OPEN / CTRL_CASCADE / CTRL_FBLIN)
%     gains     PI: duty = Kp_i err + Ki_i int, firmware Kp (err + int/Ti): Kp = Kp_i, Ti = Kp_i/Ki_i; the
%               same for the feedback linearization's imposed IL' (complementary PI: duty_top = 1 - u in both)
%     model     ctrl.L, ctrl.C, ctrl.R_L, ctrl.VD; Kalman ctrl.R_meas, Q_val, Q_dot; ctrl.plant_id, load_id
%   Not in the firmware (warned once, then ignored): observers other than the per-signal Kalman (the firmware
%   always runs it), the load identification's Kalman method (the firmware's is Adam), the reference prefilter,
%   the open-loop start and the bumpless start (the firmware starts with duty 0 and the integrators at 0),
%   the discrete-time inversion, the model-free law (error), the DMA blocks (error), the dead-time
%   compensation (t_dead, T_pwm unused), the load on LV in the complementary mode (error).
%   tv: the step's telemetry values (firmware_control_mex), for tests.

    persistent fw
    n = size(IL, 1);
    s = 1 - 2*(pwm_mode == 1);
    if isempty(fw)
        fw = start(ctrl, pwm_mode, n);
    end
    if size(IL, 2) ~= 1
        error("firmware_control_task:dma", "The firmware reads a burst (one reading per channel): no DMA blocks.");
    end
    if pwm_mode == 2
        d_cmd = 1 - d_cmd;              % low IGBT (p) -> d_top (firmware duty_cmd)
    end
    ref = ctrl.ref_sign*IL_ref(:);
    if any(abs(ref - ref(1)) > 1e-12)
        error("firmware_control_task:ref", "The firmware has one current reference for every phase.");
    end
    z = [s*IL(:); LV; HV];
    [D_bot, D_top, tv] = fw('step', z, ctrl.mode, ref(1), d_cmd(:).*ones(n, 1), 0);
    x_est = tv.x;
    x_dot_est = tv.x_dot;
    theta_load_est = tv.theta_load;
    theta_sys_est = tv.theta_sys;
    unused = [t_dead, T_pwm]; %#ok<NASGU> (no dead-time compensation in the firmware)
end

function fw = start(ctrl, pwm_mode, n)
%START Build / load the MEX for this mode and rate, set its parameters from ctrl, warn about what it ignores.
    assert(n == 3, "firmware_control_task: the firmware has PHASES_COUNT = 3.");
    if ctrl.mode == 3
        error("firmware_control_task:mode", "The model-free law is simulation only (not in the firmware).");
    end
    if pwm_mode == 2 && ~ctrl.load_hv
        error("firmware_control_task:load", "The firmware's complementary mode has the load on HV.");
    end
    name = build_firmware_control(pwm_mode, round(1/ctrl.Ts));
    fw = str2func(name);
    P = struct("Ts", ctrl.Ts, "L", ctrl.L*ones(n, 1), "C", ctrl.C, "RL0", ctrl.R_L, "VD0", ctrl.VD, ...
               "R_meas", ctrl.R_meas(:), "Q_val", ctrl.Q_val(:), "Q_dot", ctrl.Q_dot(:), ...
               "plant_id", logical(ctrl.plant_id), "load_id", logical(ctrl.load_id));
    if ctrl.mode ~= 0
        if ~(ctrl.Kp_i > 0 && ctrl.Ki_i > 0)
            error("firmware_control_task:gains", "Closed loop needs Kp_i > 0 and Ki_i > 0 (controller_settings).");
        end
        P.Kp_pi = ctrl.Kp_i;  P.Ti_pi = ctrl.Kp_i/ctrl.Ki_i;
        P.Kp_fbl = ctrl.Kp_i;  P.Ti_fbl = ctrl.Kp_i/ctrl.Ki_i;
    end
    fw('init', P);

    ignored = strings(0);
    if ~ctrl.observer || ctrl.observer_method ~= 0
        ignored(end + 1) = "the observer setting (the firmware always runs its per-signal Kalman filter)";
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
