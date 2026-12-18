function name = build_firmware_control(pwm_mode, rate_hz, options)
%BUILD_FIRMWARE_CONTROL Build the MEX of the firmware's control core for one PWM mode and control rate.
%   name = BUILD_FIRMWARE_CONTROL(pwm_mode, rate_hz) compiles Firmware/main/control_step.c (+ model.c,
%   observer.c, optim.c: the hardware-free part of the firmware) with firmware_control_mex.c into
%   firmware_control_mex_<pwm_mode>_<rate_hz> in this folder, and returns that name. pwm_mode: the
%   firmware's PWM_MODE (0 boost, 1 buck, 2 complementary), a compile-time choice there, so one binary per
%   mode; rate_hz: CONTROL_RATE_HZ (the identification's step uses it). The other selections:
%   PLANT_ID and LOAD_ID compiled in (switched at run time by the parameters), VOLTAGE_CTRL off,
%   IL_OUT_MEAS without the HV current sensor, as config.h ships. Rebuilds only when a source is newer than the
%   binary (Force=true: always). Board=true (the emulated bench): every selection as control_config.h has it, except
%   the PWM mode (firmware_control_mex_<pwm_mode>_board; rate_hz is not used).
%    The binaries are git-ignored (*.mex*).

    arguments
        pwm_mode (1,1) double {mustBeMember(pwm_mode, [0 1 2])}
        rate_hz (1,1) double {mustBeInteger, mustBePositive} = 1000
        options.Force (1,1) logical = false
        options.Board (1,1) logical = false
    end
    here = fileparts(mfilename("fullpath"));
    fw = fullfile(here, "..", "..", "..", "..", "Firmware", "main");
    assert(isfolder(fw), "build_firmware_control: Firmware/main not found at %s", fw);
    name = sprintf("firmware_control_mex_%d_%d", pwm_mode, rate_hz);
    if options.Board
        name = sprintf("firmware_control_mex_%d_board", pwm_mode);
    end
    out = fullfile(here, name + "." + mexext);

    core = ["control_step.c", "model.c", "observer.c", "optim.c", "gains.c", "telemetry.c"];
    src = [fullfile(here, "firmware_control_mex.c"), fullfile(fw, core)];
    hdr = dir(fullfile(fw, "*.h"));
    deps = [src, string(fullfile({hdr.folder}, {hdr.name}))];
    if ~options.Force && isfile(out)
        t_out = dir(out).datenum;
        t_dep = arrayfun(@(f) dir(f).datenum, deps);
        if all(t_dep <= t_out)
            return
        end
    end
    defs = ["-DPWM_MODE=" + pwm_mode, "-DCONTROL_RATE_HZ=" + rate_hz, "-DPLANT_ID=1", "-DLOAD_ID=1", ...
            "-DVOLTAGE_CTRL=0", "-DIL_OUT_MEAS=0"];
    if options.Board
        defs = "-DPWM_MODE=" + pwm_mode;
    end
    fprintf("  building %s (firmware control core)...\n", name);
    mex("-R2018a", "-silent", "-I" + fw, defs{:}, 'CFLAGS=$CFLAGS -std=gnu11 -Wall', ...
        "-outdir", here, "-output", name, src{:});
    clear(name);  % a rebuilt binary replaces the loaded one
end
