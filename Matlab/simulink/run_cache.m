function [res, file] = run_cache(action, p, opts, res)
%RUN_CACHE Saved Simscape / SPS runs of simulate_converter, shared by every study.
%   [res, file] = RUN_CACHE("load", p, opts) returns the newest saved run of
%   simulate_converter(p, opts...) in Matlab/reference_runs/ (git-ignored), or res = [] and
%   file = "" when none matches. file = RUN_CACHE("save", p, opts, res) saves res there (single output: the file).
%   opts: simulate_converter's options (Controller empty or Mode "Open": open loop).
%
%   A run matches when its key is equal. The key holds:
%     - p without the fields a switching plant does not use (gssam_fields below); open loop also
%       without the ADC noise fields (the controller's view only);
%     - the plant and the options that change the result (Controller, ControllerCode,
%       LoadCurrent, SideCircuits, SideSolver, LogWindows, SourceOperatingPoint); open loop:
%       the Controller only as "Open";
%     - an MD5 of the files that define the switching plants (plant_files): the subsystem
%       files, the component dictionaries and, in closed loop, the controller code
%       (converter_control/controller/*.m, Firmware/main/*.c, *.h); always the dead-time
%       compensation block's code (dead_time_compensation.m).
%   Not in the key: interleaved_3ph_converter.slx itself (an edit of the PWL or GSSAM variants
%   would otherwise rerun every reference), simulate_converter.m, and in open loop the
%   controller code (its open-loop path: the duty profile).
%   After changing one of those in a way that changes a Simscape / SPS result, run with
%   simulate_converter(..., Refresh=true).

    arguments
        action (1,1) string {mustBeMember(action, ["load", "save"])}
        p (1,1) struct
        opts (1,1) struct
        res = []
    end
    root = fileparts(fileparts(mfilename('fullpath')));        % Matlab/
    folder = fullfile(root, "reference_runs");
    key = cache_key(p, opts, root);
    prefix = lower(opts.Plant) + "_" + run_name(p);
    if action == "load"
        [res, file] = saved_runs("load", folder, prefix, key);
    else
        file = saved_runs("save", folder, prefix, key, res);
        res = file;                                % single output: the file name, as saved_runs
    end
end

function key = cache_key(p, opts, root)
    open_loop = isempty(opts.Controller) || string(opts.Controller.name) == "Open";
    gssam_fields = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
                    "lut_min_points", "lut_points_per_harmonic", "expint_spp", "expint_dense_pts", ...
                    "sensor_spp_gssam", "gssam_load", "R_closed", "R_open", "t_dead_shift"];
    noise_fields = ["adc_noise_counts", "var_IL", "var_LV", "var_HV"];
    drop = gssam_fields;
    if open_loop
        drop = [drop, noise_fields];
    end
    key.p = rmfield(p, intersect(fieldnames(p), drop));
    key.plant = opts.Plant;
    if open_loop
        key.controller = "Open";
    else
        key.controller = opts.Controller;
    end
    key.controller_code = opts.ControllerCode;
    key.load_current = opts.LoadCurrent;
    key.side_circuits = opts.SideCircuits;
    key.side_solver = opts.SideSolver;
    key.log_windows = opts.LogWindows;
    key.source_op = opts.SourceOperatingPoint;
    key.files = files_md5(plant_files(root, open_loop));
end

function files = plant_files(root, open_loop)
    files = [fullfile(root, "simulink", ["half_bridge_3ph", "half_bridge_3ph_sps", "side_circuit", ...
                                         "sensor_noise", "PWM_Shifter"] + ".slx"), ...
             list(fullfile(root, "components", "*.sldd")), ...
             fullfile(root, "converter_control", "controller", "dead_time_compensation.m")];   % open loop too
    if ~open_loop
        fw = fullfile(fileparts(root), "Firmware", "main");
        files = [files, list(fullfile(root, "converter_control", "controller", "*.m")), ...
                 list(fullfile(fw, "*.c")), list(fullfile(fw, "*.h"))];
    end
end

function f = list(pattern)
    d = dir(pattern);
    f = string(fullfile({d.folder}, {d.name}));
end

function h = files_md5(files)
    md = java.security.MessageDigest.getInstance('MD5');
    for f = sort(files)
        fid = fopen(f, 'r');
        bytes = fread(fid, Inf, '*uint8');
        fclose(fid);
        md.update(typecast(bytes, 'int8'));
    end
    h = string(sprintf('%02x', typecast(md.digest(), 'uint8')));
end
