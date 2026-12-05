function sw = switching_reference(p, options)
%SWITCHING_REFERENCE Switching-model (Simscape) result, loaded from file when available.
%   sw = SWITCHING_REFERENCE(p) returns the result of simulate_converter(p, Plant="Simscape")
%   (fields t, IL, V_LV, V_HV, I_load, sim_time, init_time, exec_time). The switching model
%   is slow, so each run is saved to gssam/reference/<run_name(p)>_switching_<stamp>.mat
%   together with its p; later calls with the same parameters load that file
%   instead of simulating. If no saved run matches p, the model is simulated
%   and the result saved.
%
%   sw = SWITCHING_REFERENCE(p, Force=true) simulates even if a matching file exists.
%   sw.reference is the name of the saved run (<run_name(p)>_switching_<stamp>): GSSAM runs fed with its
%   measured load current are cached under it (run_gssam_study).
%   A run matches when every field of p that affects the switching model is equal
%   (fields used only by the GSSAM, listed in gssam_only below, are ignored).

    arguments
        p (1,1) struct
        options.Force (1,1) logical = false
    end

    ref_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), "reference");   % gssam/reference
    gssam_only = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
                  "lut_min_points", "lut_points_per_harmonic", "expint_spp", "expint_dense_pts", "sensor_spp_gssam", "gssam_load", ...
                  "R_closed", "R_open", "t_dead_shift", ...  % R_closed/R_open: copies of p.components values;
                  "adc_noise_counts", "var_IL", "var_LV", "var_HV"];   % t_dead_shift: GSSAM pulse delay only;
                                                           % ADC noise: the controller's view only (open-loop runs)

    if ~options.Force
        [sw, file] = saved_runs("load", ref_dir, run_name(p) + "_switching", p, Ignore=gssam_only);
        if ~isempty(sw)
            [~, sw.reference] = fileparts(file);     % which saved run (older files lack it)
            fprintf("  Switching model: loading %s\n", sw.reference);
            return
        end
        fprintf("  Switching model: no saved run with these parameters\n");
    end

    sw = simulate_converter(p, Plant="Simscape");
    sw.reference = run_name(p) + "_switching_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    file = fullfile(ref_dir, sw.reference + ".mat");
    save(file, 'sw', 'p');
    fprintf("  Switching model: saved to %s\n", file);
end
