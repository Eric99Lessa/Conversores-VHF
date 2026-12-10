function sw = dcm_reference(c, options)
%DCM_REFERENCE Simscape switching run of a DCM-study case, loaded from dcm/reference when saved.
%   sw = DCM_REFERENCE(c) for one case of dcm_cases: the result of
%   simulate_converter(c.p, Plant="Simscape"), saved to dcm/reference/<c.name>_<stamp>.mat and
%   loaded from there by later calls with the same p (saved_runs; the GSSAM-only fields of p
%   ignored, as gssam/tools/switching_reference). Force=true simulates again.
%   Simscape's res.IL is the current toward the load side (positive in CCM in every case):
%   compare it with dcm_leg's physical IL (LV -> switch node) times +1 (source on LV) or -1.

    arguments
        c (1,1) struct
        options.Force (1,1) logical = false
    end
    folder = fullfile(fileparts(mfilename('fullpath')), "reference");
    ignore = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
              "expint_spp", "expint_dense_pts", "R_closed", "R_open", "t_dead_shift", ...
              "adc_noise_counts", "var_IL", "var_LV", "var_HV"];
    if ~options.Force
        [sw, file] = saved_runs("load", folder, c.name, c.p, Ignore=ignore);
        if ~isempty(sw)
            fprintf("  %s: loading %s\n", c.name, file);
            return
        end
    end
    fprintf("  %s: Simscape run\n", c.name);
    sw = simulate_converter(c.p, Plant="Simscape");
    sw = rmfield(sw, intersect(fieldnames(sw), "ctrl"));
    file = saved_runs("save", folder, c.name, c.p, sw);
    fprintf("  %s: saved %s (%.0f s)\n", c.name, file, sw.sim_time);
end
