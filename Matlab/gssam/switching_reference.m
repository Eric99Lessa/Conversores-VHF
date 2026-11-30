function sw = switching_reference(p, options)
%SWITCHING_REFERENCE Switching-model (Simscape) result, loaded from file when available.
%   sw = SWITCHING_REFERENCE(p) returns the result of simulate_switching(p)
%   (fields t, IL, V_LV, V_HV, I_load, sim_time, init_time, exec_time). The switching model
%   is slow, so each run is saved to gssam/reference/switching_<stamp>.mat
%   together with its p; later calls with the same parameters load that file
%   instead of simulating. If no saved run matches p, the model is simulated
%   and the result saved.
%
%   sw = SWITCHING_REFERENCE(p, Force=true) simulates even if a matching file exists.
%   sw.reference is the name of the saved run (switching_<stamp>): GSSAM runs fed with its
%   measured load current are cached under it (run_gssam_study).
%   A run matches when every field of p that affects the switching model is equal
%   (fields used only by the GSSAM, listed in gssam_only below, are ignored).

    arguments
        p (1,1) struct
        options.Force (1,1) logical = false
    end

    ref_dir = fullfile(fileparts(mfilename('fullpath')), "reference");
    if ~isfolder(ref_dir)
        mkdir(ref_dir);
    end

    if ~options.Force
        files = dir(fullfile(ref_dir, "switching_*.mat"));
        for f = flip(files.')                       % newest stamp first
            saved = load(fullfile(f.folder, f.name), 'p');
            if same_params(saved.p, p)
                fprintf("  Switching model: loading %s\n", f.name);
                data = load(fullfile(f.folder, f.name), 'sw');
                sw = data.sw;
                [~, sw.reference] = fileparts(f.name);   % which saved run (older files lack it)
                return
            end
        end
        fprintf("  Switching model: no saved run with these parameters\n");
    end

    sw = simulate_switching(p);
    sw.reference = "switching_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    file = fullfile(ref_dir, sw.reference + ".mat");
    save(file, 'sw', 'p');
    fprintf("  Switching model: saved to %s\n", file);
end

function same = same_params(a, b)
    gssam_only = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
                  "lut_min_points", "lut_points_per_harmonic", "expint_spp", "expint_dense_pts", "sensor_spp_gssam", "gssam_load", ...
                  "R_closed", "R_open"];   % R_closed/R_open: copies of p.components values
    % p.components (component dictionaries) is newer than some saved runs: those
    % match when the values copied to p (L, R_L, C, VD, R_on) are equal
    if xor(isfield(a, 'components'), isfield(b, 'components'))
        gssam_only(end+1) = "components";
    end
    fa = setdiff(string(fieldnames(a)), gssam_only);
    fb = setdiff(string(fieldnames(b)), gssam_only);
    same = isequal(sort(fa), sort(fb));
    for f = fa.'
        if ~same
            return
        end
        same = isequaln(a.(f), b.(f));
    end
end
