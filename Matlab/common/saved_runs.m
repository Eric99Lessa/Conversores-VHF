function [res, file] = saved_runs(action, folder, prefix, p, res, options)
%SAVED_RUNS Save one simulation result to disk, or find a saved one with the same parameters.
%   [res, file] = SAVED_RUNS("load", folder, prefix, p) looks for the newest
%   <folder>/<prefix>_<stamp>.mat whose saved p matches p and returns its
%   result; res = [] and file = "" when none matches.
%   file = SAVED_RUNS("save", folder, prefix, p, res) saves res and p to
%   <folder>/<prefix>_<stamp>.mat right away (so a crash later loses nothing).
%
%   Parameters match when every field of p is equal, except those listed in
%   Ignore=[...] (fields that do not change the result, e.g. time limits).
%   Used by run_order_study to keep each GSSAM order in plant_models/results/runs/, and by
%   run_cache (Matlab/reference_runs/: simulate_converter's Simscape / SPS runs).

    arguments
        action (1,1) string {mustBeMember(action, ["load", "save"])}
        folder (1,1) string
        prefix (1,1) string
        p (1,1) struct
        res = []
        options.Ignore (1,:) string = string.empty
    end

    if ~isfolder(folder)
        mkdir(folder);
    end

    if action == "save"
        file = fullfile(folder, prefix + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat");
        save(file, 'res', 'p');
        res = file;                                  % single output: the file name
        return
    end

    res = [];
    file = "";
    files = dir(fullfile(folder, prefix + "_*.mat"));
    for f = flip(files.')                            % newest stamp first
        saved = load(fullfile(f.folder, f.name), 'p');
        if isfield(saved, 'p') && same_params(saved.p, p, options.Ignore)
            file = string(fullfile(f.folder, f.name));
            data = rmfield(load(file), 'p');
            res = data.(string(fieldnames(data)));     % 'res', or 'sw' (older switching runs)
            return
        end
    end
end

function same = same_params(a, b, ignore)
    % p.components (component dictionaries) is newer than some saved runs: those
    % match when the values copied to p (L, R_L, C, VD, R_on) are equal
    if xor(isfield(a, 'components'), isfield(b, 'components'))
        ignore = [ignore(:).', "components"];
    end
    fa = setdiff(string(fieldnames(a)), ignore);
    fb = setdiff(string(fieldnames(b)), ignore);
    same = isequal(sort(fa), sort(fb));
    for f = fa.'
        if ~same
            return
        end
        same = isequaln(a.(f), b.(f));
    end
end
