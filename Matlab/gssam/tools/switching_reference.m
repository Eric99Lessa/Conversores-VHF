function sw = switching_reference(p, options)
%SWITCHING_REFERENCE Switching-model (Simscape) result of the GSSAM study, saved runs reused.
%   sw = SWITCHING_REFERENCE(p) returns simulate_converter(p, Plant="Simscape"), which loads a
%   saved run with the same parameters when there is one (run_cache, Matlab/reference_runs/).
%   sw = SWITCHING_REFERENCE(p, Force=true) simulates again (Refresh=true).
%   sw.reference names the run (the old gssam/reference file name for runs imported from there,
%   else the run_cache file name): GSSAM runs fed with its measured load current are cached
%   under it (run_gssam_study).

    arguments
        p (1,1) struct
        options.Force (1,1) logical = false
    end
    sw = simulate_converter(p, Plant="Simscape", Refresh=options.Force);
    if ~isfield(sw, 'reference')
        sw.reference = sw.cache_name;      % the saved file: the same name when loaded again
    end
end
