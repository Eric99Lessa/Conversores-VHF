function out_dir = use_gssam_order(order, p, options)
%USE_GSSAM_ORDER Put exactly one generated gssam_ss.m on the MATLAB path.
%   Every order defines a function with the same name (gssam_ss), which is
%   what the MATLAB Function blocks of the GSSAM plant (interleaved_3ph_converter.slx) call. This removes all
%   generated order folders from the path and adds only the requested one.
%
%   out_dir = USE_GSSAM_ORDER(order, p) also returns the folder of that order:
%   generated/<converter>_<n>ph_sw<mode>/order_<order>, so changing gssam_params
%   never reuses a model built for another circuit.
%   out_dir = USE_GSSAM_ORDER(order, p, AddToPath=false) only returns the folder.

    arguments
        order (1,1) double
        p (1,1) struct
        options.AddToPath (1,1) logical = true
    end

    gssam_root = fileparts(mfilename('fullpath'));
    tag = sprintf("%s_%dph_sw%d", p.converter, p.n_phases, p.switch_mode);
    out_dir = fullfile(gssam_root, "generated", tag, "order_" + order);
    if ~options.AddToPath
        return
    end

    entries = strsplit(path, pathsep);
    generated = entries(startsWith(entries, fullfile(gssam_root, "generated")));
    if ~isempty(generated)
        rmpath(generated{:});
    end
    if ~isfile(fullfile(out_dir, "gssam_ss.m"))
        error("use_gssam_order:missing", "Order %d not built yet: run build_gssam(%d, p).", order, order);
    end
    addpath(out_dir);
    rehash path
end
