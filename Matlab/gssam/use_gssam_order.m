function use_gssam_order(order, p)
%USE_GSSAM_ORDER Put exactly one generated gssam_ss.m on the MATLAB path.
%   Every order defines a function with the same name (gssam_ss), which is
%   what the MATLAB Function block in GSSAM_sim.slx calls. This removes all
%   generated order folders from the path and adds only the requested one.

    gssam_root = fileparts(mfilename('fullpath'));
    entries = strsplit(path, pathsep);
    generated = entries(startsWith(entries, fullfile(gssam_root, "generated")));
    if ~isempty(generated)
        rmpath(generated{:});
    end

    out_dir = gssam_order_dir(order, p);
    if ~isfile(fullfile(out_dir, "gssam_ss.m"))
        error("use_gssam_order:missing", "Order %d not built yet: run build_gssam(%d, p).", order, order);
    end
    addpath(out_dir);
    rehash path
end
