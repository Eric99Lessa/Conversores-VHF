function out_dir = gssam_order_dir(order, p)
%GSSAM_ORDER_DIR Folder holding the generated gssam_ss.m of one model/order.
%   The folder name includes converter, phases and switch mode so that
%   changing gssam_params never reuses a model built for another circuit.
    gssam_root = fileparts(mfilename('fullpath'));
    tag = sprintf("%s_%dph_sw%d", p.converter, p.n_phases, p.switch_mode);
    out_dir = fullfile(gssam_root, "generated", tag, "order_" + order);
end
