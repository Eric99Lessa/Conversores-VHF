function out = gssam_block_params(in, order, source)
%GSSAM_BLOCK_PARAMS Convert between p (gssam_params) and the Simulink block struct.
%   gssam_p = GSSAM_BLOCK_PARAMS(p, order, source) makes the numeric struct
%   passed to the MATLAB Function blocks (they cannot take strings):
%     L, C, R_L, R_load, T, Ts (model step = T_ctrl), n (states), order, n_phases, switch_mode,
%     converter (0 Boost, 1 Buck, 2 BuckBoost), numeric (1 numeric, 0 symbolic)
%   p = GSSAM_BLOCK_PARAMS(gssam_p) rebuilds the fields gssam_matrices needs.

    converters = ["Boost", "Buck", "BuckBoost"];
    if nargin == 1                                   % block struct -> p
        out = struct('L', in.L, 'C', in.C, 'R_L', in.R_L, 'R_load', in.R_load, 'T', in.T, ...
                     'n_phases', in.n_phases, 'switch_mode', in.switch_mode, ...
                     'converter', converters(in.converter + 1));
        return
    end
    out = struct('L', in.L, 'C', in.C, 'R_L', in.R_L, 'R_load', in.R_load, 'T', in.T, ...
                 'n', (2*order + 1)*(in.n_phases + 1), 'order', order, 'Ts', in.T_ctrl, ...
                 'n_phases', in.n_phases, 'switch_mode', in.switch_mode, ...
                 'converter', find(converters == in.converter) - 1, ...
                 'numeric', double(source == "numeric"));
end
