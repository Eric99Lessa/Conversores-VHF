function [Ad, Bd] = gssam_dlut_eval(d, dlut)
%GSSAM_DLUT_EVAL Linear interpolation of A_d, B_d from build_gssam_dlut tables.
%   Uses the mean of the phase duties (the table is for equal duties).
%   Same code as the "Lookup table" block of simulink/GSSAM_sim_discrete.slx.
%#codegen
    dm = mean(d);
    n_grid = numel(dlut.d_grid);
    step = dlut.d_grid(2) - dlut.d_grid(1);
    x = (dm - dlut.d_grid(1))/step;
    k = min(max(floor(x), 0), n_grid - 2);
    w = min(max(x - k, 0), 1);
    Ad = (1 - w)*dlut.Ad(:, :, k + 1) + w*dlut.Ad(:, :, k + 2);
    Bd = (1 - w)*dlut.Bd(:, :, k + 1) + w*dlut.Bd(:, :, k + 2);
end
