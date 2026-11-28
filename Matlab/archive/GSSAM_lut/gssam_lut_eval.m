function [A, B] = gssam_lut_eval(d, lut)
%GSSAM_LUT_EVAL Linear interpolation of A(d), B(d) from the tables of build_gssam_lut.
%   Same code as the "Lookup table" MATLAB Function block in
%   simulink/GSSAM_sim.slx, so the interpolation error can also be measured
%   outside Simulink. Duties outside the grid are clamped to its ends.
%#codegen
    A = lut.A0;
    B = lut.B0;
    n_grid = numel(lut.d_grid);
    step = lut.d_grid(2) - lut.d_grid(1);
    for i = 1:numel(d)
        x = (d(i) - lut.d_grid(1))/step;            % position on the grid (0-based)
        k = min(max(floor(x), 0), n_grid - 2);      % lower grid index (0-based)
        w = min(max(x - k, 0), 1);                  % interpolation weight
        A = A + (1 - w)*lut.dA(:, :, k + 1, i) + w*lut.dA(:, :, k + 2, i);
        B = B + (1 - w)*lut.dB(:, :, k + 1, i) + w*lut.dB(:, :, k + 2, i);
    end
end
