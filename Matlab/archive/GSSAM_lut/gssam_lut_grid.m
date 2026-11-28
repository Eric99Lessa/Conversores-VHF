function d_grid = gssam_lut_grid(order, p)
%GSSAM_LUT_GRID Uniform duty grid for the lookup tables of a given GSSAM order.
%   d_grid = GSSAM_LUT_GRID(order, p) returns a column on [0, 1] with
%   max(p.lut_min_points, p.lut_points_per_harmonic*order + 2) points.
%   The matrices contain terms like sin(2*pi*n*d), n <= order, so the grid
%   is refined with the order to keep the interpolation error small.
    n_points = max(p.lut_min_points, p.lut_points_per_harmonic*order + 2);
    d_grid = linspace(0, 1, n_points).';
end
