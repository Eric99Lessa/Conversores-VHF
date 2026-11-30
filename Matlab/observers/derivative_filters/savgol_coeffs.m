function [c_val, c_der] = savgol_coeffs(m, d, x_eval, dx)
%SAVGOL_COEFFS Savitzky-Golay coefficients for the value and the first derivative.
%   [c_val, c_der] = SAVGOL_COEFFS(m, d, x_eval, dx): least-squares polynomial of degree d
%   on the window x = -m:m (2m+1 samples, oldest first, spacing dx), evaluated at x_eval
%   (x_eval = m: the newest sample, causal end-of-window estimate).
%   value = c_val*y, derivative = c_der*y, y the column of the window samples.
%   (Same as the local copies in the scripts of observers/.)

    if nargin < 4
        dx = 1;
    end

    x = (-m:m).';

    if d >= length(x)
        error('Polynomial degree d must be smaller than window length.');
    end

    if d < 1
        error('Polynomial degree d must be at least 1 for first derivative.');
    end

    % Design matrix
    A = zeros(length(x), d+1);
    for j = 0:d
        A(:, j+1) = x.^j;
    end

    % Value evaluation vector
    v_val = zeros(d+1, 1);
    for j = 0:d
        v_val(j+1) = x_eval^j;
    end

    % First derivative evaluation vector
    v_der = zeros(d+1, 1);
    for j = 1:d
        v_der(j+1) = j * x_eval^(j-1) / dx;
    end

    % Least-squares projection
    B = (A.' * A) \ A.';

    c_val = v_val.' * B;
    c_der = v_der.' * B;
end
