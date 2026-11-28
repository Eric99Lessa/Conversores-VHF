function [IL, Vout] = gssam_waveforms(res, p, t)
%GSSAM_WAVEFORMS Instantaneous waveforms reconstructed from the GSSAM harmonics.
%   [IL, Vout] = GSSAM_WAVEFORMS(res, p, t) evaluates
%       x(t) = X_0(t) + sum_n X_cn(t) cos(n w t) + X_sn(t) sin(n w t)
%   for every inductor current and the output voltage on the time vector t
%   (column). The harmonic states are interpolated from the simulation.

    t = t(:);
    X = interp1(res.t, res.X, t, 'linear');
    w = 2*pi/p.T;

    basis = ones(numel(t), res.n_basis);
    for n = 1:(res.n_basis - 1)/2
        basis(:, 2*n)     = cos(n*w*t);
        basis(:, 2*n + 1) = sin(n*w*t);
    end

    nb = res.n_basis;
    n_eq = p.n_phases + 1;
    signals = zeros(numel(t), n_eq);
    for i = 1:n_eq
        idx = (1:nb) + nb*(i - 1);
        signals(:, i) = sum(X(:, idx).*basis, 2);
    end
    IL = signals(:, 1:p.n_phases);
    Vout = signals(:, end);
end
