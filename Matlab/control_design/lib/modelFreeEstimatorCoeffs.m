function [c_y, c_d] = modelFreeEstimatorCoeffs(method, m, Ts, options)
%MODELFREEESTIMATORCOEFFS Kernels of the F estimate of the model-free control law.
%   [c_y, c_d] = MODELFREEESTIMATORCOEFFS(method, m, Ts) for the ultra-local model
%   y_dot = F + alpha*u (controlLawModelFreeExpr):
%       F_hat = c_y*y_win - alpha*(c_d*u_win)
%   y_win: the last 2m+1 samples of y (column, oldest first, the newest at the current
%   instant k), u_win: the 2m duties applied in between (column, oldest first; u_win(j)
%   held from sample j to j+1, so the newest is the previous period's duty).
%
%   method: the derivative kernel c_y (row, 2m+1), from observers/derivative_filters:
%     "Algebraic"      algebraic (integral) estimator, alg_est_coeffs
%     "SavitzkyGolay"  Savitzky-Golay of degree Degree (default 1) at the newest sample,
%                      savgol_coeffs
%   c_d (row, 2m) makes the estimate exact for any held duty when F is constant over the
%   window: with y_i = y_0 + Ts*sum_{j<i}(F + alpha*u_j), a kernel exact on ramps
%   (sum(c_y) = 0, sum(c_y.*t) = 1) gives c_y*y = F + alpha*sum_j u_j*Ts*sum_{i>j} c_y(i),
%   so c_d(j) = Ts*sum(c_y(j+1:end)) (sum(c_d) = 1: a weighted mean of the duty).

    arguments
        method (1,1) string {mustBeMember(method, ["Algebraic", "SavitzkyGolay"])}
        m (1,1) double {mustBeInteger, mustBePositive}
        Ts (1,1) double {mustBePositive}
        options.Degree (1,1) double {mustBeInteger, mustBePositive} = 1
    end
    switch method
        case "Algebraic"
            [~, c_y] = alg_est_coeffs(m, 2*m*Ts, Ts);
        case "SavitzkyGolay"
            [~, c_y] = savgol_coeffs(m, options.Degree, m, Ts);
    end
    c_y = c_y(:).';
    tail = cumsum(c_y, 'reverse');              % tail(j) = sum(c_y(j:end))
    c_d = Ts*tail(2:end);
end
