function meas = filter_adc_sample(d, samplings, seed)
%FILTER_ADC_SAMPLE The controller's measurements at the control instants d.tk, one set per ADC sampling.
%   The instantaneous waveforms d.wave (switching ripple included) go through the sensor RC
%   (cutoff p.f_sensor, discrete at the waveform's step T/30, as sensor_noise) and each ADC
%   reading adds the noise of one reading (p.var_*; readings independent, fixed seed per source;
%   noise drawn once per rate). Rate 0, burst: p.adc_samples readings at the
%   control instant, averaged (adc.c adc_read_avg; back-to-back, much shorter than a PWM period).
%   Rate > 0, DMA: IL1..ILn, V_LV and V_HV converted in turn every 1/(n_ch rate), as the model
%   (controller_settings adc_block_coeffs, sensor_noise): the control instant is a reading of
%   channel 1, the newest reading of channel c is mod(1 - c, n_ch)/(n_ch rate) old; the
%   M = rate*T_ctrl readings of each channel before the instant reduced to their mean.
%   seed: of the noise (default 0, the studies' runs); every signal and reading draws its own
%   noise from it.
%   samplings: table with a column rate (0: burst; > 0: DMA rate per channel [Hz]).
%   (Moved out of compare_filters, 2026-12-08: compare_dma_noise uses it too.)
%   meas(s).IL (N x n, as measured), .LV, .HV, and .g = the variance of [IL (n); V_LV; V_HV]
%   over the burst's (the filters' measurement noise is scaled by it).
    p = d.p;  n = p.n_phases;  Ts = p.T_ctrl;  tk = d.tk;  N = numel(tk);
    w = d.wave;
    U = [w.IL, w.V_LV(:), w.V_HV(:)];                  % [IL (n), V_LV, V_HV]
    sd = sqrt([p.var_IL*ones(1, n), p.var_LV, p.var_HV]);   % noise of one reading
    % sensor RC; the run starts in the periodic steady state: its first period, repeated
    % before t = 0 (K periods, > the first block + 5 time constants), sets the filter's state
    dt = w.t(2) - w.t(1);
    first = w.t < p.T - dt/2;
    K = ceil((Ts + 5/(2*pi*p.f_sensor))/p.T);
    t_ext = [reshape(w.t(first) + p.T*(-K:-1), [], 1); w.t];
    a = exp(-2*pi*p.f_sensor*dt);
    Y = filter(1 - a, [1, -a], [repmat(U(first, :), K, 1); U], a*U(1, :));
    if nargin < 3, seed = 0; end
    rng(seed, 'twister');
    burst = interp1(t_ext, Y, tk) + sd.*squeeze(mean(randn(N, n + 2, p.adc_samples), 3));
    n_ch = n + 2;                                       % DMA: IL1..ILn, V_LV, V_HV
    rates = unique(samplings.rate(samplings.rate > 0)).';
    S = cell(numel(rates), n_ch);                       % readings (N x M), oldest first
    for i = 1:numel(rates)
        M = round(rates(i)*Ts);
        for c = 1:n_ch
            tau = mod(1 - c, n_ch)/(n_ch*rates(i));    % age of the newest reading
            t_rel = -tau - (M - 1:-1:0)/rates(i);       % reading times - tk
            S{i, c} = interp1(t_ext, Y(:, c), tk + t_rel) + sd(c)*randn(N, M);
        end
    end
    meas = struct('IL', {}, 'LV', {}, 'HV', {}, 'g', {});
    for s = 1:height(samplings)
        z = burst;  g = ones(1, n + 2);
        if samplings.rate(s) > 0
            i = find(rates == samplings.rate(s));
            for c = 1:n_ch
                z(:, c) = mean(S{i, c}, 2);
                g(c) = p.adc_samples/size(S{i, c}, 2);  % variance of the mean of M readings over the burst's
            end
        end
        meas(s) = struct('IL', z(:, 1:n), 'LV', z(:, n + 1), 'HV', z(:, n + 2), 'g', g);
    end
end
