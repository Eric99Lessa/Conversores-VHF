function m = step_metrics(res, p, T_avg)
%STEP_METRICS Step response of one closed-loop run, as the plant did it and as the controller saw it.
%   m = STEP_METRICS(res, p) (res of simulate_converter with a closed-loop Controller, res.est;
%   p its parameters) returns a one-row table. STEP_METRICS(res, p, T_avg): the plant's current
%   averaged over T_avg instead of one PWM period (e.g. a variac's rectifier ripple period, 1/360 s).
%   Plant (true phase-mean current, averages over T_avg centred, every T/4):
%     rise_ms, settling_ms (2 %), overshoot_pct, ss_error_A (mean of the last 10 ms - reference),
%     pre_step_error_A (largest deviation from the initial reference, 5 ms to the step: bumpless
%     start / holding; with an open-loop start, how far the plant was from rest), phase_spread_A (largest - smallest phase over the last 10 ms), V_load_V
%   Controller (res.est: the phase-mean current it used every T_ctrl, through a 5 ms moving mean,
%   else the ADC noise alone crosses a 2 % band):
%     est_rise_ms, est_settling_ms, est_overshoot_pct, est_final_error_A (raw mean of the last
%     50 ms - reference), est_current_var_A2 / est_duty_var (variance of the raw phase-U current
%     and duty over the last 50 ms: noise)
%   Rise 10-90 %; times from the first control update with the new reference.

    arguments
        res (1,1) struct
        p (1,1) struct
        T_avg (1,1) double {mustBePositive} = p.T
    end
    ref0 = res.ctrl.IL_ref_profile.v(1, 1);  ref1 = res.ctrl.IL_ref_profile.v(end, 1);
    t_upd = ceil(res.ctrl.IL_ref_profile.t(2)/p.T_ctrl)*p.T_ctrl;   % first update with the new reference

    % plant
    t = (T_avg:p.T/4:p.t_end - T_avg).';
    IL_avg = period_average(res.t, res.IL, T_avg, t + T_avg/2);       % centred average, per phase
    I = mean(IL_avg, 2);
    after = t >= t_upd;
    [rise, settle, over] = response((I(after) - ref0)/(ref1 - ref0), t(after) - t_upd);
    last = t >= p.t_end - 0.01;
    pre = t >= 0.005 & t < t_upd;
    [~, load_side] = bus_sides(p);
    m = table(1e3*rise, 1e3*settle, over, mean(I(last)) - ref1, max(abs(I(pre) - ref0)), ...
              max(mean(IL_avg(last, :), 1)) - min(mean(IL_avg(last, :), 1)), ...
              mean(interp1(res.t, res.("V_" + load_side), t(last))), ...
              'VariableNames', ["rise_ms", "settling_ms", "overshoot_pct", "ss_error_A", ...
                                "pre_step_error_A", "phase_spread_A", "V_load_V"]);

    % controller
    e = res.est;
    Ie = mean(e.IL, 2);
    k0 = find(e.t >= t_upd - 1e-12, 1);
    I_mov = movmean(Ie, round(5e-3/p.T_ctrl));
    [rise, settle, over] = response((I_mov(k0:end) - ref0)/(ref1 - ref0), e.t(k0:end) - e.t(k0));
    last = e.t >= e.t(end) - 0.05;
    m = [m, table(1e3*rise, 1e3*settle, over, mean(Ie(last)) - ref1, var(e.IL(last, 1)), var(e.duty(last, 1)), ...
                  'VariableNames', ["est_rise_ms", "est_settling_ms", "est_overshoot_pct", ...
                                    "est_final_error_A", "est_current_var_A2", "est_duty_var"])];
end

function [rise, settle, over] = response(y, t)
%RESPONSE 10-90 % rise time, 2 % settling time and overshoot [%] of a normalised step response y(t).
    rise = t(find(y >= 0.9, 1)) - t(find(y >= 0.1, 1));
    if isempty(rise), rise = NaN; end
    out = find(abs(y - 1) > 0.02, 1, 'last');
    settle = NaN;
    if isempty(out), settle = 0; elseif out < numel(t), settle = t(out + 1); end
    over = 100*max(0, max(y) - 1);
end
