function y = plant_average(res, name, k, T, t)
%PLANT_AVERAGE The plant's signal averaged over T, centred, at times t.
%   y = PLANT_AVERAGE(res, name, k, T, t): column k of the true signal name ("IL", "V_LV",
%   "V_HV") of a simulate_converter result, mean over [t - T/2, t + T/2] (period_average). The
%   true signal is the GSSAM's dense output res.win when it was logged over the whole run
%   (simulate_converter LogWindows=[0 t_end]), else res.t / res.(name). NaN where the window
%   leaves the run. Used by plot_control_results (PlantAverage) and write_tests_data.
    r = res;
    if isfield(res, 'win') && ~isempty(res.win.t) && res.win.t(1) <= res.t(1) + res.est.t(2) ...
            && res.win.t(end) >= res.t(end) - res.est.t(2)
        r = res.win;
    end
    y = period_average(r.t, r.(name)(:, k), T, t(:) + T/2);
    y(t(:) + T/2 > r.t(end)) = NaN;
end
