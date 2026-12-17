function [p, V, info] = loaded_start(p, options)
%LOADED_START Open-loop start of an AC source (generator / variac) at its loaded operating point.
%   [p, V] = LOADED_START(p): p.V_src_start = V, the mean source-bus voltage of the open-loop
%   steady state at duty p.d0 and load p.R_load (simulate_converter starts the bus capacitor and
%   the GSSAM state there instead of at the rectifier's no-load voltage), and p.src_op, the
%   source's Simscape state at the end of the last run (winding currents, rectifier, bus
%   capacitor: simulate_converter starts the source from it, with no dip from zero winding
%   currents). Found by short open-loop runs (simulate_converter, default plant), each started at
%   the last estimate and state (p.src_op if p has it): settle for at least Settle seconds, then
%   average over Periods AC periods; each run lasts a whole number of AC periods, so the source's
%   angle at its end is the one at t = 0. Repeated until the estimate moves less than Tol volts
%   (at most MaxRuns runs). info: the estimates of each run and the mean phase current of the
%   last one (I_L).
    arguments
        p (1,1) struct
        options.Settle (1,1) double = 10e-3      % [s] settling before the average (at least)
        options.Periods (1,1) double = 2         % AC periods averaged
        options.Tol (1,1) double = 0.02          % [V]
        options.MaxRuns (1,1) double = 4
    end
    [src_side, ~, src_circuit] = bus_sides(p);
    assert(ismember(src_circuit, ["Generator", "Variac"]), "loaded_start: the source is not an AC source.");
    T_ac = 1/ac_source_values(p).f;
    q = p;
    q.t_end = (ceil(options.Settle/T_ac) + options.Periods)*T_ac;
    if ~isfield(q, 'V_src_start')
        q.V_src_start = source_voltage(p);
    end
    info.V = zeros(1, 0);
    for k = 1:options.MaxRuns
        for nudge = 0:2          % a start value can make the diode bridge chatter (1000 consecutive
            try                  %   zero crossings, seen once at 32.994 V): retry 10 mV higher
                res = simulate_converter(q, SourceOperatingPoint=true);
                break
            catch e
                if nudge == 2 || ~contains(e.message, "zero crossing")
                    rethrow(e);
                end
                q.V_src_start = q.V_src_start + 0.01;
            end
        end
        W = options.Periods*T_ac;
        V = period_average(res.t, res.("V_" + src_side), W, res.t(end));   % the switching plants have no res.t_dc
        info.V(end + 1) = V;
        info.I_L = mean(period_average(res.t, res.IL, W, res.t(end)));
        q.src_op = res.src_op;   % the next run (and the caller's) starts from this state
        if abs(V - q.V_src_start) < options.Tol
            break                % q.V_src_start: within Tol of the loaded mean, and it simulates
        end
        q.V_src_start = V;
    end
    p.V_src_start = q.V_src_start;
    p.src_op = q.src_op;
    V = q.V_src_start;
end
