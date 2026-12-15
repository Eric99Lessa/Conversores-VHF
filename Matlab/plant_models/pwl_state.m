function s = pwl_state(leg, x0, d0)
%PWL_STATE Initial state of the PWL plant (exact event-driven switched model, pwl_step).
%   s = PWL_STATE(leg, x0, d0) (leg from dcm_leg) starts the interleaved leg at t = 0 at
%   x0 = [IL_1..IL_n; V_load] (physical IL: LV -> switch node), every phase in the period it
%   started at (k-1)T/n + t_gate_delay - T with the gate duty d0(k). Fields: t, V_src (the source-bus voltage),
%   I_load (current drawn from the load-side bus besides the resistor leg.R_load), z = [IL; V_load; 1],
%   idle (phase at zero current, not conducting), next_start (start of each phase's next period),
%   and the gate schedule of the period in progress per phase: sched_t (absolute start of each
%   gate interval, rows = phases), sched_g (gate code, dcm_gates), sched_n (intervals in use).
%   Fixed sizes, for code generation (the PWL converter block runs it compiled).

    n = leg.n_phases;
    x0 = x0(:);
    s.t = 0;
    s.V_src = leg.V_src;                % source-bus voltage (the caller may change it)
    s.I_load = leg.I_load0;             % current drawn from the load-side bus besides leg.R_load (the caller may change it)
    s.z = [x0; 1];                      % [IL; v_C; 1]: v_C the load-side capacitor's own voltage
    s.V_bus = x0(n + 1);                % load-side bus voltage at the last sample (v_C + ESR*i_C)
    s.idle = x0(1:n) == 0;
    s.next_start = (0:n - 1).'*leg.T/n + leg.t_gate_delay;
    s.sched_t = zeros(n, 4);
    s.sched_g = zeros(n, 4);
    s.sched_n = zeros(n, 1);
    for k = 1:n
        [t0, gate, ng] = dcm_gates(leg, d0(k));
        s.sched_t(k, :) = s.next_start(k) - leg.T + t0;
        s.sched_g(k, :) = gate;
        s.sched_n(k) = ng;
    end
end
