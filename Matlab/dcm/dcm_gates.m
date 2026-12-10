function [t0, gate] = dcm_gates(p, leg, d, comp)
%DCM_GATES Gate intervals of one phase over one PWM period, from its pulse start.
%   [t0, gate] = DCM_GATES(p, leg, d, comp): t0 (row) the start of each interval in [0, T)
%   (t0(1) = 0), gate the gated IGBT in it: 0 none, 1 low, 2 high. d is the switched IGBT's
%   duty (p.d0 convention). The MCPWM output A starts the period:
%     Low gating (Boost)   low on [0, dT)
%     High gating (Buck)   high on [0, dT)
%     Complementary        D_bot = d + comp*t_dead/T (comp = sign of the phase current: the
%                          controller's dead-time compensation, control_task pwm_update_duty;
%                          0 without it); every turn-on t_dead after its PWM edge:
%                          none [0, t_dead), low [t_dead, D_bot T), none [D_bot T, D_bot T + t_dead),
%                          high [D_bot T + t_dead, T)
%   The gate-driver delay shifts the whole period (the caller adds p.t_gate_delay to its start).

    T = p.T;
    switch leg.gating
        case "Low"
            t0 = [0, d*T];   gate = [1, 0];
        case "High"
            t0 = [0, d*T];   gate = [2, 0];
        otherwise
            db = min(max(d + comp*p.t_dead/T, 0), 1 - p.t_dead/T);
            t0 = [0, p.t_dead, db*T, db*T + p.t_dead];
            gate = [0, 1, 0, 2];
    end
    keep = [true, diff(t0) > 0];           % drop empty intervals (d = 0)
    keep(t0 >= T) = false;
    t0 = t0(keep);  gate = gate(keep);
end
