function [t0, gate, ng] = dcm_gates(leg, d)
%DCM_GATES Gate intervals of one phase over one PWM period, from its pulse start.
%   [t0, gate, ng] = DCM_GATES(leg, d) (leg from dcm_leg): the first ng entries of t0 (1 x 4) are
%   the start of each interval in [0, T) (t0(1) = 0), of gate the gated IGBT in it: 0 none,
%   1 low, 2 high (fixed size for code generation; the rest is unused). d is the switched IGBT's
%   duty as the Controller writes it (D_bot, or D_top in the buck: leg.u_low), with the
%   Controller's dead-time compensation already in it. As the model's MCPWM:
%     Low gating (Boost)   low on [0, dT)
%     High gating (Buck)   high on [0, dT)
%     Complementary        D_bot = d; every turn-on t_dead after its PWM edge:
%                          none [0, t_dead), low [t_dead, D_bot T), none [D_bot T, D_bot T + t_dead),
%                          high [D_bot T + t_dead, T)
%   Empty intervals (d = 0 or 1, or the duty clamped at a dead time) are dropped.
%   IGBT delays (igbt_timing): the caller starts the period leg.t_gate_delay after the PWM edge; the single
%   switch's pulse is leg.t_ext longer, the complementary dead time leg.t_dead is the effective one.

    T = leg.T;
    d = min(max(d, 0), 1);
    if leg.gating == leg.COMP
        db = min(max(d, leg.t_dead/T), 1 - leg.t_dead/T);   % edges in order
        raw = [0, leg.t_dead, db*T, db*T + leg.t_dead];
        graw = [0, 1, 0, 2];
        m = 4;
    else
        raw = [0, min(d*T + leg.t_ext*(d > 0), T), T, T];   % the turn-off delay lengthens the pulse
        graw = [leg.gating, 0, 0, 0];                        % LOW = 1, HIGH = 2: the gate codes
        m = 2;
    end
    t0 = zeros(1, 4);
    gate = zeros(1, 4);
    ng = 0;
    for j = 1:m
        t_end = T;
        if j < m, t_end = raw(j + 1); end
        if t_end > raw(j) && raw(j) < T
            ng = ng + 1;
            t0(ng) = raw(j);
            gate(ng) = graw(j);
        end
    end
end
