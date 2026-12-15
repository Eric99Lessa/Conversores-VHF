function x0 = dcm_steady_state(p, leg, N)
%DCM_STEADY_STATE Initial state of the GSSAM_DCM plant: periodic steady state at the duty p.d0.
%   x0 = DCM_STEADY_STATE(p, leg, N) (leg from dcm_leg, N the order): the fixed point of
%   dcm_harmonic_matrices with every phase in continuous conduction ("ccm" intervals: the diode of
%   the power flow's sign in the gate-off and dead-time intervals) and the gate duty the Controller
%   writes in open loop at p.d0 (Complementary: plus its dead-time compensation, the sign of the
%   current, i_dir*t_dead/T). In the GSSAM's states (current states i_dir*IL), as gssam_matrices'
%   x0. A start in DCM then settles within a few periods (as the switching plants' CCM start).

    nph = leg.n_phases;
    nh = 2*N + 1;
    h = leg.T/nph;
    d = p.d0*ones(1, nph);
    if leg.gating == leg.COMP
        d = d + leg.i_dir*leg.t_dead/leg.T;
    end
    t_start = (0:nph - 1)*h + leg.t_gate_delay - leg.T;
    ivs = struct('t0', zeros(nph, 8), 'dt', zeros(nph, 8), 's', zeros(nph, 8), 'n', zeros(nph, 1));
    for k = 1:nph
        iv = dcm_intervals(leg, d(k), 1, 0, 0, leg.V_src);        % "ccm"
        ivs.t0(k, :) = iv.t0;  ivs.dt(k, :) = iv.dt;  ivs.s(k, :) = iv.s;  ivs.n(k) = iv.n;
    end
    [A, B] = dcm_harmonic_matrices(ivs, N, leg, t_start);
    if leg.ESR > 0
        cv = zeros(nph, 8);  cc = zeros(nph, 8);  t0 = ivs.t0 + t_start(:);
        for k = 1:nph
            for i = 1:ivs.n(k)
                cv(k, i) = leg.VL(ivs.s(k, i), 2);  cc(k, i) = leg.IC(ivs.s(k, i));
            end
        end
        Pr = esr_products(t0, ivs.dt, cv, cc, ivs.n, N, leg.T);
        [A, B] = gssam_esr(A, B, nph, nh, leg.C, leg.R_load, leg.ESR, Pr, leg.L);
    end
    b = B*[leg.V_src; leg.VD; 0];
    S = [repmat(leg.i_dir, nph*nh, 1); ones(nh, 1)];
    x0 = S.*(-A\b);
end
