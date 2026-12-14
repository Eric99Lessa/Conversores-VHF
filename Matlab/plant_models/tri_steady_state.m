function x0 = tri_steady_state(tp, d0)
%TRI_STEADY_STATE Initial state of the Triangle plant: the averaged model's CCM steady state at duty d0.
%   x0 = TRI_STEADY_STATE(tp, d0) solves A x + B u = 0 (tri_matrices) in CCM, the state Simscape
%   and PWL start from (the GSSAM's CCM waveforms at t = 0), u = [tp.V_src; tp.VD; tp.I_load0
%   (current load)]. d0: one value or one per phase. The model's own DCM steady state is not offered:
%   g and kappa depend on the solution's voltages (a fixed point on them flips between the modes), and
%   starting there gave larger errors than the CCM start Simscape uses (findings.md).

    n = tp.n_phases;
    d = d0(:).*ones(n, 1);
    u = [tp.V_src; tp.VD; tp.I_load0*tp.current_load];
    [A, B] = tri_matrices(tp, d, ones(n, 1), zeros(n, 1));
    x0 = -A\(B*u);
end
