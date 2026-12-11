function [A, B] = dcm_harmonic_matrices(ivs, N, leg, t_start)
%DCM_HARMONIC_MATRICES Harmonic (GSSAM) matrices with any conduction intervals per phase.
%   [A, B] = DCM_HARMONIC_MATRICES(ivs, N, leg, t_start) (leg from dcm_leg): x_dot = A x + B u,
%   x the real Fourier coefficients [DC, cos(w t), sin(w t), ..., cos(N w t), sin(N w t)] of each
%   phase current (physical IL, LV -> switch node) and of the load-side bus voltage, u the GSSAM
%   input [V_src; VD; I_load] (I_load drawn from the load-side bus on top of the resistor
%   leg.R_load, Inf when the load is a current). Phase k's intervals are the first ivs.n(k)
%   entries of the rows k of ivs.t0, ivs.dt, ivs.s (dcm_intervals), from its period start
%   t_start(k) (absolute time; only its position within the period matters). Fixed sizes, for
%   code generation. The blocks of one phase: dcm_phase_matrices (the method is there).

    nph = leg.n_phases;
    nh = 2*N + 1;
    n = (nph + 1)*nh;
    T = leg.T;  w = 2*pi/T;  C = leg.C;
    ivk = ivs;
    A = zeros(n);
    B = zeros(n, 3);
    rV = nph*nh + (1:nh);
    for k = 1:nph
        r = (k - 1)*nh + (1:nh);
        ivk.t0(k, :) = ivs.t0(k, :) + t_start(k);
        [A(r, r), A(r, rV), A(rV, r), B(r, 1:2)] = dcm_phase_matrices(ivk, k, N, leg);
    end
    % load-side bus: resistor and harmonic rotation (real basis: [cos; sin] pairs), load current
    AVV = -eye(nh)/(C*leg.R_load);
    for m = 1:N
        AVV(2*m, 2*m + 1) = -m*w;
        AVV(2*m + 1, 2*m) = m*w;
    end
    A(rV, rV) = AVV;
    B(rV(1), 3) = -1/C;
end
