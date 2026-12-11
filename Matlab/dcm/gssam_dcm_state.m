function st = gssam_dcm_state(gssam_p)
%GSSAM_DCM_STATE Empty state of the GSSAM_DCM step (gssam_dcm_step), for the block's persistent copy.
%   st = GSSAM_DCM_STATE(gssam_p): the conduction intervals of the period in progress of each phase
%   (ivs: rows of t0, dt, s, count n; dcm_intervals) and its start t_start; the cache of sample
%   propagators: the last n_cache sets of intervals seen twice (keys) with their Phi and G (Van
%   Loan, the GSSAM's states); the last n_cache sets seen once (seen); the A, B in use when the
%   current set is not cached. Fixed sizes for code generation.

    leg = gssam_p.dcm;
    nph = leg.n_phases;
    nh = 2*gssam_p.order + 1;
    n = (nph + 1)*nh;
    n_cache = 32;                       % > the distinct sets of a periodic steady state (n_phases) with margin
    n_key = nph*(1 + 3*8);
    st.ivs = struct('t0', zeros(nph, 8), 'dt', zeros(nph, 8), 's', zeros(nph, 8), 'n', zeros(nph, 1));
    st.t_start = zeros(nph, 1);
    st.key = zeros(1, n_key);           % the current set: per phase [n, states, positions, lengths] (gssam_dcm_step)
    st.keys = zeros(n_cache, n_key);
    st.Phi = zeros(n, n, n_cache);
    st.G = zeros(n, 3, n_cache);
    st.n_cached = 0;
    st.next = 1;                        % round-robin slot to overwrite
    st.seen = zeros(n_cache, n_key);    % sets seen once (not cached: propagated by Taylor on the state)
    st.n_seen = 0;
    st.seen_next = 1;
    st.c = 0;                           % cache slot in use (0: Taylor with A, B below)
    st.A = zeros(n, n);
    st.B = zeros(n, 3);
    st.nrm = 0;                         % ||A Ts||_1
    st.n_steps = 0;                     % sets of intervals
    st.n_built = 0;                     % ... whose propagator was built and cached (expm)
    st.n_taylor = 0;                    % ... propagated by Taylor (first sight)
end
