function Pr = esr_products(t0, dt, cv, cc, nv, N, T)
%ESR_PRODUCTS Exact harmonic blocks of the ESR coupling between the phases of a GSSAM.
%   Pr = ESR_PRODUCTS(t0, dt, cv, cc, nv, N, T): phase k's period split into nv(k) intervals
%   [t0(k,q), t0(k,q) + dt(k,q)) (absolute times, only the position in the period T matters), with
%   cv(k,q) the coefficient of the load-side bus voltage in its inductor equation (L dz/dt gets
%   cv*V) and cc(k,q) that of its current in the bus capacitor's current (i_C gets cc*z) there.
%   With the ESR the bus voltage holds ESR*sum_j cc_j(t) z_j, so inductor i gets
%   ESR*cv_i(t)*cc_j(t)*z_j: Pr(:, :, i, j) is the real-basis matrix (nh = 2N + 1, [DC, cos 1,
%   sin 1, ...]) of that product function, built from the exact Fourier coefficients of
%   cv_i*cc_j (the overlaps of the two phases' intervals), each coefficient up to |k| <= N as the
%   models' own (gssam_matrices, dcm_phase_matrices). Multiplying the two truncated matrices
%   instead (A_iV*A_Vj) loses the product's mean: the DC of u^2 is d, the truncated product
%   sum |U_k|^2 (boost 1 Ohm, ESR 21 mOhm: 6 mV of DC error at order 12, 44 mV at order 0).
%   Code-generation compatible (fixed sizes from the inputs).

    nph = size(t0, 1);
    nh = 2*N + 1;
    m = (-N:N).';
    P1 = complex(zeros(nh));                      % complex = P1 * real (gssam_matrices)
    P1(N + 1, 1) = 1;
    for q = 1:N
        P1(N + 1 + q, 2*q) = 1/2;   P1(N + 1 + q, 2*q + 1) = -1j/2;
        P1(N + 1 - q, 2*q) = 1/2;   P1(N + 1 - q, 2*q + 1) =  1j/2;
    end
    P1i = inv(P1);
    Pr = zeros(nh, nh, nph, nph);
    for i = 1:nph
        for j = 1:nph
            Q = complex(zeros(4*N + 1, 1));       % coefficients k = -2N..2N of cv_i*cc_j
            for a = 1:nv(i)
                for b = 1:nv(j)
                    c = cv(i, a)*cc(j, b);
                    if c == 0 || dt(i, a) <= 0 || dt(j, b) <= 0, continue, end
                    % overlaps of [s1, e1) with [s2, e2) shifted by whole periods
                    s1 = mod(t0(i, a), T);  e1 = s1 + dt(i, a);
                    s2 = mod(t0(j, b), T);
                    for sh = -1:1
                        lo = max(s1, s2 + sh*T);  hi = min(e1, s2 + sh*T + dt(j, b));
                        if hi > lo
                            Q = Q + c*segment(lo, hi - lo, N, T);
                        end
                    end
                end
            end
            Tq = toeplitz(Q(2*N + 1 + (0:2*N)), Q(2*N + 1 - (0:2*N)));
            Pr(:, :, i, j) = real(P1i*Tq*P1);
        end
    end
end

function Q = segment(a, len, N, T)
% complex Fourier coefficients k = -2N..2N of the indicator of [a, a + len), kept for |k| <= N
    k = (-2*N:2*N).';
    Q = complex(zeros(size(k)));
    for i = 1:numel(k)
        if k(i) == 0
            Q(i) = len/T;
        elseif abs(k(i)) <= N
            Q(i) = exp(-1j*k(i)*2*pi*a/T)*(1 - exp(-1j*2*pi*k(i)*len/T))/(1j*2*pi*k(i));
        end
    end
end
