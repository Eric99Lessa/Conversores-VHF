function [A, B] = gssam_matrices(d, order, p)
%GSSAM_MATRICES GSSAM matrices A(d), B(d) built numerically (no symbolic model).
%   [A, B] = GSSAM_MATRICES(d, order, p) returns, for the duty vector d
%   (one value per phase), the matrices of the GSSAM of that order:
%       x_dot = A*x + B*[V_src; VD; I_load]
%   with x the Fourier coefficients [DC, cos(w t), sin(w t), ..., cos(N w t),
%   sin(N w t)] of each inductor current and then of the load-side bus voltage
%   (N = order). Buses named by side (bus_sides): boost V_src = V_LV, state V_HV;
%   buck V_src = V_HV, state V_LV.
%   Uses p.converter, p.switch_mode, p.n_phases, p.L, p.R_L, p.R_load, p.T and the
%   load-side capacitance (load_capacitance(p): p.C_HV in the boost, p.C_LV in the buck).
%   p may also be the gssam_p of simulate_converter (numeric fields only, as the Simulink blocks
%   that call this need): p.boost (1 boost, 0 buck) and p.C instead of p.converter and C_*.
%   p.t_delay (optional, default 0) [s]: gate-driver propagation delay; every switching
%   edge comes t_delay after the PWM edge, so each pulse starts at t_i + t_delay
%   (duty unchanged: the waveforms are shifted by t_delay).
%   p.R_L is the inductor resistance, or [R_L, R_closed, R_open]:
%   the series resistance of a phase is R_L + R_closed while its switch is closed and
%   R_L + R_open while it is open (on-resistance of the device that conducts: switch /
%   diode, or high / low MOSFET). The difference enters as u*(R_closed - R_open)*IL,
%   one more PWM product of the harmonic balance.
%
%   Method (harmonic balance in complex form, exact for the truncated model):
%     - Each PWM signal u_i(t) is 1 on [t_i, t_i + d_i*T), t_i = (i-1)*T/n_phases + t_delay.
%       Its complex Fourier coefficients are known in closed form:
%         U_0 = d_i,   U_k = exp(-j*k*w*t_i)*(1 - exp(-j*2*pi*k*d_i))/(j*2*pi*k)
%       and are truncated to |k| <= N, like approxPWM.
%     - The coefficients of a product u*x are a convolution,
%         (u*x)_m = sum_k U_(m-k)*X_k,
%       i.e. a Toeplitz matrix of U. Harmonics |m| > N are discarded.
%     - d/dt of x(t) = sum X_m exp(j*m*w*t) gives X_m_dot + j*m*w*X_m.
%     - The complex system is transformed to the real cos/sin basis.
%   Evaluating it costs a few small matrix products, independent of how the
%   symbolic model would grow with the order.

    N = order;
    nph = p.n_phases;
    t_delay = 0;
    if isfield(p, 't_delay')
        t_delay = p.t_delay;
    end
    nh = 2*N + 1;                  % harmonics -N..N (complex) = DC + N cos + N sin (real)
    n_eq = nph + 1;                % inductor currents, then the load-side voltage V_load
    if isfield(p, 'converter')
        boost = p.converter == "Boost";
        C = load_capacitance(p);                   % errors on an unknown converter
    else
        boost = p.boost == 1;
        C = p.C;
    end
    n = n_eq*nh;
    w = 2*pi/p.T;
    m = (-N:N).';                  % harmonic index of each complex coefficient
    I = eye(nh);
    e0 = double(m == 0);           % DC selector (constant inputs only have a DC part)

    %% Switched circuit: VL = p_L + u*q_L over [IL_i, V_load, V_src, VD], IC = p_C + u*q_C over IL_i
    % Each row: [IL, V_load, V_src, VD]. open = switch off (u = 0 in NO mode).
    % Boost: V_src = V_LV, V_load = V_HV;  buck: V_src = V_HV, V_load = V_LV.
    R_closed = p.R_L(1);  R_open = p.R_L(1);
    if numel(p.R_L) == 3
        R_closed = p.R_L(1) + p.R_L(2);
        R_open = p.R_L(1) + p.R_L(3);
    end
    if boost
        VL_open = [-R_open, -1, 1, -1];  VL_closed = [-R_closed, 0, 1, 0];
        IC_open = 1;                IC_closed = 0;
    else
        VL_open = [-R_open, -1, 0, -1];  VL_closed = [-R_closed, -1, 1, 0];
        IC_open = 1;                IC_closed = 1;
    end
    if p.switch_mode == 0          % NO: u = 1 -> closed
        pL = VL_open;   qL = VL_closed - VL_open;
        pC = IC_open;   qC = IC_closed - IC_open;
    else                           % NC: u = 1 -> open
        pL = VL_closed; qL = VL_open - VL_closed;
        pC = IC_closed; qC = IC_open - IC_closed;
    end

    %% Complex matrices
    Ac = zeros(n);
    Bc = zeros(n, 3);
    rows = @(e) (e - 1)*nh + (1:nh);                % block of equation e
    iV = n_eq;                                      % V_load equation / state block
    D = diag(1j*m*w);                               % derivative of the basis

    for i = 1:nph
        U = pwm_coefficients(d(i), i, nph, N, p.T, t_delay);  % U(k + 2N + 1) = U_k, k = -2N..2N (|k|>N zero)
        Tu = toeplitz(U(2*N + 1 + (0:2*N)), U(2*N + 1 - (0:2*N)));   % Tu(m,k) = U_(m-k)
        Ui = U(2*N + 1 + m);                        % U_m, |m| <= N (DC input times u)

        % Inductor i:  L*(X_dot + j m w X) = (pL + u qL)[IL_i, V_load, V_src, VD]
        r = rows(i);
        Ac(r, rows(i)) = (pL(1)*I + qL(1)*Tu)/p.L - D;
        Ac(r, rows(iV)) = (pL(2)*I + qL(2)*Tu)/p.L;
        Bc(r, 1) = (pL(3)*e0 + qL(3)*Ui)/p.L;       % V_src
        Bc(r, 2) = (pL(4)*e0 + qL(4)*Ui)/p.L;       % VD

        % Capacitor: contribution (pC + u qC)*IL_i
        Ac(rows(iV), rows(i)) = (pC*I + qC*Tu)/C;
    end
    % Capacitor: C*(X_dot + j m w X) = sum_i IC_i - I_load - V_load/R_load
    Ac(rows(iV), rows(iV)) = -I/(C*p.R_load) - D;
    Bc(rows(iV), 3) = -e0/C;                         % I_load

    %% Complex -> real basis [DC, cos 1, sin 1, ..., cos N, sin N] per equation
    % X_0 = DC,  X_k = (a_k - j b_k)/2,  X_-k = (a_k + j b_k)/2
    P1 = zeros(nh);                                 % complex = P1 * real
    P1(N + 1, 1) = 1;
    for k = 1:N
        P1(N + 1 + k, 2*k) = 1/2;   P1(N + 1 + k, 2*k + 1) = -1j/2;
        P1(N + 1 - k, 2*k) = 1/2;   P1(N + 1 - k, 2*k + 1) =  1j/2;
    end
    P = kron(eye(n_eq), P1);
    A = P\(Ac*P);
    B = P\Bc;

    if max(abs(imag([A(:); B(:)]))) > 1e-9*max(1, max(abs([A(:); B(:)])))
        error("gssam_matrices:complex", "Real-basis matrices have an imaginary part.");
    end
    A = real(A);
    B = real(B);

end

function U = pwm_coefficients(d, i, nph, N, T, t_delay)
%PWM_COEFFICIENTS Complex Fourier coefficients of phase i's PWM, k = -2N..2N.
%   Harmonics above N are set to zero (the PWM is truncated at the model
%   order, as in approxPWM).
    k = (-2*N:2*N).';
    t_i = (i - 1)*T/nph + t_delay;      % pulse start: phase shift + gate-driver delay
    U = zeros(size(k));
    nz = k ~= 0 & abs(k) <= N;
    U(nz) = exp(-1j*k(nz)*2*pi*t_i/T).*(1 - exp(-1j*2*pi*k(nz)*d))./(1j*2*pi*k(nz));
    U(k == 0) = d;
end
