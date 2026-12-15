function [V, V_dc] = gssam_bus(t, X, d, I_load, gp)
%GSSAM_BUS Load-side bus voltage of the GSSAM plants with the capacitor's ESR.
%   [V, V_dc] = GSSAM_BUS(t, X, d, I_load, gp): X the harmonic state reshaped to one column per
%   variable (gssam_p.n_basis rows: [DC, cos 1, sin 1, ...]; columns z_1..z_n, v_C), d the duty of
%   u per phase, I_load the load current input (u(3)), gp the gssam_p of simulate_converter.
%   V    bus voltage at t:  g*(v_C(t) + ESR*(sum_i ic_i(t)*z_i(t) - I_load)), g = 1/(1 + ESR/R_load)
%   V_dc its period mean:   g*(v_C0 + ESR*(sum_i <ic_i z_i> - I_load))
%   ic_i: the coefficient of phase i's current z_i = i_dir*IL into the bus capacitor (gssam_matrices):
%   -i_dir with the load on LV; i_dir while the switch node is on HV with the load on HV, from the
%   exact pulse of u (start (i-1)*T_phase + t_delay, length d*T; u drives the low IGBT if u_low).
%   The mean <h z> of a pulse h times a harmonic z: d*z_0 + sum_k (h_ck*a_k + h_sk*b_k)/2.
%   ESR = 0: V = v_C(t), V_dc = v_C0. Code-generation compatible.

    nb = size(X, 1);
    n = gp.n_phases;
    N = (nb - 1)/2;
    w = 2*pi/gp.T;
    basis = ones(1, nb);
    for k = 1:N
        basis(2*k) = cos(k*w*t);
        basis(2*k + 1) = sin(k*w*t);
    end
    vC = basis*X(:, n + 1);
    V = vC;
    V_dc = X(1, n + 1);
    if gp.ESR == 0
        return
    end
    g = 1/(1 + gp.ESR/gp.R_load);
    s = gp.i_dir;
    iC = 0;  iC_dc = 0;
    for i = 1:n
        z = basis*X(:, i);
        if ~gp.src_lv                                   % load on LV: every phase leaves the bus
            iC = iC - s*z;
            iC_dc = iC_dc - s*X(1, i);
        else                                            % load on HV: while the node is on HV
            t_i = (i - 1)*gp.T_phase + gp.t_delay;
            u_on = mod(t - t_i, gp.T) < d(i)*gp.T;
            h = double(xor(u_on, gp.u_low == 1));
            iC = iC + s*h*z;
            m_uz = d(i)*X(1, i);                        % <u z>
            for k = 1:N
                a1 = k*w*t_i;  a2 = k*w*(t_i + d(i)*gp.T);
                uc = (sin(a2) - sin(a1))/(k*pi);
                us = -(cos(a2) - cos(a1))/(k*pi);
                m_uz = m_uz + (uc*X(2*k, i) + us*X(2*k + 1, i))/2;
            end
            if gp.u_low
                m_hz = X(1, i) - m_uz;                  % h = 1 - u
            else
                m_hz = m_uz;
            end
            iC_dc = iC_dc + s*m_hz;
        end
    end
    V = g*(vC + gp.ESR*(iC - I_load));
    V_dc = g*(V_dc + gp.ESR*(iC_dc - I_load));
end
