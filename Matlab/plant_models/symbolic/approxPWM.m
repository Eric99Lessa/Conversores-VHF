function [basis, un_approx, w_approx, w_sym, w_val] = approxPWM(n_phases, order_approx, plota)
%APPROXPWM Truncated Fourier series of the interleaved PWM pulses.
%   [basis, un_approx, w_approx] = APPROXPWM(n_phases, order_approx): basis [1, cos(w t), sin(w t),
%   ...], un_approx(i) phase i's pulse (on over [t_i, t_i + d_i T), t_i = (i - 1) T/n_phases) and
%   w_approx(i, j) the pulse of the product u_i*u_j (the overlap of the two on-intervals, with its
%   exact coefficients up to order_approx: not the product of the two truncated series), its
%   coefficients the placeholder symbols w_sym, whose values are w_val (functions of d with abs:
%   substitute them after the projection, which needs coefficients free of nested exponentials).
    arguments
        n_phases
        order_approx
        plota = false;
    end

    n_states_eq = 1 + 2*order_approx; % Number of states per equation

    %% PWM
    syms t T duty real
    syms d [n_phases 1]

    % Fundamental frequency
    omega0 = 2*pi/T;

    % Initialize basis
    basis = sym(ones(n_states_eq, 1));
    u_approx = (1/T)*int(1, t, 0, duty*T);
    for n = 1:order_approx
        u_approx = u_approx + (1/T)*int(exp(-1i*n*omega0*t), t, 0, duty*T)*(exp(1i*n*omega0*t));
        u_approx = u_approx + (1/T)*int(exp(1i*n*omega0*t), t, 0, duty*T)*(exp(-1i*n*omega0*t));
        basis(2*n) = cos(n*omega0*t);
        basis(2*n + 1) = sin(n*omega0*t);
    end
    u_approx = simplify(rewrite(u_approx,"sincos"));
    
    % Preallocate symbolic array for phase-shifted signals
    syms un_approx [n_phases 1]

    t_delay = ((1:n_phases) - 1)*T/n_phases;
    
    % Generate phase-shifted PWM signals
    for i = 1:n_phases
        un_approx(i) = subs(u_approx, t, t - t_delay(i));
        un_approx(i) = subs(un_approx(i), duty, d(i));
    end
    
    % Products of two pulses: overlap of [t_i, t_i + d_i T) with [t_j + s T, t_j + s T + d_j T),
    % s = -1, 0, 1 (max / min through abs: real expressions in d)
    mx = @(a, b) (a + b + abs(a - b))/2;
    mn = @(a, b) (a + b - abs(a - b))/2;
    w_approx = sym(zeros(n_phases));
    w_sym = sym([]);  w_val = sym([]);
    for i = 1:n_phases
        for j = i + 1:n_phases
            cf = sym(zeros(n_states_eq, 1));          % [DC, cos 1, sin 1, ...] of the overlap pulse
            for s = -1:1
                lo = mx(t_delay(i), t_delay(j) + s*T);
                len = mx(mn(t_delay(i) + d(i)*T, t_delay(j) + s*T + d(j)*T) - lo, 0);
                cf(1) = cf(1) + len/T;
                for n = 1:order_approx                % (1/T) int_lo^(lo + len) [2 cos, 2 sin](n w t) dt
                    cf(2*n) = cf(2*n) + (sin(n*omega0*(lo + len)) - sin(n*omega0*lo))/(pi*n);
                    cf(2*n + 1) = cf(2*n + 1) - (cos(n*omega0*(lo + len)) - cos(n*omega0*lo))/(pi*n);
                end
            end
            ws = sym(sprintf('w%d_%d_', i, j), [n_states_eq, 1], 'real');
            w_approx(i, j) = sum(ws.*basis);
            w_approx(j, i) = w_approx(i, j);
            w_sym = [w_sym; ws];  w_val = [w_val; cf];   %#ok<AGROW>
        end
    end

    %% Plot original and approximation signals
    if plota
        syms un [n_phases 1]
        for i = 1:n_phases
            % Define the piecewise function for the PWM signal u(t)
            u = piecewise(0 <= t & t < d(i)*T, 1, d(i)*T <= t & t < T, 0);
            un(i) = subs(u, t, t - t_delay(i));
        end

        plot_comp_approx(un, un_approx);
    end
end