function [article, ours] = sossam_check()
%SOSSAM_CHECK Numbers of the SOSSAM page (docs/sossam.html).
%   [article, ours] = SOSSAM_CHECK() returns two tables:
%   article  the boost of Huang et al. (CSEE JPES 2025, from Lehman & Bass 1996) with
%            its closed-loop duty equation 0.3 - 0.4 iL + 0.1 uc - 2.3 d = 0 at kT + dT:
%            steady states of the exact periodic orbit (POM), the CSSAM and the SOSSAM
%            (article eq. 16), the orbit's period mean, the CSSAM at the POM's duty,
%            ||kA T|| / ||A_avg|| (Table II) and rho(A_avg) T. Reproduces Table I.
%   ours     the 3-phase interleaved boost of converter_params("Boost") at the study's
%            duties: piecewise-linear phases (no dead time, no gate delay), six
%            intervals per period. rho(A_avg) T, the relative gap between log(Phi)/T
%            (exact period map, the series' infinite-order limit) and A_avg, and the
%            averaged model's and the period-start sample's offsets from the exact
%            period mean.

article = article_boost();
ours = our_boost();
end

function out = article_boost()
L = 50e-6; C = 4.4e-6; RT = 0.005; RD = 0.01; V0 = 5;
F = [0.4 -0.1]/2.3; g = -0.3/2.3;
rows = zeros(0, 15);
for R = [28 14]
    A1 = [-RT/L 0; 0 -1/(R*C)];       B1 = [1/L; 0];
    A2 = [-RD/L -1/L; 1/C -1/(R*C)];  B2 = [1/L; 0];
    for T = [20 10 5]*1e-6
        % CSSAM and SOSSAM steady states (duty from their duty equations)
        cs = @(d) -(A1*d + A2*(1-d)) \ ((B1*d + B2*(1-d))*V0);
        so = @(d) -(A1*d + A2*(1-d) - (A1*A2 - A2*A1)/2*d*(1-d)*T) \ ...
                   ((B1*d + B2*(1-d) - (A1*B2 - A2*B1)/2*d*(1-d)*T)*V0);
        dc = fzero(@(d) F*cs(d) + g + d, 0.4);
        ds = fzero(@(d) (F - F*A2*(1-d)*T)*so(d) + g - F*B2*(1-d)*V0*T + d, 0.4);
        % POM: Newton on [X(kT); d]
        z = [so(ds); ds];
        for it = 1:50
            r = pom_res(z);
            if norm(r) < 1e-12, break, end
            J = zeros(3);
            for j = 1:3
                dz = zeros(3, 1); dz(j) = 1e-7*max(1, abs(z(j)));
                J(:, j) = (pom_res(z + dz) - r)/dz(j);
            end
            z = z - J\r;
        end
        X0 = z(1:2); dp = z(3);
        ts = linspace(0, 1, 2001); xs = zeros(2, numel(ts));
        for k = 1:numel(ts), xs(:, k) = xat(X0, dp, ts(k)*T); end
        Xm = trapz(ts, xs, 2);
        Xc = cs(dc); Xs = so(ds); Xcp = cs(dp);
        Aav = A1*ds + A2*(1-ds); kA = -(A1*A2 - A2*A1)/2*ds*(1-ds)*T;
        rows(end+1, :) = [R, T*1e6, dp, dc, ds, X0(1), Xc(1), Xs(1), Xm(1), Xcp(1), ...
                          X0(2), Xc(2), Xs(2), norm(kA)/norm(Aav), max(abs(eig(Aav)))*T]; %#ok<AGROW>
    end
end
out = array2table(rows, 'VariableNames', {'R', 'T_us', 'd_POM', 'd_CSSAM', 'd_SOSSAM', ...
    'iL_POM', 'iL_CSSAM', 'iL_SOSSAM', 'iL_mean', 'iL_CSSAM_at_dPOM', ...
    'uc_POM', 'uc_CSSAM', 'uc_SOSSAM', 'kA_ratio', 'rhoT'});

    function x = xat(X0, d, t)
        if t <= d*T
            x = flow(A1, B1, t)*[X0; 1];
        else
            x = flow(A2, B2, t - d*T)*[flow(A1, B1, d*T)*[X0; 1]; 1];
        end
    end
    function M = flow(A, B, t)
        E = expm([A B*V0; 0 0 0]*t);
        M = E(1:2, :);
    end
    function r = pom_res(z)
        r = [xat(z(1:2), z(3), T) - z(1:2); F*xat(z(1:2), z(3), z(3)*T) + g + z(3)];
    end
end

function out = our_boost()
p = converter_params("Boost");
L = p.L; R = p.R_L + p.R_on; C = p.C_HV; Rl = p.R_load; T = p.T; V = p.V_LV; VD = p.VD;
rows = zeros(0, 8);
for d = [0.383 0.617]
    % phase k (0, 1, 2) has its low IGBT on in [k T/3, k T/3 + d T) mod T
    ev = unique([mod([0 1/3 2/3, (0:2)/3 + d], 1) 1]);
    Phi = eye(5); Aav = zeros(5); segs = cell(1, numel(ev) - 1);
    for i = 1:numel(ev) - 1
        tm = (ev(i) + ev(i+1))/2;
        s = double(mod(tm - (0:2)'/3, 1) < d);
        A = [diag(-R/L*ones(3, 1)), -(1 - s)/L, (V - (1 - s)*VD)/L; ...
             (1 - s)'/C, -1/(Rl*C), 0; zeros(1, 5)];
        h = (ev(i+1) - ev(i))*T;
        segs{i} = {A, h}; Phi = expm(A*h)*Phi; Aav = Aav + A*(ev(i+1) - ev(i));
    end
    X0 = (eye(4) - Phi(1:4, 1:4)) \ Phi(1:4, 5);       % exact orbit at kT
    x = [X0; 1]; acc = zeros(5, 1); n = 200;            % exact period mean
    for i = 1:numel(segs)
        A = segs{i}{1}; h = segs{i}{2};
        for j = 1:n, acc = acc + expm(A*h*(j - 0.5)/n)*x*h/n; end
        x = expm(A*h)*x;
    end
    Xm = acc(1:4)/T;
    Xc = -Aav(1:4, 1:4) \ Aav(1:4, 5);                 % averaged model (CSSAM)
    A4 = Aav(1:4, 1:4); Ae = logm(Phi)/T;
    rows(end+1, :) = [d, max(abs(eig(A4)))*T, norm(Ae(1:4, 1:4) - A4)/norm(A4), ...
                      Xc(1) - Xm(1), Xc(4) - Xm(4), X0(1) - Xm(1), X0(4) - Xm(4), Xm(1)]; %#ok<AGROW>
end
out = array2table(rows, 'VariableNames', {'d', 'rhoT', 'log_gap', 'iU_CSSAM_minus_mean', ...
    'VHV_CSSAM_minus_mean', 'iU_kT_minus_mean', 'VHV_kT_minus_mean', 'iU_mean'});
end
