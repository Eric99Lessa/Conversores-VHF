function ind = estimate_inductor_IT80_75(options)
%ESTIMATE_INDUCTOR_IT80_75 Series resistance of the Magmattec IT 80-75 inductor from its datasheet.
%   ind = ESTIMATE_INDUCTOR_IT80_75() returns the dictionary entry of the inductor
%   (build_component_dictionaries -> components/inductor_IT80_75.sldd):
%
%     ind.L      nominal inductance [H] (datasheet: 80 uH +-10 %)
%     ind.R      winding resistance [Ohm] at options.Temperature, estimated below
%     ind.tol.L  relative tolerance of L (0.10, datasheet)
%     ind.tol.R  relative tolerance of R (0: no measured data yet)
%
%   ESTIMATE_INDUCTOR_IT80_75(Verbose=true) also prints how R is obtained.
%   ESTIMATE_INDUCTOR_IT80_75(Temperature=T) gives R at T [degC] (default 25).
%
%   Sources (Documentação/Indutor/):
%     "9.01.3177 - IT 80-75_00 Datasheet.pdf"  80 uH +-10 %, 75 A, 20 turns, wire 6 mm =
%         Litz 60 x 24 AWG, core 3 x MMTS60T7713,
%         finished 89 x 37 x 51 mm (outer diameter x inner diameter x height),
%         leads 60 mm long
%     "WhatsApp Image 2026-11-27 ...jpeg"     supplier validation: 87 x 31 x 48 mm, 900 g
%         (the measured 83.5 uH is not used: the nominal value is kept, see tol.L)
%     "Especificacoes indutor.pdf"            requirements: 75 A DC, 30 A pk-pk ripple
%
%   Method. The winding resistance follows from the copper section and the wire
%   length: R = rho(T) * length / A_cu.
%     A_cu    = 60 strands of 24 AWG.
%     length  = 20 turns x mean turn length x Litz lay factor + 2 leads.
%     The mean turn length is the path of the wire centre around the core section.
%     The core section is the finished size minus one wire diameter on every side
%     (single layer of 6 mm wire); the wire centre sits half a diameter outside it:
%       MLT = 2*(w_core + h_core) + pi*d_wire
%     It is computed for both sets of finished dimensions (datasheet, measured) and
%     averaged. The datasheet set gives a core of ~77 x 49 x 39 mm, i.e. three
%     stacked 77 x 49 x 13 mm toroids, which matches "3 x ...T7713".
%   Core loss is not modelled (the datasheet's 2.2 W is negligible at the converter's
%   power level; to be measured).

    arguments
        options.Temperature (1,1) double = 25     % [degC] temperature of R
        options.Verbose (1,1) logical = false
    end

    %% Datasheet data
    L       = 80e-6;        % [H]
    L_tol   = 0.10;         % +-10 %
    N       = 20;           % turns
    n_str   = 60;           % Litz strands
    awg     = 24;           % strand gauge
    d_wire  = 6e-3;         % [m] Litz bundle diameter
    lead    = 60e-3;        % [m] length of each lead
    I_dc    = 75;           % [A] rated current
    f_sw    = 20e3;         % [Hz] converter PWM frequency (converter_params: p.f_sw), skin-depth check
    dims = [89 37 51; ...   % [mm] finished OD, ID, height: datasheet
            87 31 48] * 1e-3;   %                          supplier validation

    %% Constants
    rho20   = 1.7241e-8;    % [Ohm m] annealed copper at 20 degC
    alpha   = 3.93e-3;      % [1/K] temperature coefficient of copper
    k_lay   = 1.03;         % Litz lay (twist) factor: strand length / bundle length
    mu0     = 4e-7*pi;

    %% Copper section
    d_str = 0.127e-3 * 92^((36 - awg)/39);        % [m] AWG diameter (24 AWG: 0.511 mm)
    A_cu  = n_str * pi/4 * d_str^2;               % [m^2]

    %% Mean turn length (both sets of dimensions)
    w_core = (dims(:, 1) - dims(:, 2))/2 - 2*d_wire;   % radial width of the core
    h_core = dims(:, 3) - 2*d_wire;                    % core height
    mlt    = 2*(w_core + h_core) + pi*d_wire;          % [m]
    len    = N*mlt*k_lay + 2*lead;                     % [m]

    %% Resistance
    rho   = rho20 * (1 + alpha*(options.Temperature - 20));
    R_all = rho * len / A_cu;
    R     = mean(R_all);

    %% Checks reported (not stored)
    delta   = sqrt(rho/(pi*f_sw*mu0));                  % skin depth at f_sw
    k_skin  = 1 + (d_str/2/delta)^4/48;                 % R_ac/R_dc of one round strand (r << delta)
    P_cu    = I_dc^2 * R;                               % copper loss at rated DC current

    ind = struct('L', L, 'R', R, 'tol', struct('L', L_tol, 'R', 0));

    if options.Verbose
        fprintf("Magmattec IT 80-75 (9.01.3177): %g uH +-%g %%, %d turns, Litz %dx%d AWG\n", ...
                L*1e6, L_tol*100, N, n_str, awg);
        fprintf("  strand %.3f mm -> copper section %.2f mm^2\n", d_str*1e3, A_cu*1e6);
        lbl = ["datasheet", "measured "];
        for k = 1:2
            fprintf("  %s %2.0f x %2.0f x %2.0f mm: core %4.1f x %4.1f mm, MLT %5.1f mm, " + ...
                    "length %.2f m, R = %.2f mOhm\n", lbl(k), dims(k, :)*1e3, w_core(k)*1e3, ...
                    h_core(k)*1e3, mlt(k)*1e3, len(k), R_all(k)*1e3);
        end
        fprintf("  R (mean, %g degC) = %.2f mOhm   [%.2f mOhm at 20 degC, +%.2f %%/K]\n", ...
                options.Temperature, R*1e3, R/(1 + alpha*(options.Temperature - 20))*1e3, alpha*100);
        fprintf("  skin depth at %g kHz = %.2f mm, strand radius %.2f mm: R_ac/R_dc = %.4f (not applied)\n", ...
                f_sw/1e3, delta*1e3, d_str/2*1e3, k_skin);
        fprintf("  copper loss at %g A DC: %.1f W\n", I_dc, P_cu);
    end
end
