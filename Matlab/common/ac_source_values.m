function a = ac_source_values(p)
%AC_SOURCE_VALUES The 3-phase source behind the rectifier (circuit "Generator" or "Variac"):
%   line-line RMS voltage V_ll_rms [V], frequency f [Hz], series R [Ohm] and L [H] per phase.
%     Generator  EMF sqrt(3)*K_e*rpm line-line (K_e: phase RMS EMF per rpm, the generator test
%                report) at pole_pairs*rpm/60, R and L per phase of the generator (generator.sldd)
%     Variac     the grid (variac.sldd: 220 V, 60 Hz) times the position p.variac_ratio, R and L
%                of variac.sldd (placeholders until measured)
%   impedance_option: the Simscape block's source impedance option, 0 (none, ideal source) when R
%   and L are 0, else 4 (series R and L). Placeholder values without either (block inactive).
    a = struct('V_ll_rms', 0, 'f', 60, 'R', 0, 'L', 0, 'impedance_option', 0);
    [~, ~, src_circuit] = bus_sides(p);
    if src_circuit == "Generator"
        g = p.components.generator;
        a = struct('V_ll_rms', sqrt(3)*g.K_e*p.rpm, 'f', g.pole_pairs*p.rpm/60, 'R', g.R, 'L', g.L, 'impedance_option', 4);
    elseif src_circuit == "Variac"
        v = p.components.variac;
        a = struct('V_ll_rms', p.variac_ratio*v.V_ll_rms, 'f', v.f, 'R', v.R, 'L', v.L, 'impedance_option', 4);
    end
    a.impedance_option = 4*(a.R > 0 || a.L > 0);
    if a.impedance_option && ~(a.R > 0 && a.L > 0)
        error("simulate_converter:acSource", "The 3-phase source needs both R and L > 0, or both 0 (ideal).");
    end
end
