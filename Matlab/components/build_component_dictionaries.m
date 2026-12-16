function build_component_dictionaries(options)
%BUILD_COMPONENT_DICTIONARIES Create the Simulink data dictionaries of the components.
%   One dictionary per component (components/<name>.sldd). Each holds
%   one struct entry named after the component type, read by the blocks of the
%   switching models (e.g. the Inductor block: l = inductor.L, r = inductor.R):
%
%     inductor_80uH.sldd     inductor.L = 80 uH, inductor.R = 0.1 Ohm (GSSAM test inductor)
%     inductor_IT80_75.sldd  Magmattec IT 80-75: 80 uH +-10 %, R estimated from the
%                            datasheet (estimation/estimate_inductor_IT80_75.m)
%     capacitor.sldd         capacitor.C, capacitor.ESR: one bus bank (LV and HV alike). ESR = 21 mOhm,
%                            the datasheet's (= ESR_nominal), on every bus but one fed by a rectifier
%                            (simulate_converter ESR_bus: there it stalls Simscape's solver; user, 2026-12-15)
%     diode.sldd             diode.Vf, diode.R_on: the inverse (CAL) diode of the IGBT module, Semikron
%                            SKiM450GD126D (Documentação/IGBT): V_TO 1.1 V, r_T 3 mOhm (25 degC typ) plus the
%                            module's terminal resistance R_CC'+EE' 0.9 mOhm
%     igbt.sldd              igbt.R_on [Ohm] in the models: r_CE 1.6 mOhm (25 degC typ) + 0.9 mOhm terminals;
%                            .V_CE0 [V] 1.0 V threshold (every plant: VI + R_on*i, p.VI; user, 2026-12-15),
%                            .r_CE, .R_terminal, .Vth 5.8 V (stored; the Simscape IGBT's Vth is 6); switching times
%                            .td_on, .tr, .td_off, .tf [s] (600 V, 450 A, R_G 3 Ohm, 125 degC): every plant turns
%                            an IGBT on t_delay + td_on + tr/2 after its gate edge and off t_delay + td_off + tf/2
%                            after it (converter_params p.t_on_delay, p.t_off_delay; user, 2026-12-15)
%     mosfet.sldd            mosfet.R_ds, .Vth, .G_off, .body_Vf, .body_R_on
%     gate_driver.sldd       gate_driver.t_delay: propagation delay of the gate driver (50 ns,
%                            the Simscape Gate Driver block default, until the real driver's
%                            datasheet value is known)
%     generator.sldd         generator.K_e [V/rpm] PHASE RMS EMF per rpm (line-line sqrt(3)*K_e),
%                            .pole_pairs, .R [Ohm], .L [H] per phase (Y): the generator test report,
%                            Documentação/Gerador Thema (2023: k = 5.4 +/- 0.1 V/krpm phase, R 1.94
%                            mOhm cold, Ls 77 +/- 13 uH, nominal 6000 rpm, rated current 100 A; pole
%                            pairs not in it: 5, consistent with its ~580 Hz at ~7000 rpm). Until
%                            2026-12-07 the simulations took K_e as line-line (EMF sqrt(3) too low)
%     rectifier.sldd         rectifier.Vf [V], .R_on [Ohm], .G_off [S] of each diode of the
%                            3-phase bridge, IXYS VUO110-12NO7 (datasheet in Documentação/Rectifier):
%                            the datasheet's equivalent circuit for simulation (p. 3, 150 degC, die
%                            level): V0 = 0.79 V, R0 = 3.3 mOhm (user, 2026-12-15; until then the line
%                            through the 25 degC max. drops, 0.965 V); G_off from I_R = 100 uA at 1200 V
%     variac.sldd            variac.V_ll_rms [V] line-line RMS and .f [Hz] of the 3-phase grid at the
%                            variac's input (Brazil: 220 V line-line, 127 V phase, 60 Hz), .R [Ohm],
%                            .L [H] per phase of grid + variac, output side (PLACEHOLDER 20 mOhm, 30 uH,
%                            user 2026-12-09: an estimate, 3-8 % short-circuit impedance at the test
%                            point, until measured, see BENCH_MEASUREMENTS.md; the grid's impedance
%                            is negligible through the variac's ratio squared; the variac's position
%                            is p.variac_ratio, converter_params)
%   generator, rectifier and variac are always referenced by components.sldd (one variant each).
%
%   Every entry also has a field tol: the relative tolerance of each value
%   (tol.L = 0.10 means +-10 %), 0 where no data exists yet. The nominal values are
%   what the blocks and the GSSAM use; component_deviation draws values inside the
%   tolerance for the switching models.
%
%   plus components.sldd, the dictionary every switching model is linked to: it
%   references one dictionary per component type, chosen by use_components(p)
%   before each simulation, and holds the entry 'deviation' (component_deviation):
%   per-phase deviations in [-1, 1] as a fraction of the tolerance, 0 = nominal.
%   Two dictionaries of the same type (inductor_80uH, inductor_IT80_75) define the
%   same entry, so only one of them is referenced at a time.
%
%   converter_params reads the same dictionaries, so the GSSAM always uses the values of
%   the components the switching model simulates. To add a variant (another inductor,
%   ...) add a line to the table below and run this again.
%
%   BUILD_COMPONENT_DICTIONARIES(Force=true) overwrites existing dictionaries
%   (default: only missing ones are created).

    arguments
        options.Force (1,1) logical = false
    end

    % Units: L [H], R [Ohm] series resistance, C [F], ESR [Ohm] capacitor series resistance, Vf [V] forward voltage,
    % R_on / R_ds [Ohm] on-resistance, Vth [V] gate threshold, G_off [S] off conductance,
    % body_Vf [V] / body_R_on [Ohm] MOSFET body diode, t_delay [s] gate-driver propagation delay.
    % Tolerances not given here are 0 (with_tol).
    comps = {
        "inductor_80uH",    "inductor",  with_tol(struct('L', 80e-6, 'R', 0.1))
        "inductor_IT80_75", "inductor",  estimate_inductor_IT80_75()
        "capacitor",        "capacitor", with_tol(struct('C', 12e-3, 'ESR', 21e-3, 'ESR_nominal', 21e-3))
        "diode",            "diode",     with_tol(struct('Vf', 1.1, 'R_on', 3e-3 + 0.9e-3))
        "igbt",             "igbt",      with_tol(struct('R_on', 1.6e-3 + 0.9e-3, 'V_CE0', 1.0, 'r_CE', 1.6e-3, ...
                                                         'R_terminal', 0.9e-3, 'Vth', 5.8, 'td_on', 250e-9, ...
                                                         'tr', 55e-9, 'td_off', 800e-9, 'tf', 120e-9))
        "mosfet",           "mosfet",    with_tol(struct('R_ds', 1e-4, 'Vth', 6, 'G_off', 1e-9, ...
                                                         'body_Vf', 0.8, 'body_R_on', 1e-4))
        "gate_driver",      "gate_driver", with_tol(struct('t_delay', 50e-9))
        "generator",        "generator", with_tol(struct('K_e', 5.4e-3, 'pole_pairs', 5, ...
                                                         'R', 1.94e-3, 'L', 77e-6))
        "rectifier",        "rectifier", with_tol(struct('Vf', 0.79, 'R_on', 3.3e-3, ...
                                                         'G_off', 100/1200*1e-6))
        "variac",           "variac",    with_tol(struct('V_ll_rms', 220, 'f', 60, 'R', 20e-3, 'L', 30e-6))
    };
    folder = fileparts(mfilename('fullpath'));
    Simulink.data.dictionary.closeAll('-discard');
    for k = 1:size(comps, 1)
        file = fullfile(folder, comps{k, 1} + ".sldd");
        if isfile(file)
            if ~options.Force
                continue
            end
            delete(file);
        end
        dd = Simulink.data.dictionary.create(file);
        sec = getSection(dd, 'Design Data');
        addEntry(sec, comps{k, 2}, comps{k, 3});
        saveChanges(dd);
        close(dd);
        fprintf("Created %s\n", file);
    end

    % Top dictionary linked to the models (references set by use_components)
    file = fullfile(folder, "components.sldd");
    if ~isfile(file) || options.Force
        if isfile(file), delete(file); end
        dd = Simulink.data.dictionary.create(file);
        dd.EnableAccessToBaseWorkspace = true;   % the models also read p, IL0, ... from the workspace
        for name = ["inductor_80uH", "capacitor", "diode", "igbt", "gate_driver", "generator", "rectifier", "variac"]
            addDataSource(dd, name + ".sldd");
        end
        addEntry(getSection(dd, 'Design Data'), 'deviation', component_deviation("nominal", Apply=false));
        saveChanges(dd);
        close(dd);
        fprintf("Created %s\n", file);
    end
end

function s = with_tol(s, tol)
%WITH_TOL Add s.tol with one relative tolerance per field of s (0 unless given in tol).
    if nargin < 2
        tol = struct();
    end
    for f = string(fieldnames(s)).'
        if ~isfield(tol, f)
            tol.(f) = 0;
        end
    end
    s.tol = tol;
end
