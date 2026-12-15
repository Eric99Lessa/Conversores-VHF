function cases = model_cases(names)
%MODEL_CASES Test cases of the plant-model studies: name, label, group and converter_params p.
%   cases = MODEL_CASES() returns a struct array with fields name, label, group, p; MODEL_CASES(names)
%   only those (in the order of names), MODEL_CASES(group) a whole group ("step" | "source"). One list
%   for both studies (run_plant_study, run_order_study), so every plant runs the same cases. Every case
%   has the dead-time compensation on (p.dead_time_comp; off by default, converter_params).
%
%   Group "step": ideal DC source of 12 V, resistor load at most 5 Ohm (the bench's largest), 0.1 s,
%   one duty change at 20 ms (duty_profiles "steps": applied at the next control update, 21 ms);
%   the 80 uH test inductor. The order study's cases (CCM): boost_R1_step, buck_R1_step,
%   bidir_hv_R1_step, bidir_lv_R1_step. They cover the three ways a phase current reaches zero:
%     boost_R1_step    the GSSAM study's boost: CCM before and after the step
%     buck_R1_step     the GSSAM study's buck: CCM, the step's undershoot reaches zero (#1)
%     buck_R3_step     DCM before and after the step (boundary at about 1.7 Ohm)
%     buck_R5_step     deep DCM
%     boost_R5_down    boost, duty down 0.617 -> 0.383: the currents stop while the HV bus
%                      discharges (a steady boost reaches DCM only above about 7 Ohm)
%     bidir_hv_R1_step the GSSAM study's Bidirectional with the source on HV (#6)
%     bidir_hv_R5_step source on HV at light load: the current changes sign every period, the
%                      dead-time intervals follow its sign at each edge (#18)
%     bidir_lv_R5_down source on LV, duty down: the current reverses during the transient (#19)
%     bidir_lv_R1_step source on LV, CCM (the order study's Bidirectional, source LV)
%
%   Group "source": the AC sources, the ZIP load and a long staircase (the 2026-12-13 DCM sources study):
%   43.9 V source (the generator's no-load voltage at ~3464 rpm), 5 Ohm (the ZIP load's power at its
%   start voltage), the staircase of test_profiles.sldd (duty_profiles "dictionary": 0.3 -> 0.7 -> 0.3
%   in changes of 0.1, 20 ms ramps, 50 ms holds, the first level 150 ms so the AC sources settle),
%   starting in the steady state of its first duty. No AC source on HV: the Simscape reference of the
%   buck with the generator on HV stops at 4.9 us (findings.md, 2026-12-11).
%     boost_dc, boost_gen, boost_variac, buck_dc, bidir_lv_gen, boost_zip

    arguments
        names (1,:) string = strings(1, 0)
    end
    defs = {
        "boost_R1_step",    "Boost",         "LV", 1, 0.383, 0.617
        "buck_R1_step",     "Buck",          "HV", 1, 0.383, 0.617
        "buck_R3_step",     "Buck",          "HV", 3, 0.383, 0.617
        "buck_R5_step",     "Buck",          "HV", 5, 0.383, 0.617
        "boost_R5_down",    "Boost",         "LV", 5, 0.617, 0.383
        "bidir_hv_R1_step", "Bidirectional", "HV", 1, 0.383, 0.617
        "bidir_hv_R5_step", "Bidirectional", "HV", 5, 0.383, 0.617
        "bidir_lv_R5_down", "Bidirectional", "LV", 5, 0.617, 0.383
        "bidir_lv_R1_step", "Bidirectional", "LV", 1, 0.383, 0.617
    };
    labels = ["Boost 1 Ω, 0.383 → 0.617", "Buck 1 Ω, 0.383 → 0.617", "Buck 3 Ω, 0.383 → 0.617", "Buck 5 Ω, 0.383 → 0.617", ...
              "Boost 5 Ω, 0.617 → 0.383", "Bidir. (HV) 1 Ω, 0.383 → 0.617", ...
              "Bidir. (HV) 5 Ω, 0.383 → 0.617", "Bidir. (LV) 5 Ω, 0.617 → 0.383", ...
              "Bidir. (LV) 1 Ω, 0.383 → 0.617"];
    cases = struct('name', {}, 'label', {}, 'group', {}, 'p', {});
    for k = 1:size(defs, 1)
        [name, conv, src, R, d0, d1] = defs{k, :};
        if src == "HV"
            p = converter_params(conv, LV="Resistor", HV="DC");
        else
            p = converter_params(conv, LV="DC", HV="Resistor");
        end
        p.R_load = R;
        % switched IGBT's duty (p.d0 convention); the Bidirectional with the source on HV drives
        % the low IGBT: 1 - the buck's duty (converter_params, duty_profiles)
        if conv == "Bidirectional" && src == "HV"
            d0 = 1 - d0;  d1 = 1 - d1;
        end
        p.d0 = d0;
        p.duty_profile = duty_profiles(p, "steps", t=0.02, d=d1);
        cases(k) = struct('name', name, 'label', labels(k), 'group', "step", 'p', p);
    end
    cases = [cases, source_cases()];
    for k = 1:numel(cases)
        % plant comparisons: the dead-time compensation on (block outside the Controller), so every plant
        % runs at the commanded duty; elsewhere it is off, as on the bench (converter_params)
        cases(k).p.dead_time_comp = true;
    end
    if isscalar(names) && ismember(names, ["step", "source"])
        cases = cases([cases.group] == names);
    elseif ~isempty(names)
        [ok, i] = ismember(names, [cases.name]);
        assert(all(ok), "model_cases: unknown case %s.", strjoin(names(~ok), ", "));
        cases = cases(i);
    end
end

function cases = source_cases()
%SOURCE_CASES The group "source" (see above).
    defs = {
        "boost_dc",     "Boost",         "LV", "DC",        "Resistor", "Boost, DC source"
        "boost_gen",    "Boost",         "LV", "Generator", "Resistor", "Boost, generator"
        "boost_variac", "Boost",         "LV", "Variac",    "Resistor", "Boost, variac"
        "buck_dc",      "Buck",          "HV", "DC",        "Resistor", "Buck, DC source"
        "bidir_lv_gen", "Bidirectional", "LV", "Generator", "Resistor", "Bidirectional (source LV), generator"
        "boost_zip",    "Boost",         "LV", "DC",        "ZIP",      "Boost, DC source, ZIP load"
    };
    cases = struct('name', {}, 'label', {}, 'group', {}, 'p', {});
    for k = 1:size(defs, 1)
        [name, conv, side, src, load, label] = defs{k, :};
        if side == "LV"
            p = converter_params(conv, LV=src, HV=load, V_src=43.9);
        else
            p = converter_params(conv, LV=load, HV=src, V_src=43.9);
        end
        p.R_load = 5;
        p.duty_profile = duty_profiles(p, "dictionary");
        p.d0 = p.duty_profile.d(1);                    % start in the steady state of the first duty
        tc = p.duty_profile.t_changes;                 % one level more after the last change
        p.t_end = round((2*tc(end) - tc(end - 1) - p.T/2)/p.T)*p.T;
        cases(k) = struct('name', name, 'label', label + ", 0.3 → 0.7 → 0.3, 5 Ω", 'group', "source", 'p', p);
    end
end
