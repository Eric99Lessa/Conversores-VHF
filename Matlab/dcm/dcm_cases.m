function cases = dcm_cases()
%DCM_CASES Test cases of the DCM study: name, converter_params p and a short label.
%   cases = DCM_CASES() returns a struct array with fields name, label, p. Every case: ideal DC
%   source of 12 V, resistor load at most 5 Ohm (the bench's largest), 0.1 s, one duty change at
%   20 ms (duty_profiles "steps": applied at the next control update, 21 ms). They cover the
%   three ways a phase current reaches zero in this converter:
%     buck_R1_step     the GSSAM study's buck: CCM, the step's undershoot reaches zero (#1)
%     buck_R3_step     DCM before and after the step (boundary at about 1.7 Ohm)
%     buck_R5_step     deep DCM
%     boost_R5_down    boost, duty down 0.617 -> 0.383: the currents stop while the HV bus
%                      discharges (a steady boost reaches DCM only above about 7 Ohm)
%     bidir_hv_R1_step the GSSAM study's Bidirectional with the source on HV (#6)
%     bidir_hv_R5_step source on HV at light load: the current changes sign every period, the
%                      dead-time intervals follow its sign at each edge (#18)
%     bidir_lv_R5_down source on LV, duty down: the current reverses during the transient (#19)

    defs = {
        "buck_R1_step",     "Buck",          "HV", 1, 0.383, 0.617
        "buck_R3_step",     "Buck",          "HV", 3, 0.383, 0.617
        "buck_R5_step",     "Buck",          "HV", 5, 0.383, 0.617
        "boost_R5_down",    "Boost",         "LV", 5, 0.617, 0.383
        "bidir_hv_R1_step", "Bidirectional", "HV", 1, 0.383, 0.617
        "bidir_hv_R5_step", "Bidirectional", "HV", 5, 0.383, 0.617
        "bidir_lv_R5_down", "Bidirectional", "LV", 5, 0.617, 0.383
    };
    labels = ["Buck 1 Ω, 0.383 → 0.617", "Buck 3 Ω, 0.383 → 0.617", "Buck 5 Ω, 0.383 → 0.617", ...
              "Boost 5 Ω, 0.617 → 0.383", "Bidir. (HV) 1 Ω, 0.383 → 0.617", ...
              "Bidir. (HV) 5 Ω, 0.383 → 0.617", "Bidir. (LV) 5 Ω, 0.617 → 0.383"];
    cases = struct('name', {}, 'label', {}, 'p', {});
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
        cases(k) = struct('name', name, 'label', labels(k), 'p', p);
    end
end
