function m = converter_mode(p)
%CONVERTER_MODE Gating of the converter, the power flow, and what follows from them.
%   m = CONVERTER_MODE(p) (p from converter_params) returns
%     m.converter  "Boost" | "Buck" | "Bidirectional": p.converter, the gating, the firmware's
%                  three PWM modes (config.h): only the low IGBTs, only the high IGBTs, or both
%                  IGBTs of each leg (complementary, dead time p.t_dead)
%     m.flow       "Boost" | "Buck": the power flow, from the circuits on each side (bus_sides:
%                  source on LV: LV -> HV, "Boost"; source on HV: "Buck"). Boost has the source on
%                  LV and Buck on HV (converter_params); Bidirectional either. It is the
%                  orientation of the averaged / GSSAM models (interleavedConverterModel)
%     m.gating     "Single" (Boost, Buck) or "Complementary" (Bidirectional)
%     m.pwm_mode   the controller's mode (control_task), the firmware's PWM mode: 0 boost (low
%                  IGBTs), 1 buck (high IGBTs), 2 complementary, either flow (the load side goes
%                  to the controller as ctrl.load_hv, controller_settings)
%     m.u_low      true when the switched IGBT, whose duty is p.d0 / p.duty_profile, is the low one (the
%                  GSSAM switching function u, the MCPWM output A): Boost and Bidirectional
%                  (d_top = 1 - d); false for the Buck (high IGBT)
%   The complementary mode with the source on HV is simulation only (the firmware has the
%   bidirectional mode with the source on LV), by application choice.

    m.converter = string(p.converter);
    if ~ismember(m.converter, ["Boost", "Buck", "Bidirectional"])
        error("converter_mode:converter", "Converter not defined: %s", m.converter);
    end
    m.flow = "Boost";
    if bus_sides(p) == "HV"
        m.flow = "Buck";
    end
    m.gating = "Single";
    if m.converter == "Bidirectional"
        m.gating = "Complementary";
    end
    m.pwm_mode = find(m.converter == ["Boost", "Buck", "Bidirectional"]) - 1;
    m.u_low = m.converter ~= "Buck";
end
