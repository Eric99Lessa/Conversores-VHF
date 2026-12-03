function m = converter_mode(p)
%CONVERTER_MODE Orientation and gating of the converter, and what follows from them.
%   m = CONVERTER_MODE(p) (p from converter_params, or a name below) returns
%     m.converter  "Boost" | "Buck": the orientation, p.converter. Source and load sides
%                  (bus_sides: boost source on LV, load on HV; buck the reverse), the averaged /
%                  GSSAM model, the control direction of the currents (boost LV -> switch node,
%                  buck switch node -> LV)
%     m.gating     "Single" (only the main switch of each leg driven: low IGBT in the boost,
%                  high IGBT in the buck) or "Complementary" (p.bidirectional: both IGBTs,
%                  d = d_top, d_bot = 1 - d, dead time p.t_dead)
%     m.name       "Boost" | "Buck" | "BoostBidirectional" | "BuckBidirectional": the case
%                  name of the control design and of the result folders
%     m.pwm_mode   controller mode (control_task): 0 boost, 1 buck, 2 complementary in the
%                  boost orientation (firmware config.h PWM_MODE_COMPLEMENTARY), 3 complementary
%                  in the buck orientation (simulation only: the firmware has no such mode)
%     m.u_low      true when the GSSAM switching function u is the low IGBT (boost, and every
%                  complementary case: the MCPWM output A), false for the buck (high IGBT)
%     m.u_duty     @(d) duty of u from the main-switch duty d: d, or 1 - d when complementary
%   Bidirectional (complementary) cases exist in the simulation for both orientations; the
%   firmware has only the boost one (PWM_MODE_COMPLEMENTARY), by application choice.

    if isstring(p) || ischar(p)
        names = ["Boost", "Buck", "BoostBidirectional", "BuckBidirectional"];
        if ~ismember(p, names)
            error("converter_mode:name", "Unknown converter case %s.", p);
        end
        q.converter = erase(string(p), "Bidirectional");
        q.bidirectional = endsWith(p, "Bidirectional");
        p = q;
    end
    complementary = isfield(p, 'bidirectional') && p.bidirectional;
    m.converter = string(p.converter);
    if ~ismember(m.converter, ["Boost", "Buck"])
        error("converter_mode:converter", "Converter not defined: %s", m.converter);
    end
    boost = m.converter == "Boost";
    if complementary
        m.gating = "Complementary";
        m.name = m.converter + "Bidirectional";
        m.pwm_mode = 2 + ~boost;
        m.u_duty = @(d) 1 - d;
    else
        m.gating = "Single";
        m.name = m.converter;
        m.pwm_mode = double(~boost);
        m.u_duty = @(d) d;
    end
    m.u_low = boost || complementary;
end
