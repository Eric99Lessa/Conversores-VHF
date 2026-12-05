function prof = duty_profiles(p, name, options)
%DUTY_PROFILES Named open-loop duty commands for p.duty_profile (simulate_converter).
%   p.duty_profile = DUTY_PROFILES(p, name) returns struct('t', t, 'd', d): t column [s], d one
%   row per point (1 or n_phases columns) of the switched IGBT's duty (as p.d0), held
%   between the points (profile_steps: changes T/2 off the update grid). Without
%   p.duty_profile the duty stays at p.d0 for the whole run. In closed loop the duty
%   command only sets the initial state; the reference follows ctrl.IL_ref_profile
%   (controller_settings).
%
%   Profiles:
%     "step"   the GSSAM study's test: p.d0 until 20 ms, then 0.617 (switched IGBT; the
%              Bidirectional with the source on HV 1 - 0.617, the buck's operating point)
%     "steps"  any staircase from p.d0: duty_profiles(p, "steps", t=[0.02 0.04], d=[0.45 0.5])
%              (d one value per change, or one row of n_phases values per change)

    arguments
        p (1,1) struct
        name (1,1) string {mustBeMember(name, ["step", "steps"])}
        options.t (1,:) double = []
        options.d double = []
    end
    switch name
        case "step"
            d1 = 0.617;
            if p.converter == "Bidirectional" && bus_sides(p) == "HV"
                d1 = 1 - d1;      % the low IGBT's duty (u) of the buck's 0.383 -> 0.617
            end
            s = profile_steps(p, p.d0, 0.02, d1);
        case "steps"
            assert(~isempty(options.t), "duty_profiles: ""steps"" needs t= and d=.");
            s = profile_steps(p, p.d0, options.t, options.d);
    end
    prof = struct('t', s.t, 'd', s.v);
end
