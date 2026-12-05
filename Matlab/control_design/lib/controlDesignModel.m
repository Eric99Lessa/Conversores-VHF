function X_dot = controlDesignModel(converter, n_phases)
%CONTROLDESIGNMODEL Averaged model (order 0) a control law is designed on, per converter.
%   X_dot = CONTROLDESIGNMODEL(converter, n_phases), converter "Boost" | "Buck" | "Bidirectional"
%   (the firmware's three PWM modes). The model input d is the switched IGBT and the currents are
%   in the controller's control direction (control_task):
%     Boost          single-switch boost: d = low IGBT, source on LV, current LV -> switch node
%     Buck           single-switch buck: d = high IGBT, source on HV, current toward the load
%     Bidirectional  synchronous leg (both IGBTs, VD = 0, as the controller's complementary laws):
%                    d = low IGBT, current as measured (LV -> switch node). Built as the boost
%                    with VD = 0; its current equation, L*IL' = V_LV - R_L*IL - (1 - d)*V_HV,
%                    holds for either power flow (source on LV or on HV), so the laws do too.
%   Same symbols as interleavedConverterModel (recoverVarsExpr): the capacitor state is the
%   load-side bus of the Boost / Buck model (HV for the Bidirectional).
    if converter == "Bidirectional"
        X_dot = subs(interleavedConverterModel(n_phases, 0, "Boost", 0), sym('VD'), 0);
    else
        X_dot = interleavedConverterModel(n_phases, 0, converter, 0);
    end
end
