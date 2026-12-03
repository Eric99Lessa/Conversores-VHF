function [d, f0, g] = current_control_duty(ctrl_mode, pwm_mode, IL, IL_ref, int_err_I, V_LV, V_HV, theta_sys, ctrl)
%CURRENT_CONTROL_DUTY Current-control laws of the switching model's controller (firmware style).
%   [d, f0, g] = CURRENT_CONTROL_DUTY(ctrl_mode, pwm_mode, IL, IL_ref, int_err_I, V_LV, V_HV, theta_sys, ctrl)
%   returns, per phase, the duty of the main switch as the firmware writes it
%   (boost: duty_bot; buck and both complementary modes: duty_top), before clamping:
%       d = f0 + g.*int_err_I        (affine in the integral of the error)
%   f0 and g are also returned so the caller can preload the integrator
%   (bumpless start: int_err_I = (d0 - f0)./g).
%
%   ctrl_mode  1 = PI (controlLawPICurrentExpr), 2 = feedback linearization
%              (controlLawFeedbackLinearizationExpr)
%   pwm_mode   0 boost, 1 buck, 2 complementary in the boost orientation (firmware
%              PWM_MODE_*), 3 complementary in the buck orientation (simulation only)
%   IL         phase currents (column) in the control direction: boost orientation LV ->
%              switch node, buck orientation switch node -> LV (toward the load)
%   IL_ref     current reference per phase;  int_err_I  integral of IL_ref - IL
%   theta_sys  [R_L, VD] per phase (rows): nominal or identified (plant ID)
%   ctrl       ctrl.Kp_i, ctrl.Ki_i (from the generated gain functions; the complementary
%              PI is written for the low IGBT u = 1 - duty_top: its gains are negative in the
%              buck orientation), ctrl.L
%
%   The laws are the generated ones (control_design/generated), written by hand as in
%   control.c; compare_current_control checks that both give the same duty.
%#codegen
    CTRL_PI = 1;
    CTRL_FBLIN = 2;
    PWM_MODE_BOOST = 0;
    PWM_MODE_COMPLEMENTARY = 2;
    PWM_MODE_COMPLEMENTARY_BUCK = 3;

    err_I = IL_ref - IL;
    Kp_I = ctrl.Kp_i;
    Ki_I = ctrl.Ki_i;
    f0 = zeros(size(IL));
    g = zeros(size(IL));

    if ctrl_mode == CTRL_PI
        if pwm_mode == PWM_MODE_COMPLEMENTARY || pwm_mode == PWM_MODE_COMPLEMENTARY_BUCK
            % PI on the low IGBT duty u (the GSSAM's u): duty_top = 1 - u
            f0 = 1 - Kp_I*err_I;
            g = -Ki_I*ones(size(IL));
        else
            f0 = Kp_I*err_I;
            g = Ki_I*ones(size(IL));
        end
    elseif ctrl_mode == CTRL_FBLIN
        R_L = theta_sys(:, 1);
        VD = theta_sys(:, 2);
        den = VD + V_HV;
        if pwm_mode == PWM_MODE_BOOST
            % duty_bot = 1 - (V_LV - IL*R_L - L*u_IL)/(VD + V_HV)
            num = VD + V_HV - V_LV + IL.*R_L;
        elseif pwm_mode == PWM_MODE_COMPLEMENTARY
            % boost orientation, synchronous bridge as control.c (VD neglected):
            % duty_top = (V_LV - IL*R_L - L*u_IL)/V_HV
            den = V_HV*ones(size(IL));
            num = V_LV - IL.*R_L;
            f0 = (num - ctrl.L*Kp_I*err_I)./den;
            g = -ctrl.L*Ki_I./den;
            d = f0 + g.*int_err_I;
            return
        else
            % buck orientation, buck and complementary (duty_top = 1 - low IGBT duty):
            % duty_top = (VD + V_LV + IL*R_L + L*u_IL)/(VD + V_HV)
            num = VD + V_LV + IL.*R_L;
        end
        % u_IL = Kp_I*err_I + Ki_I*int_err_I: imposed IL_dot
        f0 = (num + ctrl.L*Kp_I*err_I)./den;
        g = ctrl.L*Ki_I./den;
    end
    d = f0 + g.*int_err_I;
end
