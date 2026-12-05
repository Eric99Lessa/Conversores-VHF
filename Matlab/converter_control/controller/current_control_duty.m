function [d, f0, g] = current_control_duty(ctrl_mode, pwm_mode, IL, IL_ref, int_err_I, V_LV, V_HV, theta_sys, ctrl, F_hat, alpha_IL)
%CURRENT_CONTROL_DUTY Current-control laws of the switching model's controller (firmware style).
%   [d, f0, g] = CURRENT_CONTROL_DUTY(ctrl_mode, pwm_mode, IL, IL_ref, int_err_I, V_LV, V_HV, theta_sys, ctrl, F_hat, alpha_IL)
%   returns, per phase, the duty of the main switch as the firmware writes it
%   (boost: duty_bot; buck and complementary: duty_top), before clamping:
%       d = f0 + g.*int_err_I        (affine in the integral of the error)
%   f0 and g are also returned so the caller can preload the integrator
%   (bumpless start: int_err_I = (d0 - f0)./g).
%
%   ctrl_mode  1 = PI (controlLawPICurrentExpr), 2 = feedback linearization
%              (controlLawFeedbackLinearizationExpr), 3 = model-free feedback linearization
%              (controlLawModelFreeExpr, simulation only: F_hat, alpha_IL per phase from control_task)
%   pwm_mode   0 boost, 1 buck, 2 complementary (firmware PWM_MODE_*)
%   IL         phase currents (column) in the control direction: as measured (LV -> switch
%              node), in the buck mode switch node -> LV (toward the load). The complementary
%              laws hold for either power direction (synchronous bridge)
%   IL_ref     current reference per phase;  int_err_I  integral of IL_ref - IL
%   theta_sys  [R_L, VD] per phase (rows): nominal or identified (plant ID)
%   ctrl       ctrl.Kp_i, ctrl.Ki_i (current_control_gains; the complementary PI is written
%              for the low IGBT u = 1 - duty_top, positive gains), ctrl.L
%
%   The laws are the generated ones (control_design/generated), written by hand as in
%   control.c; current_control_test checks that both give the same duty.
%#codegen
    CTRL_PI = 1;
    CTRL_FBLIN = 2;
    CTRL_MODELFREE = 3;
    PWM_MODE_BOOST = 0;
    PWM_MODE_COMPLEMENTARY = 2;

    err_I = IL_ref - IL;
    Kp_I = ctrl.Kp_i;
    Ki_I = ctrl.Ki_i;
    f0 = zeros(size(IL));
    g = zeros(size(IL));

    if ctrl_mode == CTRL_PI
        if pwm_mode == PWM_MODE_COMPLEMENTARY
            % PI on the low IGBT duty u (the GSSAM's u): duty_top = 1 - u
            f0 = 1 - Kp_I*err_I;
            g = -Ki_I*ones(size(IL));
        else
            f0 = Kp_I*err_I;
            g = Ki_I*ones(size(IL));
        end
    elseif ctrl_mode == CTRL_MODELFREE
        % u = (-F_hat + Kp_I*err_I + Ki_I*int_err_I)/alpha_IL: the model's duty (ModelFree_duty),
        % the switched IGBT; complementary: the low IGBT, duty_top = 1 - u
        f0 = (-F_hat + Kp_I*err_I)./alpha_IL;
        g = Ki_I./alpha_IL.*ones(size(IL));
        if pwm_mode == PWM_MODE_COMPLEMENTARY
            f0 = 1 - f0;
            g = -g;
        end
    elseif ctrl_mode == CTRL_FBLIN
        R_L = theta_sys(:, 1);
        VD = theta_sys(:, 2);
        den = VD + V_HV;
        if pwm_mode == PWM_MODE_BOOST
            % duty_bot = 1 - (V_LV - IL*R_L - L*u_IL)/(VD + V_HV)
            num = VD + V_HV - V_LV + IL.*R_L;
        elseif pwm_mode == PWM_MODE_COMPLEMENTARY
            % synchronous bridge as control.c (VD neglected; either power direction):
            % duty_top = (V_LV - IL*R_L - L*u_IL)/V_HV
            den = V_HV*ones(size(IL));
            num = V_LV - IL.*R_L;
            f0 = (num - ctrl.L*Kp_I*err_I)./den;
            g = -ctrl.L*Ki_I./den;
            d = f0 + g.*int_err_I;
            return
        else
            % buck: duty_top = (VD + V_LV + IL*R_L + L*u_IL)/(VD + V_HV)
            num = VD + V_LV + IL.*R_L;
        end
        % u_IL = Kp_I*err_I + Ki_I*int_err_I: imposed IL_dot
        f0 = (num + ctrl.L*Kp_I*err_I)./den;
        g = ctrl.L*Ki_I./den;
    end
    d = f0 + g.*int_err_I;
end
