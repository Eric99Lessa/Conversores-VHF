function [D_bot, D_top] = dead_time_compensation(duty_bot, duty_top, IL, pwm_mode, t_dead_comp, T_pwm, ctrl)
%DEAD_TIME_COMPENSATION Dead-time compensation of the duties written to the PWM (simulation only).
%   [D_bot, D_top] = DEAD_TIME_COMPENSATION(duty_bot, duty_top, IL, pwm_mode, t_dead_comp, T_pwm, ctrl):
%   the block "Dead-time compensation" of interleaved_3ph_converter, between the Controller and the
%   Plant (outside the controller code: the firmware has none; until 2026-12-15 it was control_task's
%   pwm_update_duty). Complementary mode (pwm_mode 2) only: D_top = duty_top - sign(sum(IL))*t_dead_comp/T_pwm,
%   clamped to the controller's duty limits, D_bot = 1 - D_top; the other modes pass the duties through.
%   One sign for every phase, from the total current (#19 / #29, user 2026-12-15): each phase's own sign
%   made the Bidirectional at light load bistable (a phase near zero flips, its duty jumps 2 t_dead/T and
%   the phases settle with a circulating current).
%   IL: the phase currents the Controller reads (adc bus, as measured LV -> switch node; one column per
%   ADC reading: a DMA block is reduced as the controller does, ctrl.blk_c_val). t_dead_comp: the
%   effective dead time (igbt_timing(p).t_dead; 0: off, simulate_converter).
%#codegen
    DUTY_MIN = 0.0;    % control_task's limits
    DUTY_MAX = 0.9;
    D_bot = duty_bot;
    D_top = duty_top;
    if pwm_mode == 2 && t_dead_comp > 0
        n = numel(duty_top);                      % fixed sizes from the duties (IL may be variable-size)
        I = zeros(n, 1);
        if size(IL, 2) > 1
            I(:) = sum(ctrl.blk_c_val(1:n, :).*IL(1:n, :), 2);
        else
            I(:) = IL(1:n, 1);
        end
        D_top(:) = min(max(duty_top(:) - sign(sum(I))*t_dead_comp/T_pwm, DUTY_MIN), DUTY_MAX);
        D_bot(:) = 1 - D_top(:);
    end
end
