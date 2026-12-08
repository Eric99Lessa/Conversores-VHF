function [data, p] = observer_dataset(options)
%OBSERVER_DATASET Dataset of the observer experiments: one simulated run of the Boost.
%   [data, p] = OBSERVER_DATASET() runs the Boost (DC source on LV, resistor on HV), open loop
%   with the duty step of duty_profiles(p, "step"), through simulate_converter, and returns
%   what the controller sees and the true signals. p = converter_params("Boost"): the component
%   values come from the data dictionaries (p.L, p.R_L, p.VD, p.C_HV, ...).
%   data:
%     Ts                   sample time (p.T_ctrl)
%     td                   ADC sample times (column)
%     IL_m, LV_m, HV_m     ADC samples (sensor RC + noise + ZOH); IL_m N x n_phases, as measured
%                          (LV -> switch node, positive in the Boost)
%     duty                 N x n_phases, the low IGBT's duty held at each sample (duty profile)
%     tc, IL, LV, HV, I_load   the plant's continuous signals
%   Options: Plant= (simulate_converter's, default "GSSAM_expint", order 12), t_end= [s] (default 0.1).

    arguments
        options.Plant (1,1) string = "GSSAM_expint"
        options.t_end (1,1) double {mustBePositive} = 0.1
    end
    p = converter_params("Boost");
    p.duty_profile = duty_profiles(p, "step");
    p.t_end = options.t_end;
    res = simulate_converter(p, Plant=options.Plant);

    data.Ts = p.T_ctrl;
    data.td = res.adc.t(:);
    data.IL_m = res.adc.IL;
    data.LV_m = res.adc.LV(:);
    data.HV_m = res.adc.HV(:);
    k = sum(data.td >= p.duty_profile.t.', 2);        % last profile point at or before each sample
    data.duty = p.duty_profile.d(k, :).*ones(1, p.n_phases);
    data.tc = res.t;
    data.IL = res.IL;
    data.LV = res.V_LV;
    data.HV = res.V_HV;
    data.I_load = res.I_load;
end
