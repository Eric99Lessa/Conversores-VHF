function [Kv, kv] = dcm_bus(ic, leg)
%DCM_BUS Load-side bus voltage of the DCM plants with the capacitor's ESR, as a row over the state.
%   [Kv, kv] = DCM_BUS(ic, leg): V_load = Kv*[i_1..i_n; v_C] + kv*I_load, with ic(k) the coefficient
%   of phase k's current into the bus capacitor (leg.IC of its conduction state) and v_C the
%   capacitor's own voltage. From V_load = v_C + ESR*i_C, i_C = ic'*i - I_load - V_load/R_load:
%       V_load = g*(v_C + ESR*(ic'*i - I_load)),   g = 1/(1 + ESR/R_load)   (R_load Inf: g = 1)
%   and the capacitor current i_C = (V_load - v_C)/ESR = g*(ic'*i - I_load - v_C/R_load).
    g = 1/(1 + leg.ESR/leg.R_load);
    Kv = g*[leg.ESR*ic(:).', 1];
    kv = -g*leg.ESR;
end
