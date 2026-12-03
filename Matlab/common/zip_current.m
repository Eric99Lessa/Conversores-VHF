function i = zip_current(v, z)
%ZIP_CURRENT Current of the ZIP load at voltage v (the law of simulink/+side_circuits/zip_load.ssc).
%   i = ZIP_CURRENT(v, z), z = struct with V0 [V], P0 [W], z, i, p (fractions of P0, sum 1) and
%   V_min [V] (simulate_converter's zip_load):
%
%     i = G*v + I0*v/vm + P*v/vm^2,   vm = max(v, V_min)
%
%   G = z*P0/V0^2 (conductance), I0 = i*P0/V0, P = p*P0: for v >= V_min the constant-conductance,
%   constant-current and constant-power parts, below V_min the I and P parts become conductances
%   (continuous at V_min, finite down to 0 V). Written with max only, so the same code runs on
%   numbers, in a MATLAB Function block (SPS plant) and on CasADi symbols (CasADi plant).
    G = z.z*z.P0/z.V0^2;
    I0 = z.i*z.P0/z.V0;
    P = z.p*z.P0;
    vm = max(v, z.V_min);
    i = G*v + I0*v/vm + P*v/vm^2;
end
