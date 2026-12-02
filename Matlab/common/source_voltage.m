function V = source_voltage(p)
%SOURCE_VOLTAGE Voltage of the source-side bus: p.V_LV (boost) or p.V_HV (buck).
%   V = SOURCE_VOLTAGE(p) is the first GSSAM input, u = [V; VD; I_load]
%   (bus_sides gives which side is the source); simulate_converter passes it to the
%   GSSAM plant in gssam_p.u_src.
    V = p.("V_" + bus_sides(p));
end
