function C = load_capacitance(p)
%LOAD_CAPACITANCE Capacitance of the load-side bus: p.C_HV (boost) or p.C_LV (buck).
%   C = LOAD_CAPACITANCE(p) is the C argument of gssam_ss: the GSSAM state is the
%   load-side capacitor voltage (the source side is an ideal source, so its
%   capacitor has no effect on the averaged model).
    [~, load_side] = bus_sides(p);
    C = p.("C_" + load_side);
end
