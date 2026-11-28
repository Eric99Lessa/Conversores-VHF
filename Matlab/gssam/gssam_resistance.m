function R = gssam_resistance(p)
%GSSAM_RESISTANCE Series resistances passed to gssam_ss as its R_L argument.
%   R = [p.R_L, p.R_closed, p.R_open]: inductor resistance, and the on-resistance
%   of the device carrying the phase current while the switch is closed (IGBT /
%   high MOSFET) and open (diode / low MOSFET), see gssam_params and
%   gssam_matrices. Parameters without R_closed (runs saved before) give p.R_L.
    if isfield(p, 'R_closed')
        R = [p.R_L, p.R_closed, p.R_open];
    else
        R = p.R_L;
    end
end
