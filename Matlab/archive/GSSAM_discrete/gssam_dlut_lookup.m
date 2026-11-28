function [Ad, Bd] = gssam_dlut_lookup(d, dlut_in)
%GSSAM_DLUT_LOOKUP Lookup table of A_d, B_d kept on the MATLAB side.
%   GSSAM_DLUT_LOOKUP([], dlut) stores the table (from build_gssam_dlut).
%   [Ad, Bd] = GSSAM_DLUT_LOOKUP(d) interpolates it (gssam_dlut_eval).
%
%   Used by the "Lookup table (MATLAB side)" variant of
%   simulink/GSSAM_sim_discrete.slx, which calls it as MATLAB code at each
%   duty update. The table never passes through Simulink as a block
%   parameter, so it does not affect the model compile.
%   simulate_gssam_discrete stores the table right before each run.

    persistent dlut
    if nargin == 2
        dlut = dlut_in;
        Ad = []; Bd = [];
        return
    end
    if isempty(dlut)
        error("gssam_dlut_lookup:empty", "No table stored: call gssam_dlut_lookup([], dlut) first.");
    end
    [Ad, Bd] = gssam_dlut_eval(d, dlut);
end
