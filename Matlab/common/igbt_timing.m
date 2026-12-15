function tm = igbt_timing(p)
%IGBT_TIMING When the IGBTs of a leg conduct, from the PWM edges (asymmetric switching delays).
%   tm = IGBT_TIMING(p) (p from converter_params). Each IGBT turns on p.t_on_delay after its gate's rising
%   edge and off p.t_off_delay after its falling edge; ext = t_off_delay - t_on_delay >= 0. Fields:
%     on, off, ext   [s] the two delays and their difference
%     start          [s] period start of the plants that model the gates (dcm_leg: PWL, GSSAM_DCM, Triangle):
%                    single switch on, complementary off (the earliest turn-on is then t_dead - ext later)
%     t_ext          [s] pulse extension of the switched IGBT in those plants (single switch; 0 complementary)
%     t_dead         [s] effective dead time of the complementary gates: p.t_dead - ext (0 single switch).
%                    Shifting the period start by off, each gate interval [a, b) of dcm_gates becomes
%                    [a - ext, b): the dead intervals shrink by ext, the conduction ones grow by it.
%     gssam_delay    [s] pulse start of the GSSAM's u (no dead time modelled; on top of p.t_dead_shift)
%     gssam_ext      duty extension of the GSSAM's u: + ext/T in the single switch (its pulse is ext longer);
%                    complementary: the dead time, - i_dir*t_dead/T (CCM, i_dir = +1 source on LV, -1 on HV):
%                    the low IGBT's state lasts D_bot*T - i_dir*t_dead (findings, #72); source on HV it
%                    starts when the high IGBT turns off (gssam_delay = off)
%     t_comp         [s] the dead-time compensation (block "Dead-time compensation", simulate_converter's
%                    t_dead_comp): t_dead in the complementary gating with p.dead_time_comp, else 0. With it
%                    a complementary leg conducts exactly d*T.
    tm.on = p.t_on_delay;
    tm.off = p.t_off_delay;
    tm.ext = tm.off - tm.on;
    comp = converter_mode(p).gating == "Complementary";
    if comp
        tm.start = tm.off;
        tm.t_ext = 0;
        tm.t_dead = p.t_dead - tm.ext;
        if tm.t_dead <= 0
            error("igbt_timing:dead", "Dead time %.3g s shorter than the IGBT delay difference %.3g s.", ...
                  p.t_dead, tm.ext);
        end
    else
        tm.start = tm.on;
        tm.t_ext = tm.ext;
        tm.t_dead = 0;
    end
    tm.gssam_delay = tm.on;
    tm.gssam_ext = tm.ext/p.T;
    if comp && converter_mode(p).flow == "Buck"        % source on HV: current negative at both edges
        tm.gssam_delay = tm.off;
    end
    tm.t_comp = 0;
    if comp
        i_dir = 1 - 2*(converter_mode(p).flow == "Buck");
        tm.gssam_ext = -i_dir*tm.t_dead/p.T;
        if isfield(p, 'dead_time_comp') && p.dead_time_comp     % off unless asked (plant comparisons)
            tm.t_comp = tm.t_dead;
        end
    end
end
