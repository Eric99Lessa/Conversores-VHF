function [V, pp] = rectifier_peak_ideal(I, V_ll_rms, f, Vf, C, R)
%RECTIFIER_PEAK_IDEAL Mean bus voltage and ripple of a 3-phase diode bridge fed by an ideal source
%   (no source L: the variac, variac.sldd) on the capacitor C, loaded by the constant current I.
%   [V, pp] = RECTIFIER_PEAK_IDEAL(I, V_ll_rms, f, Vf, C, R): I [A] (vector), line-line RMS voltage
%   V_ll_rms [V], frequency f [Hz], diode forward voltage Vf [V], C [F], R [Ohm] the resistance of the
%   conducting path (2 R_on + 2 R_s; default 0); V the mean [V], pp the peak to peak [V] of the bus
%   voltage. A = sqrt(2) V_ll_rms, w = 2 pi f, envelope of the six pulses A cos(w tau) - 2 Vf,
%   |tau| <= T6/2, T6 = 1/(6 f):
%     peak charging (I < C A w/2): from each peak the capacitor follows the falling envelope while
%       it falls slower than I/C, until sin(w tau1) = I/(C A w); then it discharges linearly,
%       v = v1 - I (t - tau1)/C, until the next pulse's rising envelope catches it up at t_d
%     continuous conduction (I >= C A w/2): the bus follows the envelope, V = 3 A/pi - 2 Vf,
%       pp = A (1 - cos(pi/6))
%   then V - R I (the drop of the mean current; exact in continuous conduction, an approximation
%   of the charging pulses' drop otherwise). Checked against side_circuit in
%   generation_system/scripts/rectifier_average_model.
    if nargin < 6
        R = 0;
    end
    w = 2*pi*f;
    A = sqrt(2)*V_ll_rms;
    T6 = 1/(6*f);
    V_pk = A - 2*Vf;
    V = zeros(size(I));
    pp = zeros(size(I));
    for k = 1:numel(I)
        s = max(I(k), 0)/(C*A*w);
        if s >= 1/2
            V(k) = 3*A/pi - 2*Vf;
            pp(k) = A*(1 - cos(pi/6));
        elseif s == 0
            V(k) = V_pk;
        else
            tau1 = asin(s)/w;
            v1 = A*cos(w*tau1) - 2*Vf;
            line = @(t) v1 - I(k)*(t - tau1)/C;
            td = fzero(@(t) A*cos(w*(t - T6)) - 2*Vf - line(t), [T6/2 T6]);
            V(k) = (A/w*sin(w*tau1) - 2*Vf*tau1 ...                          % on the falling envelope
                    + (v1 + line(td))/2*(td - tau1) ...                       % linear discharge
                    - A/w*sin(w*(td - T6)) - 2*Vf*(T6 - td))/T6;              % on the rising envelope
            pp(k) = V_pk - line(td);
        end
        V(k) = V(k) - R*max(I(k), 0);
    end
end
