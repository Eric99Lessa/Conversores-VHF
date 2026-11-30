function [Kp, Ki, info] = piGainsFrequencyResponse(G, wc, PM_deg, options)
%PIGAINSFREQUENCYRESPONSE PI gains by frequency response: crossover wc, phase margin PM_deg.
%   [Kp, Ki] = PIGAINSFREQUENCYRESPONSE(G, wc, PM_deg) for a PI C(s) = Kp + Ki/s and a plant
%   given as a function handle G(s) (complex frequency response), so that the open loop
%   C(jwc)*G(jwc) has unit magnitude at wc [rad/s] and phase -180 deg + PM_deg.
%   Method of external/cascaded_PI_Bacon/PI_design.m (CBA2026 classical PI, "K-factor"):
%       Mc  = 1/|G(jwc)|                          (compensator magnitude at wc)
%       phc = PM - (angle(G(jwc)) + pi)           (compensator phase at wc)
%       Kp  = Mc*cos(phc),   Ki = -Mc*wc*sin(phc)  (C(jwc) = Kp - j*Ki/wc)
%
%   PIGAINSFREQUENCYRESPONSE(G, wc, PM_deg, Ts=Ts) designs in discrete time: G is then a
%   function of z (the plant sampled with period Ts, e.g. its ZOH discretization) and the
%   PI is the one the controller runs, with a Tustin (trapezoidal) integral:
%       C(z) = Kp + Ki*(Ts/2)*(z + 1)/(z - 1)
%   At z = exp(j*wc*Ts) the integrator is -j*(Ts/2)*cot(wc*Ts/2), so the same conditions give
%       Kp = Mc*cos(phc),   Ki = -Mc*sin(phc)/((Ts/2)*cot(wc*Ts/2))
%   (-> the continuous formula when wc*Ts -> 0). wc must be below the Nyquist frequency pi/Ts.
%
%   A valid PI needs phc in (-90, 0] deg (Kp >= 0, Ki > 0); otherwise the requested margin
%   cannot be reached with a PI at that crossover and an error is raised.
%   info: Mc, phase of G and of C at wc [deg].

    arguments
        G (1,1) function_handle
        wc (1,1) double {mustBePositive}
        PM_deg (1,1) double
        options.Ts (1,1) double {mustBeNonnegative} = 0
    end

    Ts = options.Ts;
    if Ts > 0
        if wc >= pi/Ts
            error("piGainsFrequencyResponse:nyquist", "wc = %.4g rad/s is above the Nyquist frequency %.4g rad/s.", wc, pi/Ts);
        end
        Gw = G(exp(1j*wc*Ts));
        integ = (Ts/2)*cot(wc*Ts/2);          % |Tustin integrator| at wc (phase -90 deg)
    else
        Gw = G(1j*wc);
        integ = 1/wc;                         % |1/(j*wc)|
    end
    Mc = 1/abs(Gw);
    phc = deg2rad(PM_deg) - (angle(Gw) + pi);
    phc = angle(exp(1j*phc));                 % wrap to (-pi, pi]
    Kp = Mc*cos(phc);
    Ki = -Mc*sin(phc)/integ;
    info = struct('Mc', Mc, 'plant_phase_deg', rad2deg(angle(Gw)), 'pi_phase_deg', rad2deg(phc));
    if Kp < 0 || Ki <= 0
        error("piGainsFrequencyResponse:infeasible", ...
              "A PI cannot give %.0f deg of margin at %.4g rad/s: it would need %.1f deg of phase " + ...
              "(plant %.1f deg), outside (-90, 0].", PM_deg, wc, info.pi_phase_deg, info.plant_phase_deg);
    end
end
