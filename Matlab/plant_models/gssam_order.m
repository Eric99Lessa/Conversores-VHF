function order = gssam_order(plant, converter)
%GSSAM_ORDER Default harmonic order of a spectral plant for a converter, chosen by the order studies
%   (run_order_study, 2026-12-16): per case the highest order whose step still gains GainMin %-points
%   of ripple error per Gflop; one order per converter, the Bidirectional's the higher of its source
%   on LV and on HV (user, 2026-12-16). GSSAM_DCM's stops where its run passes half the Simscape run
%   (MaxTimeRatio 0.5); its Bidirectional 33 is the rule's pick, 2 % over that limit with the source
%   on HV. GSSAM (ode45) has its own study with the same limit (user, 2026-12-16): the gain never
%   fell below GainMin before it, so each pick is the first order past half the Simscape run (boost 6,
%   buck 12; Bidirectional HV 15, LV 9).
%     plant      "GSSAM" | "GSSAM_expint" | "GSSAM_DCM"
%     converter  "Boost" | "Buck" | "Bidirectional" (p.converter)
    arguments
        plant (1,1) string {mustBeMember(plant, ["GSSAM", "GSSAM_expint", "GSSAM_DCM"])}
        converter (1,1) string {mustBeMember(converter, ["Boost", "Buck", "Bidirectional"])}
    end
    %                       Boost  Buck  Bidirectional
    orders.GSSAM_expint = [   21,   39,   33];
    orders.GSSAM_DCM    = [   21,   21,   33];
    orders.GSSAM        = [    6,   12,   15];
    order = orders.(plant)(converter == ["Boost", "Buck", "Bidirectional"]);
end
