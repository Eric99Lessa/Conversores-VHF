function prof = profile_steps(p, v0, t, v)
%PROFILE_STEPS Piecewise-constant profile: v0 from t = 0, then v(k, :) from t(k) + T/2.
%   prof = PROFILE_STEPS(p, v0, t, v) returns prof.t = [0; t(:) + p.T/2] and
%   prof.v = [v0; v] (one row per point, held until the next). Used for the open-loop duty
%   command (duty_profiles) and the closed-loop current reference (controller_settings).
%   The change times are moved T/2 off the update grid: every model applies a change at
%   the next update (k*T_ctrl), and a change exactly on an update instant is ambiguous in
%   floating point.
%
%   Example: a staircase of the duty, 0.45 / 0.5 / 0.55 from 20 / 40 / 60 ms
%     prof = profile_steps(p, p.d0, [0.02 0.04 0.06], [0.45; 0.5; 0.55]);

    arguments
        p (1,1) struct
        v0 (1,:) double
        t (1,:) double {mustBeNonnegative}
        v double
    end
    v = reshape(v, numel(t), []);                    % a vector of values: one per change
    assert(all(diff(t) > 0), "profile_steps: the change times must increase.");
    n = max(numel(v0), size(v, 2));                 % one column, or one per phase
    prof.t = [0; t(:) + p.T/2];
    prof.v = [v0.*ones(1, n); v.*ones(1, n)];
end
