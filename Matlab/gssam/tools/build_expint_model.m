function build_expint_model()
%BUILD_EXPINT_MODEL Create simulink/GSSAM_expint.slx from simulink/GSSAM_sim.slx.
%   Same model (duty step, per-phase PWM latch, outputs, logging), but the
%   continuous integration of x_dot = A(d)*x + B(d)*u (Integrator + ode45) is
%   replaced by the exact discrete update over a fixed step h = T/p.expint_spp:
%
%       x[k+1] = Phi*x[k] + G0*u[k] + G1*(u[k] - u[k-1])
%
%   Phi = expm(A*h); G0 and G1 are the responses to u held constant and to u
%   varying linearly over the step (extrapolated from the last change).
%   All three come from one expm of an augmented matrix (Van Loan) and are only
%   recomputed when the latched duty changes. h is a multiple of T/3, so every
%   phase takes its new duty exactly at a step boundary.
%
%   Inputs u = [Vin; VD; I_load]: Vin and VD constant (p.Vin, p.VD), I_load from
%   the timeseries I_load_ts (From Workspace, sampled at every step; zero unless
%   simulate_gssam gets LoadCurrent).
%
%   The model also saves the states x, the duty d, the input u and its change du
%   at every step inside the comparison windows (x_win, d_win, u_win, du_win), so
%   simulate_gssam can rebuild the waveforms between steps exactly
%   (expint_dense_output).
%
%   The solver is fixed-step discrete; simulate_gssam sets FixedStep.
%   Run again after changing GSSAM_sim.slx (overwrites GSSAM_expint.slx).

    src = "GSSAM_sim";
    dst = "GSSAM_expint";
    sim_dir = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), "simulink");   % gssam/tools -> simulink
    dst_file = fullfile(sim_dir, dst + ".slx");

    if bdIsLoaded(dst), close_system(dst, 0); end
    load_system(fullfile(sim_dir, src + ".slx"));
    save_system(src, dst_file);          % saves a copy under the new name
    close_system(dst, 0);
    load_system(dst_file);
    m = char(dst);

    % Remove the continuous core
    for blk = ["Integrator", "GSSAM dynamics", "GSSAM matrices", "Inputs [Vin; VD; I_load]"]
        delete_block([m '/' char(blk)]);
    end
    lines = find_system(m, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
    for l = lines.'
        if ~ishandle(l)          % already removed with its parent/branch
            continue
        end
        if get_param(l, 'SrcBlockHandle') == -1 || any(get_param(l, 'DstBlockHandle') == -1)
            delete_line(l);
        end
    end

    % Exact discrete step
    step_blk = [m '/GSSAM step (exponential)'];
    add_block('simulink/User-Defined Functions/MATLAB Function', step_blk, 'Position', [520 180 700 260]);
    chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', step_blk);
    chart.Script = step_code();
    gp = chart.find('-isa', 'Stateflow.Data', 'Name', 'gssam_p');
    gp.Scope = 'Parameter';
    gp.Tunable = false;
    % Explicit rate h: inherited, the loop would take the T/3 rate of the duty latch
    set_param(step_blk, 'SystemSampleTime', 'p.T/p.expint_spp');

    delay_blk = [m '/x[k]'];
    add_block('simulink/Discrete/Unit Delay', delay_blk, 'Position', [760 200 800 240], ...
              'InitialCondition', 'x0', 'SampleTime', 'p.T/p.expint_spp');

    add_line(m, 'Per-phase PWM latch/1', 'GSSAM step (exponential)/1', 'autorouting', 'smart');
    % Inputs: [Vin; VD] constant, I_load from the workspace
    add_block('simulink/Sources/Constant', [m '/Vin, VD'], 'Position', [300 280 360 310], ...
              'Value', '[p.Vin; p.VD]', 'SampleTime', 'p.T/p.expint_spp');
    add_block('simulink/Sources/From Workspace', [m '/I_load'], 'Position', [300 330 360 360], ...
              'VariableName', 'I_load_ts', 'SampleTime', 'p.T/p.expint_spp', 'Interpolate', 'on', ...
              'OutputAfterFinalValue', 'Holding final value');
    add_block('simulink/Signal Routing/Mux', [m '/u = [Vin; VD; I_load]'], 'Position', [420 280 425 360], ...
              'Inputs', '2');
    add_line(m, 'Vin, VD/1', 'u = [Vin; VD; I_load]/1', 'autorouting', 'smart');
    add_line(m, 'I_load/1', 'u = [Vin; VD; I_load]/2', 'autorouting', 'smart');
    add_line(m, 'u = [Vin; VD; I_load]/1', 'GSSAM step (exponential)/2', 'autorouting', 'smart');
    add_line(m, 'x[k]/1', 'GSSAM step (exponential)/3', 'autorouting', 'smart');
    add_line(m, 'GSSAM step (exponential)/1', 'x[k]/1', 'autorouting', 'smart');
    add_line(m, 'x[k]/1', 'GSSAM outputs/1', 'autorouting', 'smart');

    % Dense log: also the states and the duty (exact reconstruction between steps)
    dl = [m '/Dense log (windows)'];
    add_block('simulink/Sources/In1', [dl '/x'], 'Position', [60 140 90 154]);
    add_block('simulink/Sources/In1', [dl '/d'], 'Position', [60 200 90 214]);
    add_block('simulink/Sinks/To Workspace', [dl '/x_win'], 'Position', [200 135 260 160], ...
              'VariableName', 'x_win', 'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf', 'SampleTime', 'p.T/p.expint_spp');
    add_block('simulink/Sinks/To Workspace', [dl '/d_win'], 'Position', [200 195 260 220], ...
              'VariableName', 'd_win', 'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf', 'SampleTime', 'p.T/p.expint_spp');   % every step (d itself changes at T/3)
    add_line(dl, 'x/1', 'x_win/1');
    add_line(dl, 'd/1', 'd_win/1');
    add_line(m, 'x[k]/1', 'Dense log (windows)/2', 'autorouting', 'smart');
    add_line(m, 'Per-phase PWM latch/1', 'Dense log (windows)/3', 'autorouting', 'smart');
    for k = 1:2
        name = ["u", "du"];
        add_block('simulink/Sources/In1', [dl '/' char(name(k))], 'Position', [60 200 + 60*k 90 214 + 60*k]);
        add_block('simulink/Sinks/To Workspace', [dl '/' char(name(k)) '_win'], ...
                  'Position', [200 195 + 60*k 260 220 + 60*k], 'VariableName', char(name(k) + "_win"), ...
                  'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf', 'SampleTime', 'p.T/p.expint_spp');
        add_line(dl, char(name(k) + "/1"), char(name(k) + "_win/1"));
    end
    add_line(m, 'u = [Vin; VD; I_load]/1', 'Dense log (windows)/4', 'autorouting', 'smart');
    add_line(m, 'GSSAM step (exponential)/2', 'Dense log (windows)/5', 'autorouting', 'smart');

    % Fixed-step discrete solver (step set by simulate_gssam)
    set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
              'FixedStep', 'p.T/p.expint_spp');
    set_param(m, 'Description', ['GSSAM with an exact discrete step (exponential integrator), ' ...
              'built from GSSAM_sim.slx by gssam/tools/build_expint_model.m']);
    save_system(m);
    fprintf("Saved %s\n", dst_file);
end

function code = step_code()
code = join([
"function [x_next, du] = gssam_step(d, u, x, gssam_p)"
"%GSSAM_STEP Exact step of x_dot = A(d)*x + B(d)*u over h = gssam_p.h:"
"%   x[k+1] = Phi*x[k] + G0*u[k] + G1*(u[k] - u[k-1])"
"%   Phi = expm(A*h), G0 = int_0^h expm(A*s) ds * B (u held over the step),"
"%   G1 = response to u ramping by (u[k] - u[k-1]) over the step (first-order hold,"
"%   extrapolated). With u constant, x[k] is exact (no truncation error)."
"%   du = u[k] - u[k-1] is also an output (saved in the windows for the exact"
"%   reconstruction between steps)."
"%   Phi, G0, G1 come from one expm of [A*h B*h 0; 0 0 I; 0 0 0] (Van Loan) and"
"%   are recomputed only when d changes. A(d), B(d): gssam_ss (generated by"
"%   gssam/build_gssam.m, selected by gssam/use_gssam_order.m), called as MATLAB code."
"coder.extrinsic('gssam_ss');"
"persistent d_last Phi G0 G1 u_prev"
"n = gssam_p.n;"
"m = 3;"
"if isempty(d_last)"
"    d_last = -ones(size(d));"
"    Phi = zeros(n, n);"
"    G0 = zeros(n, m);"
"    G1 = zeros(n, m);"
"    u_prev = u;"
"end"
"if any(d ~= d_last)"
"    A = zeros(n, n);       % size/type for the extrinsic call"
"    B = zeros(n, m);"
"    [A, B] = gssam_ss(d, gssam_p.L, gssam_p.C, gssam_p.R_L, gssam_p.R_load, gssam_p.T);"
"    h = gssam_p.h;"
"    M = zeros(n + 2*m, n + 2*m);"
"    M(1:n, 1:n) = A*h;"
"    M(1:n, n+1:n+m) = B*h;"
"    M(n+1:n+m, n+m+1:n+2*m) = eye(m);"
"    E = expm(M);"
"    Phi = E(1:n, 1:n);"
"    G0 = E(1:n, n+1:n+m);"
"    G1 = E(1:n, n+m+1:n+2*m);"
"    d_last = d;"
"end"
"du = u - u_prev;"
"x_next = Phi*x + G0*u + G1*du;"
"u_prev = u;"
"end"
], newline);
end
