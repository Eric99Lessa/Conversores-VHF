function out = run_bench_emulator(p, options)
%RUN_BENCH_EMULATOR The bench, simulated: the PWL plant with the firmware's controller, driven like the board.
%   RUN_BENCH_EMULATOR() runs the Boost of converter_params with the firmware's control core (the MEX of
%   Firmware/main/control_step.c, simulate_converter(..., ControllerCode="Firmware")) on the PWL plant, and serves
%   the communication ESP32's protocol on 127.0.0.1:5555 (BenchLink): connect Firmware/web/bench.html
%   ("Simulation", ws://127.0.0.1:5555) or Firmware/python/serial_telemetry.py (PORT = 'socket://127.0.0.1:5555')
%   and use them as on the bench: INFO, M, O, D, I, V, G, recording, profiles (run on simulated time).
%   RUN_BENCH_EMULATOR(p, Name=Value) another converter / side circuits (converter_params(conv, LV=, HV=)).
%
%   As the board: boots in open loop with duty 0 and IL_ref 0 (the plant starts at the steady state of duty 0), the
%   PWM mode fixed by p.converter (the firmware's compile-time PWM_MODE), everything else as it is flashed: control_config.h,
%   calibration.h and the gains the firmware computes at each M command (gains.c). Nothing of them is set here.
%   Telemetry: the firmware's frames; t_exec_us is the MEX's time on this PC, t_period_us the nominal period,
%   adc_raw 0 (no ADC model), the applied duty truncated to MCPWM ticks (the plant gets the controller's duty: #37).
%
%   Time: the simulation's; the page shows it against the PC's clock. With a DC source it keeps up with real time here
%   (2026-12-18, off the charger; 0.67x with StepsPerPeriod 6), generator / variac ~20-30x slower; never faster (RealTime). Without a client the simulation waits. Ctrl+C or StopTime ends the run.
%   Memory: each To Workspace block keeps only its last MaxPoints samples (the client's CSV is the record).
%
%   Options:
%     Port       TCP port (127.0.0.1)                                     default 5555
%     StopTime   simulated seconds                                        default 60
%     Plant      a plant of simulate_converter that runs the Controller   default "PWL"
%     StepsPerPeriod  samples of the plant per PWM period (p.sensor_spp): 3 (real time), 6, 12, 15 or 30 (the
%                studies). The plant is exact at any of them; the sensors see fewer points of the ripple: mean current
%                off by up to 0.06 A at 3 (0.19 A at 50 A), 0.03 A at 6                      default 3
%     RealTime   never faster than real time                              default true
%     MaxPoints  samples kept per To Workspace block                      default 1000
%     Console    start the page's server (Firmware/web/serve.py: saves the runs in Firmware/bench_data) when it is
%                not running; it opens the page in the browser                default true
%   out: the Simulink.SimulationOutput (last MaxPoints samples).

    arguments
        p (1,1) struct = converter_params("Boost")
        options.Port (1,1) double {mustBeInteger, mustBePositive} = 5555
        options.StopTime (1,1) double {mustBePositive} = 60
        options.Plant (1,1) string = "PWL"
        options.StepsPerPeriod (1,1) double {mustBeMember(options.StepsPerPeriod, [3 6 12 15 30])} = 3
        options.RealTime (1,1) logical = true
        options.MaxPoints (1,1) double {mustBeInteger, mustBePositive} = 1000
        options.Console (1,1) logical = true
    end
    if options.Console
        start_console();
    end

    % The firmware as it is flashed: the compile-time choices of control_config.h (but the PWM mode, p.converter's), its
    % parameters (calibration.h) and the gains it computes itself at each M command (gains.c)
    fw = str2func(build_firmware_control(converter_mode(p).pwm_mode, Board=true));
    fw_info = fw('info');
    assert(fw_info.z_count == 5, "run_bench_emulator: no HV current sensor in the simulation (IL_OUT_MEAS).");
    p.f_ctrl = fw_info.control_rate_hz;
    p.T_ctrl = 1/p.f_ctrl;
    fprintf("  bench emulator: %s, %s plant, the firmware as configured (%g Hz)\n", run_name(p), options.Plant, p.f_ctrl);

    % The board at power-up: duty 0 (open loop); the mode comes from M commands
    p.sensor_spp = options.StepsPerPeriod;
    p.T_sensor = p.T/p.sensor_spp;
    p.side_circuit_spp = p.sensor_spp;   % AC sources' circuit (ode23t): larger steps and 1e-4 (studies: T/30, 1e-6), 3x
    p.rel_tol = 1e-4;                    %   faster with the same V_LV and IL to 1 mV, 1 mA (variac, 2026-12-18)
    p.d0 = 0;
    p.t_end = options.StopTime;
    ctrl = controller_settings(p);   % only its size and rate count: firmware_control_task takes the firmware's own
    simIn = simulate_converter(p, "Plant", options.Plant, "Controller", ctrl, "ControllerCode", "Firmware", ...
                               "SimulationInputOnly", true);
    simIn = keep_last_points(simIn, options.MaxPoints);

    % The link
    link = BenchLink(fw, options.Port, options.RealTime);
    bench_link(link);
    cleanup = onCleanup(@() bench_link([]));
    clear firmware_control_task   % its C state restarts
    out = sim(simIn);
    fprintf("  bench emulator: done at t = %.3f s (%d control periods)\n", link.k*p.T_ctrl, link.k);
    clear cleanup link
end

function simIn = keep_last_points(simIn, n)
%KEEP_LAST_POINTS Every To Workspace block of the model keeps only its last n samples (memory of long runs).
    mdl = simIn.ModelName;
    was_loaded = bdIsLoaded(mdl);
    w = warning("off", "all");   % loading outside simulate_converter: the source blocks' enumerations warn
    load_system(mdl);
    warning(w);
    blocks = find_system(mdl, "LookUnderMasks", "all", "FollowLinks", "on", ...
                         "MatchFilter", @Simulink.match.allVariants, "BlockType", "ToWorkspace");
    if ~was_loaded
        close_system(mdl, 0);
    end
    for k = 1:numel(blocks)
        simIn = simIn.setBlockParameter(blocks{k}, "MaxDataPoints", num2str(n));
    end
end

function start_console()
%START_CONSOLE Starts Firmware/web/serve.py (the bench page with Firmware/bench_data) unless it already answers.
    url = "http://127.0.0.1:8000";
    try
        webread(url + "/api/ping", weboptions("Timeout", 1));
        fprintf("  bench console: %s/bench.html (Simulation)\n", url);
        return
    catch
    end
    serve = fullfile(fileparts(mfilename("fullpath")), "..", "..", "Firmware", "web", "serve.py");
    system(sprintf('python3 "%s" > /dev/null 2>&1 &', serve));   % opens the page in the browser
    fprintf("  bench console started: %s/bench.html (Simulation; runs saved in Firmware/bench_data)\n", url);
end
