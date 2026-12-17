function p = converter_params(converter, options)
%CONVERTER_PARAMS Converter and test parameters of every simulation (all plants of simulate_converter,
%   control design, component dictionaries).
%   p = CONVERTER_PARAMS(converter, LV=, HV=): converter "Boost" | "Buck" | "Bidirectional"
%   (p.converter: the gating, the firmware's three PWM modes: only the low IGBTs, only the high
%   IGBTs, or both IGBTs of each leg, complementary) and the circuit connected to each side
%   (p.lv_circuit, p.hv_circuit): one source, "DC" (ideal DC source), "Generator" or "Variac"
%   (source_circuits), and one load, "Resistor" (p.R_load) or "ZIP". Where the source is sets the power
%   flow (converter_mode(p).flow, bus_sides(p)): Boost needs the source on LV and Buck on HV
%   (as the firmware); Bidirectional takes either (source on HV: simulation only). Defaults:
%   Boost and Bidirectional LV="DC", HV="Resistor"; Buck LV="Resistor", HV="DC".
%   Bidirectional: complementary gate signals, so the phase current can reverse and the
%   converter never enters DCM. The legs are IGBTs with antiparallel diodes (as the hardware):
%   an IGBT conducts only collector -> emitter, so while the current keeps its sign the circuit
%   is the same as with one switch driven (same VD, R_closed, R_open). The GSSAM does not model
%   the sign change of the drop when a phase current crosses zero (light load).
%   Every value used by the GSSAM models and by the switching model
%   (simulink/interleaved_3ph_converter.slx, Simscape plant built on half_bridge_3ph.slx)
%   comes from this struct, so both always describe the same circuit.
%
%   Component values are not set here: they are read from the Simulink data
%   dictionaries of the components (components/, see
%   build_component_dictionaries), chosen by name:
%     CONVERTER_PARAMS(..., Inductor="inductor_IT80_75")   (default "inductor_80uH")
%     Capacitor="capacitor", Diode="diode", IGBT="igbt", GateDriver="gate_driver"
%   The switching models read the same dictionaries (through components.sldd,
%   set by use_components(p)). p.components keeps, per component type, the
%   dictionary name and its values; p.L, p.R_L, p.C_LV, p.C_HV, p.VD, p.R_on, p.VI, p.t_on_delay, p.t_off_delay are copies
%   used by the GSSAM.
%
%   CONVERTER_PARAMS(..., V_src=12): the source voltage p.V_LV or p.V_HV [V] (the source side);
%   set it here, not afterwards, so the generator speed / variac position below follow it.
%
%   Side circuits (every plant: Simscape, SPS, GSSAM, CasADi averaged; see simulate_converter):
%     CONVERTER_PARAMS(..., LV="Generator"): the source is the 3-phase generator +
%       diode rectifier (generator.sldd, rectifier.sldd; either side, as HV=) instead of the ideal DC source.
%       p.rpm (generator speed) is set so that the no-load rectified voltage is the source voltage
%       V_src (p.V_LV or p.V_HV): sqrt(6)*K_e*rpm - 2*Vf = V_src
%       (K_e: phase RMS EMF per rpm; line-line sqrt(3)*K_e*rpm). Under load the bus sags (generator R, L, diodes).
%       Never below p.rpm_min (1800 rpm, the engine's idle): a lower V_src is raised to the
%       no-load voltage at idle (~22 V), so read p.V_LV / p.V_HV back.
%     CONVERTER_PARAMS(..., LV="Variac"): the source is the 3-phase grid through a
%       3-phase variac + the same diode rectifier (the generator's circuit with the variac's
%       values, variac.sldd: 220 V line-line, 60 Hz, R 20 mOhm and L 30 uH placeholders; either side). Fixed
%       position p.variac_ratio (output / input voltage), by default the one whose no-load
%       rectified voltage is V_src: sqrt(2)*ratio*V_ll_rms - 2*Vf = V_src (12 V: ratio ~0.046).
%     CONVERTER_PARAMS(..., HV="ZIP") (or LV="ZIP"): ZIP load instead of the resistor
%       (simulink/+side_circuits/zip_load.ssc), p.zip = fractions [z i p] (sum 1) of the
%       nominal power taken as constant conductance, constant current and constant power,
%       V0 / P0 (NaN: the initial load-side voltage and the power the resistor p.R_load takes
%       there, so the run starts in the same steady state as with the resistor) and V_min_frac
%       (below V_min_frac*V0 the I and P parts are conductances: finite current down to 0 V).
%
%   Bus voltages and capacitances are named by side (bus_sides): the source voltage is p.V_LV
%   or p.V_HV (the source side); the GSSAM uses the capacitance of the load side.

    arguments
        converter (1,1) string {mustBeMember(converter, ["Boost", "Buck", "Bidirectional"])} = "Boost"
        options.LV (1,1) string {mustBeMember(options.LV, ["", "DC", "Generator", "Variac", "Resistor", "ZIP"])} = ""
        options.HV (1,1) string {mustBeMember(options.HV, ["", "DC", "Generator", "Variac", "Resistor", "ZIP"])} = ""
        options.Inductor (1,1) string = "inductor_80uH"
        options.Capacitor (1,1) string = "capacitor"
        options.Diode (1,1) string = "diode"
        options.V_src (1,1) double {mustBePositive} = 12
        options.IGBT (1,1) string = "igbt"
        options.GateDriver (1,1) string = "gate_driver"
    end

    %% Converter and side circuits
    p.converter = converter;    % "Boost" | "Buck" | "Bidirectional" (gating)
    p.lv_circuit = options.LV;  % circuit on each side (bus_sides)
    p.hv_circuit = options.HV;
    if p.lv_circuit == ""
        p.lv_circuit = "DC";
        if converter == "Buck" || ismember(p.hv_circuit, source_circuits())
            p.lv_circuit = "Resistor";
        end
    end
    if p.hv_circuit == ""
        p.hv_circuit = "Resistor";
        if ~ismember(p.lv_circuit, source_circuits())
            p.hv_circuit = "DC";
        end
    end
    if ismember(p.lv_circuit, source_circuits()) == ismember(p.hv_circuit, source_circuits())
        error("converter_params:sides", "One side needs a source and the other a load (LV %s, HV %s).", ...
              p.lv_circuit, p.hv_circuit);
    end
    [source_side, ~, source_circuit, load_circuit] = bus_sides(p);
    if converter == "Boost" && source_side ~= "LV"
        error("converter_params:flow", "The Boost needs its source on LV (firmware).");
    elseif converter == "Buck" && source_side ~= "HV"
        error("converter_params:flow", "The Buck needs its source on HV (firmware).");
    end
    % GSSAM switching function u = the switched IGBT. NO (0): u = 1 closes the main switch of the
    % flow (low IGBT LV -> HV, high HV -> LV); NC (1): u = 1 opens it, the complementary mode with
    % the source on HV, where u is the low IGBT (see common/enums.m, gssam_leg)
    p.switch_mode = double(converter == "Bidirectional" && source_side == "HV");
    p.n_phases = 3;

    % Components (Simulink data dictionaries): IGBT + antiparallel diode per switch
    names = struct('inductor', options.Inductor, 'capacitor', options.Capacitor, ...
                   'diode', options.Diode, 'igbt', options.IGBT, 'gate_driver', options.GateDriver);
    for type = string(fieldnames(names)).'
        p.components.(type) = read_component(names.(type), type);
    end
    p.L      = p.components.inductor.L;     % [H]   inductance per phase
    p.R_L    = p.components.inductor.R;     % [Ohm] inductor series resistance
    p.C_LV   = p.components.capacitor.C;    % [F]   LV bus capacitance
    p.C_HV   = p.components.capacitor.C;    % [F]   HV bus capacitance (same dictionary as LV for
                                            %       now: the switching model reads capacitor.C for both)
    p.ESR    = p.components.capacitor.ESR;  % [Ohm] series resistance of each bus bank: every plant's load-side
                                            %       bus voltage is v_C + ESR*i_C (2026-12-14); none on a bus fed
                                            %       by a rectifier (simulate_converter ESR_bus, 2026-12-15)
    p.VD     = p.components.diode.Vf;       % [V]   diode forward voltage (module's inverse diode, diode.sldd)
    p.R_on   = p.components.igbt.R_on;      % [Ohm] IGBT on-resistance
    p.VI     = p.components.igbt.V_CE0;     % [V]   IGBT threshold V_CE0 (user, 2026-12-15): every plant's IGBT drop is
                                            %       VI + R_on*i. The averaged plants carry it on their VD input with the
                                            %       coefficient p.VI/p.VD (a device drop always opposes the current)
    % [s] IGBT switching delays after the gate's PWM edge: gate driver + the IGBT's delay + half its
    % rise / fall (igbt.sldd, SKiM450GD126D; user, 2026-12-15). Every plant turns an IGBT on
    % p.t_on_delay after its gate's rising edge and off p.t_off_delay after its falling edge: Simscape
    % Gate Driver tHigh / tLow, SPS gates delayed by both and OR'ed, PWL / GSSAM_DCM / Triangle (dcm_leg)
    % and the GSSAM pulses (simulate_converter). The off delay is longer: each pulse is
    % t_off_delay - t_on_delay longer, and the complementary gates' dead time that much shorter.
    igbt = p.components.igbt;
    p.t_on_delay  = p.components.gate_driver.t_delay + igbt.td_on + igbt.tr/2;
    p.t_off_delay = p.components.gate_driver.t_delay + igbt.td_off + igbt.tf/2;
    % On-resistance of the device that carries the phase current while the switch is
    % closed / open (the GSSAM gets R_L argument [p.R_L, p.R_closed, p.R_open])
    p.R_closed = p.components.igbt.R_on;    % IGBT
    p.R_open   = p.components.diode.R_on;   % diode

    p.f_sw   = 20e3;            % [Hz]  PWM frequency (firmware: PWM_FREQUENCY_HZ)
    p.T      = 1/p.f_sw;        % [s]   PWM period
    p.f_ctrl = 1e3;             % [Hz]  duty update rate (controller). Must divide f_sw.
    p.T_ctrl = 1/p.f_ctrl;      % [s]   duty is held (zero-order hold) between updates

    %% Operating point and test
    p.("V_" + source_side) = options.V_src;   % [V] source voltage: p.V_LV or p.V_HV (the source
                                %   side); V_src= sets it before the generator speed / variac position
    p.R_load = 1;               % [Ohm] load resistance (10 Ohm until 2026-11-25: with the 80 uH
                                %   inductor that load put every phase in DCM)
    p.d0     = 0.383;           % duty of the switched IGBT (all phases): low IGBT in the Boost and the
                                %   Bidirectional (d_top = 1 - d), high IGBT in the Buck; the GSSAM
                                %   switching function u has this duty (converter_mode). Held for the
                                %   whole run unless p.duty_profile is set (duty_profiles; the GSSAM
                                %   study's step: 0.383 -> 0.617 at 20 ms). Bidirectional with the
                                %   source on HV: 1 - 0.383 (the buck's operating point, d_top 0.383)
                                %   0.383 / 0.617 ~1 - 1/phi and 1/phi (golden ratio), not 0.4 / 0.6:
                                %   the amplitude of harmonic n goes with sin(n*pi*d), which is 0 at
                                %   every multiple of 5 for d = 0.4 / 0.6 (harmonics 15, 30, 45
                                %   of the load voltage missing). Here |sin(n*pi*d)| >= 0.066 up
                                %   to n = 45 (since 2026-12-01)
    % Test length follows the plant speed: with the 80 uH / 0.1 Ohm inductor the LC resonance
    % is ~280 Hz, damping ~0.35, L/R_L = 0.8 ms -> settled ~10 ms after the step. The steps
    % (duty_profiles, controller_settings) are at 20 ms: 20 ms of steady state first.
    p.t_end  = 0.1;             % [s]

    %% Switching model initial state (simulate_converter, switching plants)
    p.ic_order = 12;            % GSSAM order whose periodic steady state at t = 0 sets the initial
                                %   inductor currents and load-side voltage of the switching runs.
                                %   3 until 2026-11-30: it rounded off the triangle's corner at t = 0
                                %   (Bidirectional: IL 0.09 A low, a start-up bump of ~5 ms)

    %% Simulation limits and logging (GSSAM plants)
    p.max_run_time = [120 1500];% [s] wall-time limit of one GSSAM run at order 1 and at order 10
                                %   (execution only, compile not counted; linear in between, at least 60 s): order 3 ~430 s,
                                %   order 5 ~730 s. simulate_converter stops a run that exceeds it
    p.log_decimation = 1;       % save the instantaneous IL, load-side V (y) every N solver steps over the
                                %   whole run. Inside the comparison windows (gssam_windows) y is
                                %   also saved at every step, separately (y_win). The exact step's solver
                                %   steps at T_sensor = T/30 since 2026-12-08 (the state at T/3), so y has
                                %   30 points per period
    p.log_decimation_dc = 1;    % save the averaged (DC) values every N solver steps
    p.rel_tol  = 1e-6;          % GSSAM plant solver (ode45) relative tolerance
    p.abs_tol  = 1e-8;          %   absolute tolerance
    p.max_step = p.T/10;        %   maximum step [s]

    %% Sensors (every plant)
    p.f_sensor = 1000;          % [Hz] cutoff of the sensor RC filter seen by the controller (sensor_noise;
                                %   100 Hz until 2026-11-29: too slow for the current loop). Not yet
                                %   checked against the hardware
    p.sensor_spp = 30;          % the RC filter is simulated as a discrete filter, exact for its input held
    p.T_sensor = p.T/p.sensor_spp;  %   over T_sensor = T/sensor_spp [s]: much shorter than the PWM period, so
                                %   it averages the switching ripple as the analog filter does (sampling
                                %   it at T_ctrl would alias the ripple). Every plant: the GSSAM's Sensors
                                %   filter its instantaneous output y (ripple included) since 2026-12-08
                                %   (T/3 on the averaged y_dc before); the exact step runs its solver at
                                %   T_sensor, so sensor_spp must be a multiple of expint_spp
    % ADC noise, added after the RC at each conversion (sensor_noise). The firmware averages
    % ADC_SAMPLES_PER_CH back-to-back readings (adc.c adc_read_avg): the variance of the mean of
    % n independent readings is var/n (std/sqrt(n)); the ripple is not reduced by it (the
    % readings span much less than a PWM period).
    p.adc_samples = 4;          % ADC_SAMPLES_PER_CH (config.h)
    p.adc_mode = "Burst";       % "Burst": the firmware's adc_read_avg at the control instant | "DMA"
                                %   (simulation only, Firmware: not written yet): the channels [IL_1..IL_n,
                                %   V_LV, V_HV] converted in turn, each at f_dma, every reading with the
                                %   noise of one reading; the controller gets each channel's block of the
                                %   last f_dma/f_ctrl readings (sensor_noise DMA scan, control_task)
    p.f_dma = 40e3;             % [Hz] DMA rate per channel (2 per PWM period); a multiple of the control rate
    p.adc_noise_counts = 12;    % [counts] std of one reading (averaged: IL 0.1 A, V_LV 0.19 V, V_HV 0.28 V). PLACEHOLDER, not measured
    adc_lsb.LV = 0.031158767346203;   % [V/count] calibration.h ADC_LIN_COEFF1 (below ADC_THR)
    adc_lsb.HV = 0.046537663880674;   % [V/count]
    adc_lsb.IL = 0.016355301309278;   % [A/count]
    p.var_LV = (p.adc_noise_counts*adc_lsb.LV)^2;   % variance of one reading [V^2], [A^2]
    p.var_HV = (p.adc_noise_counts*adc_lsb.HV)^2;
    p.var_IL = (p.adc_noise_counts*adc_lsb.IL)^2;

    %% Switching model (Simscape) solver
    p.sw_rel_tol = 1e-8;        % relative and absolute tolerance. The load-side voltage ripple is
    p.sw_abs_tol = 1e-10;       %   ~1e-5 of the voltage: with RelTol 1e-4 (the models' own setting) the 60 kHz ripple
                                %   came out 13 % low and 17 deg shifted from what the model's own
                                %   inductor currents give (I_C/(j w C)); 1e-8 agrees to 0.6 %
    p.sw_log_spp = 120;         % extra logged points per PWM period (AdditionalOutputTimes on a T/120 grid: the
                                %   solver's interpolation, no smaller steps, no extra run time). With the solver
                                %   steps only (up to 1.67 us apart) straight lines between them cut the 60 kHz
                                %   ripple's peaks 1.7 % (#4, 2026-12-14). Refine 2-4 tried: it refines every
                                %   small step at the switching events too, 15x the points and 10x slower

    %% Switching model with Specialized Power Systems blocks (plant "SPS")
    p.sps_R_source = 1e-6;      % [Ohm] resistance in series with the ideal DC source: SPS does not allow an
                                %   ideal voltage source across the bus capacitor (simulation artifact; with
                                %   the capacitor it is a ~ns time constant)
    p.sps_zip_tau = 1/(30*p.f_sw);  % [s] lag of the ZIP load's voltage measurement (SPS only): the SPS
                                %   network declares direct feedthrough, so a current source driven by
                                %   the bus voltage makes an algebraic loop; T/30, well below the period
    p.sps_R_snubber = 1e5;      % [Ohm] resistive snubber of every SPS IGBT and diode (continuous SPS needs
                                %   a path when a switch opens; 1e-5 S leakage)

    %% Exponential integrator (plant GSSAM_expint, simulate_converter Plant="GSSAM_expint")
    p.expint_spp = 3;           % steps per PWM period, h = T/expint_spp. Multiple of n_phases, so
                                %   each phase takes its new duty exactly at a step boundary; 3 is the
                                %   least (30 until 2026-11-30: same results, 7x the execution time). The
                                %   step is exact for constant inputs; the load current ramps linearly
                                %   over a step (first-order hold)
    p.expint_dense_pts = 400;   % points per period when rebuilding the waveforms between
                                %   steps inside the comparison windows (expint_dense_output)

    %% Side circuits
    V_src = p.("V_" + source_side);
    if source_circuit == "Generator"
        p.components.generator = read_component("generator", "generator");
        p.components.rectifier = read_component("rectifier", "rectifier");
        p.rpm_min = 1800;       % [rpm] idle speed of the engine that drives the generator (user, 2026-12-09)
        p.rpm = (V_src + 2*p.components.rectifier.Vf)/(sqrt(6)*p.components.generator.K_e);  % [rpm]
        if p.rpm < p.rpm_min    % below idle: the engine can't turn that slowly, so raise the source voltage
            p.rpm = p.rpm_min;
            p.("V_" + source_side) = sqrt(6)*p.components.generator.K_e*p.rpm - 2*p.components.rectifier.Vf;
        end
    end
    if source_circuit == "Variac"
        p.components.variac = read_component("variac", "variac");
        p.components.rectifier = read_component("rectifier", "rectifier");
        p.variac_ratio = (V_src + 2*p.components.rectifier.Vf)/(sqrt(2)*p.components.variac.V_ll_rms);
    end
    if load_circuit == "ZIP"
        p.zip = struct('fractions', [1 1 1]/3, ... % [z i p] of the nominal power, sum 1
                       'V0', NaN, ...             % [V] nominal voltage (NaN: initial load voltage)
                       'P0', NaN, ...             % [W] nominal power (NaN: V0^2/R_load)
                       'V_min_frac', 0.5);        % I and P parts are conductances below V_min_frac*V0
    end

    %% Bidirectional: complementary gate signals
    if converter == "Bidirectional"
        % The GSSAM switching function u is the low IGBT, whose pulse starts the period as
        % the MCPWM output A; p.d0 is its duty (d_top = 1 - d). Source on LV: the
        % single-switch boost's duty (the same operating point); source on HV: the buck's,
        % d_top 0.383
        if source_side == "HV"
            p.d0 = 1 - p.d0;
        end
        p.t_dead = 2e-6;            % [s] dead time between the two gates of a leg (firmware
                                    %   PWM_DEADTIME_RED/FED = 20); the GSSAM models its effect on the
                                    %   duty (igbt_timing gssam_ext), in CCM
        p.dead_time_comp = false;   % the simulation's dead-time compensation (block outside the
                                    %   Controller, dead_time_compensation): off, as on the bench (the
                                    %   integrator absorbs the dead time); on only in plant comparisons
                                    %   (model_cases, user 2026-12-15)
        if source_side == "LV"
            % [s] delay of the GSSAM pulses (on top of the IGBT delays), source on LV only.
            % Each turn-on comes t_dead after its PWM edge; with the source on LV the phase
            % current is positive (LV -> switch node) at both dead intervals, so the high diode
            % conducts in both: the low state starts t_dead late and ends on time. The
            % controller's compensation (d_bot + sign(IL)*t_dead/T, switching plants) restores the
            % width by moving the falling edge, so the switching model's low pulse is the
            % commanded one t_dead later. With the source on HV the current is negative at both
            % dead intervals (low diode): the low state ends t_dead late and the compensation
            % removes exactly that, no shift. Valid in CCM only (the current keeps its sign at
            % both edges); at light load the edges differ and the sign compensation is wrong
            % (task_plan.md #18, #19)
            p.t_dead_shift = p.t_dead;
        end
    end
end

function c = read_component(name, type)
%READ_COMPONENT Values of the entry <type> of components/<name>.sldd.
    file = which(name + ".sldd");
    if isempty(file)
        error("converter_params:noDictionary", "Data dictionary %s.sldd not found " + ...
              "(run build_component_dictionaries).", name);
    end
    dd = Simulink.data.dictionary.open(file);
    sec = getSection(dd, 'Design Data');
    if ~exist(sec, type)
        error("converter_params:noEntry", "%s.sldd has no entry '%s'.", name, type);
    end
    c = getValue(getEntry(sec, type));
    if isfield(c, 'tol')
        c = rmfield(c, 'tol');   % the GSSAM uses the nominal values (simulate_converter too)
    end
    c.dictionary = name;
end
