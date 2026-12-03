function p = converter_params(converter, options)
%CONVERTER_PARAMS Converter and test parameters of every simulation (all plants of simulate_converter,
%   control design, component dictionaries).
%   p = CONVERTER_PARAMS() for the boost, CONVERTER_PARAMS("Buck") for the buck.
%   CONVERTER_PARAMS(..., Bidirectional=true): complementary gate signals (both
%   switches of each leg driven), so the phase current can reverse and the
%   converter never enters DCM; p.bidirectional = true. Either orientation:
%   CONVERTER_PARAMS("Boost", Bidirectional=true) has the source on LV (the firmware's
%   PWM_MODE_COMPLEMENTARY), CONVERTER_PARAMS("Buck", Bidirectional=true) on HV
%   (simulation only). See converter_mode. The legs are IGBTs with
%   antiparallel diodes (as the hardware): an IGBT conducts only collector ->
%   emitter, so while the current keeps its sign the circuit is the same as with
%   one switch driven (same VD, R_closed, R_open). The GSSAM does not model the
%   sign change of the drop when a phase current crosses zero (light load).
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
%   dictionary name and its values; p.L, p.R_L, p.C_LV, p.C_HV, p.VD, p.R_on, p.t_gate_delay are copies
%   used by the GSSAM.
%
%   Side circuits (every plant: Simscape, SPS, GSSAM, CasADi averaged; see simulate_converter):
%     CONVERTER_PARAMS(..., SourceCircuit="Generator"): the source is the 3-phase generator +
%       diode rectifier (generator.sldd, rectifier.sldd; boost orientation only: the generator is
%       on LV) instead of the ideal DC source. p.rpm (generator speed) is set so that the
%       no-load rectified voltage is the source voltage p.V_LV: sqrt(2)*K_e*rpm - 2*Vf = V_LV
%       (K_e: line-line RMS EMF per rpm). Under load the bus sags (generator R, L, diodes).
%     CONVERTER_PARAMS(..., SourceCircuit="Variac"): the source is the 3-phase grid through a
%       3-phase variac + the same diode rectifier (the generator's circuit with the variac's
%       values, variac.sldd: 220 V line-line, 60 Hz, ideal; boost orientation only). Fixed
%       position p.variac_ratio (output / input voltage), by default the one whose no-load
%       rectified voltage is p.V_LV: sqrt(2)*ratio*V_ll_rms - 2*Vf = V_LV (12 V: ratio ~0.046).
%     CONVERTER_PARAMS(..., LoadCircuit="ZIP"): ZIP load instead of the resistor
%       (simulink/+side_circuits/zip_load.ssc), p.zip = fractions [z i p] (sum 1) of the
%       nominal power taken as constant conductance, constant current and constant power,
%       V0 / P0 (NaN: the initial load-side voltage and the power the resistor p.R_load takes
%       there, so the run starts in the same steady state as with the resistor) and V_min_frac
%       (below V_min_frac*V0 the I and P parts are conductances: finite current down to 0 V).
%     The fields p.source_circuit / p.load_circuit exist only when not the default ("DC",
%     "Resistor"), so runs saved before still match.
%
%   Bus voltages and capacitances are named by side (bus_sides): the source
%   voltage is p.V_LV in the boost and p.V_HV in the buck (bidirectional: by orientation);
%   the GSSAM uses the capacitance of the load side (p.C_HV in the boost, p.C_LV
%   in the buck).

    arguments
        converter (1,1) string {mustBeMember(converter, ["Boost", "Buck"])} = "Boost"
        options.Bidirectional (1,1) logical = false
        options.Inductor (1,1) string = "inductor_80uH"
        options.Capacitor (1,1) string = "capacitor"
        options.Diode (1,1) string = "diode"
        options.IGBT (1,1) string = "igbt"
        options.GateDriver (1,1) string = "gate_driver"
        options.SourceCircuit (1,1) string {mustBeMember(options.SourceCircuit, ["DC", "Generator", "Variac"])} = "DC"
        options.LoadCircuit (1,1) string {mustBeMember(options.LoadCircuit, ["Resistor", "ZIP"])} = "Resistor"
    end

    %% Converter
    p.converter = converter;    % "Boost" or "Buck"
    p.switch_mode = 0;          % 0 = NO, 1 = NC (see common/enums.m)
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
    p.VD     = p.components.diode.Vf;       % [V]   diode forward voltage (fixed value: no IGBT
                                            %       datasheet data yet, see diode.sldd)
    p.R_on   = p.components.igbt.R_on;      % [Ohm] switch on-resistance
    p.t_gate_delay = p.components.gate_driver.t_delay;  % [s] gate-driver propagation delay: every
                                            %   switching edge comes this long after the PWM edge
                                            %   (Simscape Gate Driver, SPS gate delay, GSSAM pulse start)
    % On-resistance of the device that carries the phase current while the switch is
    % closed / open (the GSSAM gets R_L argument [p.R_L, p.R_closed, p.R_open])
    p.R_closed = p.components.igbt.R_on;    % IGBT
    p.R_open   = p.components.diode.R_on;   % diode

    p.f_sw   = 20e3;            % [Hz]  PWM frequency (firmware: PWM_FREQUENCY_HZ)
    p.T      = 1/p.f_sw;        % [s]   PWM period
    p.f_ctrl = 1e3;             % [Hz]  duty update rate (controller). Must divide f_sw.
    p.T_ctrl = 1/p.f_ctrl;      % [s]   duty is held (zero-order hold) between updates

    %% Operating point and test
    source_side = bus_sides(converter);
    p.("V_" + source_side) = 12;% [V]   source voltage: p.V_LV (boost) or p.V_HV (buck)
    p.R_load = 1;               % [Ohm] load resistance (10 Ohm until 2026-11-25: with the 80 uH
                                %   inductor that load put every phase in DCM)
    p.d0     = 0.383;           % duty before the step (all phases), of the main switch (low IGBT
    p.d1     = 0.617;           %   in the boost, high IGBT in the buck; d_top in both bidirectional
                                %   orientations); duty after the step.
                                %   The GSSAM switching function u has duty d, or 1 - d in the
                                %   bidirectional mode (u = low IGBT, d = d_top; converter_mode).
                                %   ~1 - 1/phi and 1/phi (golden ratio), not 0.4 / 0.6: the
                                %   amplitude of harmonic n goes with sin(n*pi*d), which is 0 at
                                %   every multiple of 5 for d = 0.4 / 0.6 (harmonics 15, 30, 45
                                %   of the load voltage missing). Here |sin(n*pi*d)| >= 0.066 up
                                %   to n = 45 (since 2026-12-01)
    % Test length follows the plant speed: with the 80 uH / 0.1 Ohm inductor the LC resonance
    % is ~280 Hz, damping ~0.35, L/R_L = 0.8 ms -> settled ~10 ms after the step.
    t_before = 0.02;            % [s] steady state before the step
    p.t_end  = 0.1;             % [s]
    p.t_step = t_before + p.T/2;% [s] not on a sample instant on purpose: every model applies
                                %     the new duty at the next duty update (k*T_ctrl). A step
                                %     exactly on a sample instant is ambiguous in floating point.

    %% Switching model initial state (simulate_converter, switching plants)
    p.ic_order = 12;            % GSSAM order whose periodic steady state at t = 0 sets the initial
                                %   inductor currents and load-side voltage of the switching runs.
                                %   3 until 2026-11-30: it rounded off the triangle's corner at t = 0
                                %   (bidirectional: IL 0.09 A low, a start-up bump of ~5 ms)

    %% Simulation limits and logging (GSSAM plants)
    p.max_run_time = [120 1500];% [s] wall-time limit of one GSSAM run at order 1 and at order 10
                                %   (execution only, compile not counted; linear in between, at least 60 s): order 3 ~430 s,
                                %   order 5 ~730 s. simulate_converter stops a run that exceeds it
    p.log_decimation = 1;       % save the instantaneous IL, load-side V (y) every N solver steps over the
                                %   whole run. Inside the comparison windows (gssam_windows) y is
                                %   also saved at every step, separately (y_win). 1: the exact step
                                %   has only expint_spp = 3 steps per period (10 until 2026-11-30, at T/30)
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
                                %   it at T_ctrl would alias the ripple). Switching plants (Simscape, SPS)
    p.sensor_spp_gssam = 3;     % the same with a GSSAM plant, whose Sensors filter the averaged outputs (y_dc:
                                %   no switching ripple to alias), so T_sensor = T/3 is enough
                                %   (simulate_converter). The exact step needs expint_spp to be a multiple of
                                %   it (fixed-step discrete solver)
    % ADC noise, added after the RC at each conversion (sensor_noise). The firmware averages
    % ADC_SAMPLES_PER_CH back-to-back readings (adc.c adc_read_avg): the variance of the mean of
    % n independent readings is var/n (std/sqrt(n)); the ripple is not reduced by it (the
    % readings span much less than a PWM period).
    p.adc_samples = 4;          % ADC_SAMPLES_PER_CH (config.h)
    p.adc_noise_counts = 3;     % [counts] std of one reading. PLACEHOLDER, not measured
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

    %% Side circuits (only when not the default: runs saved before still match)
    if options.SourceCircuit == "Generator"
        if source_side ~= "LV"
            error("converter_params:generatorSide", "The generator is on LV: boost orientation only.");
        end
        p.source_circuit = "Generator";
        p.components.generator = read_component("generator", "generator");
        p.components.rectifier = read_component("rectifier", "rectifier");
        p.rpm = (p.V_LV + 2*p.components.rectifier.Vf)/(sqrt(2)*p.components.generator.K_e);  % [rpm]
    end
    if options.SourceCircuit == "Variac"
        if source_side ~= "LV"
            error("converter_params:variacSide", "The variac + rectifier is on LV: boost orientation only.");
        end
        p.source_circuit = "Variac";
        p.components.variac = read_component("variac", "variac");
        p.components.rectifier = read_component("rectifier", "rectifier");
        p.variac_ratio = (p.V_LV + 2*p.components.rectifier.Vf)/(sqrt(2)*p.components.variac.V_ll_rms);
    end
    if options.LoadCircuit == "ZIP"
        p.load_circuit = "ZIP";
        p.zip = struct('fractions', [1 1 1]/3, ... % [z i p] of the nominal power, sum 1
                       'V0', NaN, ...             % [V] nominal voltage (NaN: initial load voltage)
                       'P0', NaN, ...             % [W] nominal power (NaN: V0^2/R_load)
                       'V_min_frac', 0.5);        % I and P parts are conductances below V_min_frac*V0
    end

    %% Bidirectional: complementary gate signals
    if options.Bidirectional
        p.bidirectional = true;     % only then, so runs saved before still match
        % The GSSAM switching function u is the low IGBT, whose pulse starts the period as
        % the MCPWM output A; u has duty 1 - d (p.d0/p.d1 stay d_top). Boost: u = 1 closes
        % the main switch (NO, switch_mode 0, as the single-switch boost). Buck: u = 1 opens
        % the main (high) switch: NC
        p.switch_mode = double(converter == "Buck");
        if converter == "Boost"
            % same low-IGBT duties as the single-switch boost (the same operating points):
            % d_top = 1 - 0.383 -> 1 - 0.617
            [p.d0, p.d1] = deal(1 - p.d0, 1 - p.d1);
        end
        p.t_dead = 2e-6;            % [s] dead time between the two gates of a leg (switching model
                                    %   only; firmware PWM_DEADTIME_RED/FED = 20). The GSSAM has none
        if converter == "Boost"
            % [s] delay of the GSSAM pulses (on top of t_gate_delay), bidirectional boost only.
            % Each turn-on comes t_dead after its PWM edge; in the boost orientation the phase
            % current is positive (LV -> switch node) at both dead intervals, so the high diode
            % conducts in both: the low state starts t_dead late and ends on time. The
            % controller's compensation (d_top - sign(IL)*t_dead/T, switching plants) restores the
            % width by moving the falling edge, so the switching model's low pulse is the
            % commanded one t_dead later. In the buck orientation the current is negative at both
            % dead intervals (low diode): the low state ends t_dead late and the compensation
            % removes exactly that, no shift. Valid in CCM only (the current keeps its sign at
            % both edges); at light load the edges differ and the sign compensation is wrong
            % (TODO.md items 18, 19)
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
