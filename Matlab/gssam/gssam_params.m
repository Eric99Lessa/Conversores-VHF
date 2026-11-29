function p = gssam_params(converter, options)
%GSSAM_PARAMS Converter and test parameters shared by the GSSAM and switching simulations.
%   p = GSSAM_PARAMS() for the boost, GSSAM_PARAMS("Buck") for the buck.
%   GSSAM_PARAMS(..., Bidirectional=true): synchronous converter (two switches
%   per phase, current in both directions, interleaved_<...>_sync_switching.slx);
%   no diode conducts, so p.VD = 0 and p.bidirectional = true.
%   Every value used by the GSSAM models and by the switching model
%   (interleaved_<boost|buck>_switching.slx) comes from this struct, so both
%   always describe the same circuit.
%
%   Component values are not set here: they are read from the Simulink data
%   dictionaries of the components (components/, see
%   build_component_dictionaries), chosen by name:
%     GSSAM_PARAMS(..., Inductor="inductor_IT80_75")   (default "inductor_80uH")
%     Capacitor="capacitor", Diode="diode", IGBT="igbt", MOSFET="mosfet"
%   The switching models read the same dictionaries (through components.sldd,
%   set by use_components(p)). p.components keeps, per component type, the
%   dictionary name and its values; p.L, p.R_L, p.C, p.VD, p.R_on are copies used by
%   the GSSAM.

    arguments
        converter (1,1) string {mustBeMember(converter, ["Boost", "Buck"])} = "Boost"
        options.Bidirectional (1,1) logical = false
        options.Inductor (1,1) string = "inductor_80uH"
        options.Capacitor (1,1) string = "capacitor"
        options.Diode (1,1) string = "diode"
        options.IGBT (1,1) string = "igbt"
        options.MOSFET (1,1) string = "mosfet"
    end

    %% Converter
    p.converter = converter;    % "Boost" or "Buck" (switching models exist for both; the GSSAM
                                %   also supports "BuckBoost")
    p.switch_mode = 0;          % 0 = NO, 1 = NC (see common/enums.m)
    p.n_phases = 3;

    % Components (Simulink data dictionaries). Diode boost/buck: IGBT + diode;
    % bidirectional: two MOSFETs per phase.
    if options.Bidirectional
        names = struct('inductor', options.Inductor, 'capacitor', options.Capacitor, ...
                       'mosfet', options.MOSFET);
    else
        names = struct('inductor', options.Inductor, 'capacitor', options.Capacitor, ...
                       'diode', options.Diode, 'igbt', options.IGBT);
    end
    for type = string(fieldnames(names)).'
        p.components.(type) = read_component(names.(type), type);
    end
    p.L      = p.components.inductor.L;     % [H]   inductance per phase
    p.R_L    = p.components.inductor.R;     % [Ohm] inductor series resistance
    p.C      = p.components.capacitor.C;    % [F]   output capacitance
    % On-resistance of the device that carries the phase current while the switch is
    % closed / open (added to R_L by the GSSAM, gssam_resistance)
    if options.Bidirectional
        p.VD   = 0;                         % [V]   the channel conducts in both directions
        p.R_on = p.components.mosfet.R_ds;  % [Ohm] switch on-resistance
        p.R_closed = p.components.mosfet.R_ds;  % high MOSFET
        p.R_open   = p.components.mosfet.R_ds;  % low MOSFET
    else
        p.VD   = p.components.diode.Vf;     % [V]   diode forward voltage
        p.R_on = p.components.igbt.R_on;    % [Ohm] switch on-resistance
        p.R_closed = p.components.igbt.R_on;    % IGBT
        p.R_open   = p.components.diode.R_on;   % diode
    end
    p.f_sw   = 20e3;            % [Hz]  PWM frequency (firmware: PWM_FREQUENCY_HZ)
    p.T      = 1/p.f_sw;        % [s]   PWM period
    p.f_ctrl = 1e3;             % [Hz]  duty update rate (controller). Must divide f_sw.
    p.T_ctrl = 1/p.f_ctrl;      % [s]   duty is held (zero-order hold) between updates

    %% Operating point and test
    p.Vin    = 12;              % [V]   input voltage
    p.R_load = 1;               % [Ohm] load resistance (10 Ohm until 2026-11-25: with the 80 uH
                                %   inductor that load put every phase in DCM)
    p.d0     = 0.40;            % duty before the step (all phases)
    p.d1     = 0.60;            % duty after the step
    % Test length follows the plant speed: with the 80 uH / 0.1 Ohm inductor the LC resonance
    % is ~280 Hz, damping ~0.35, L/R_L = 0.8 ms -> settled ~10 ms after the step.
    t_before = 0.02;            % [s] steady state before the step
    p.t_end  = 0.1;             % [s]
    p.t_step = t_before + p.T/2;% [s] not on a sample instant on purpose: every model applies
                                %     the new duty at the next duty update (k*T_ctrl). A step
                                %     exactly on a sample instant is ambiguous in floating point.

    %% Simulation limits and logging (GSSAM_sim)
    p.max_run_time = [120 1500];% [s] wall-time limit of one GSSAM run at order 1 and at order 10
                                %   (execution only, compile not counted; linear in between, at least 60 s): order 3 ~430 s,
                                %   order 5 ~730 s. simulate_gssam stops a run that exceeds it
    p.log_decimation = 10;      % save the instantaneous IL, Vout (y) every N solver steps over the
                                %   whole run. Inside the comparison windows (gssam_windows) y is
                                %   also saved at every step, separately (y_win)
    p.log_decimation_dc = 10;   % save the averaged (DC) values every N solver steps
    p.rel_tol  = 1e-6;          % GSSAM_sim solver (ode45) relative tolerance
    p.abs_tol  = 1e-8;          %   absolute tolerance
    p.max_step = p.T/10;        %   maximum step [s]

    %% Switching model (Simscape) solver
    p.sw_rel_tol = 1e-8;        % relative and absolute tolerance. The Vout ripple is ~1e-5 of Vout:
    p.sw_abs_tol = 1e-10;       %   with RelTol 1e-4 (the models' own setting) the 60 kHz Vout ripple
                                %   came out 13 % low and 17 deg shifted from what the model's own
                                %   inductor currents give (I_C/(j w C)); 1e-8 agrees to 0.6 %

    %% Exponential integrator (GSSAM_expint, simulate_gssam Method="expint")
    p.expint_spp = 30;          % steps per PWM period, h = T/expint_spp. Multiple of n_phases, so
                                %   each phase takes its new duty exactly at a step boundary
    p.expint_dense_pts = 400;   % points per period when rebuilding the waveforms between
                                %   steps inside the comparison windows (expint_dense_output)

    %% Bidirectional (synchronous) converter: no diode drop
    if options.Bidirectional
        p.bidirectional = true;     % only then, so runs saved before still match
        p.VD_body = p.components.mosfet.body_Vf;   % MOSFET body diodes: conduct only while both
                                    %   gates of a phase are low (t = 0, gate edges)
    end
end

function c = read_component(name, type)
%READ_COMPONENT Values of the entry <type> of components/<name>.sldd.
    file = which(name + ".sldd");
    if isempty(file)
        error("gssam_params:noDictionary", "Data dictionary %s.sldd not found " + ...
              "(run build_component_dictionaries).", name);
    end
    dd = Simulink.data.dictionary.open(file);
    sec = getSection(dd, 'Design Data');
    if ~exist(sec, type)
        error("gssam_params:noEntry", "%s.sldd has no entry '%s'.", name, type);
    end
    c = getValue(getEntry(sec, type));
    if isfield(c, 'tol')
        c = rmfield(c, 'tol');   % the GSSAM uses the nominal values (simulate_switching too)
    end
    c.dictionary = name;
end
