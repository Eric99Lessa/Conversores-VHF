function build_buck_switching_model(options)
%BUILD_BUCK_SWITCHING_MODEL Create simulink/interleaved_buck_switching.slx.
%   Copies simulink/interleaved_boost_switching.slx (same devices, sensors,
%   PWM, duty update and logging) and rewires the power stage of each phase
%   as a buck:
%       Vin+ -> I_in sensor -> switch C;  switch E = node SW_i
%       diode: anode on ground, cathode on SW_i (freewheeling)
%       SW_i -> inductor_i -> IL_i sensor -> output node
%       output node -> IC_out sensor -> capacitor;  -> I_load sensor -> load
%   V_CE sensors stay across each switch. The IGBT emitters are no longer
%   grounded (each gate driver stays referenced to its own emitter).
%
%   BUILD_BUCK_SWITCHING_MODEL(Synchronous=true) creates instead
%   simulink/interleaved_buck_sync_switching.slx, the bidirectional
%   (synchronous) buck: each switch and each diode is replaced by an ideal
%   MOSFET (R_ds in both directions when on, body diode; values from mosfet.sldd). The lower one is
%   driven by 1 - pwm_i through a copy of the gate driver, without dead time, so
%   the phase current can be negative (no DCM). No diode conducts: use VD = 0
%   (gssam_params(..., Bidirectional=true)).
%   Run again after changing interleaved_boost_switching.slx.

    arguments
        options.Synchronous (1,1) logical = false
    end

    src = "interleaved_boost_switching";
    dst = "interleaved_buck_switching";
    if options.Synchronous
        dst = "interleaved_buck_sync_switching";
    end
    sim_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), "simulink");
    dst_file = fullfile(sim_dir, dst + ".slx");

    if bdIsLoaded(dst), close_system(dst, 0); end
    if bdIsLoaded(src), close_system(src, 0); end
    load_system(fullfile(sim_dir, src + ".slx"));
    save_system(src, dst_file);
    close_system(dst, 0);
    load_system(dst_file);
    m = char(dst);

    s = [m '/Interleaved boost'];
    set_param(s, 'Name', 'Interleaved buck');
    s = [m '/Interleaved buck'];
    igbt = @(k) [s '/IGBT' newline '(Ideal,' newline 'Switching)' k];
    blk = @(name) [s '/' name];

    % Per phase: inductor, IL sensor, switch, diode, gate driver, V_CE sensor
    ph = struct( ...
        'L',  {blk('Inductor'), blk('Inductor1'), blk('Inductor2')}, ...
        'CS', {blk('Current Sensor1'), blk('Current Sensor3'), blk('Current Sensor4')}, ...
        'Q',  {igbt(''), igbt('1'), igbt('2')}, ...
        'D',  {blk('Diode'), blk('Diode1'), blk('Diode2')}, ...
        'GD', {blk('Gate Driver'), blk('Gate Driver1'), blk('Gate Driver2')}, ...
        'VS', {blk('Voltage Sensor1'), blk('Voltage Sensor3'), blk('Voltage Sensor4')});
    refs = {blk('Electrical Reference1'), blk('Electrical Reference2'), blk('Electrical Reference3'), ...
            blk('Electrical Reference4')};
    cs_in = blk('Current Sensor5');  cs_cap = blk('Current Sensor2');  cs_load = blk('Current Sensor6');
    vs_out = blk('Voltage Sensor2'); cap = blk('Capacitor2');  rload = blk('Variable Resistor');
    vin = blk('V_in_conn');

    % Electrical ports (name -> handle). Ports: p/n = LConn1/RConn1, except
    % sensors (n = RConn2), IGBT (C = RConn1, E = RConn2), gate driver (G = RConn1,
    % S = RConn2), variable resistor (p = LConn2, n = RConn1).
    P = @(b, side, k) get_port(b, side, k);
    elec = {};
    for i = 1:3
        elec = [elec, {P(ph(i).L,'L',1), P(ph(i).L,'R',1), P(ph(i).CS,'L',1), P(ph(i).CS,'R',2), ...
                       P(ph(i).Q,'R',1), P(ph(i).Q,'R',2), P(ph(i).D,'L',1), P(ph(i).D,'R',1), ...
                       P(ph(i).GD,'R',2), P(ph(i).VS,'L',1), P(ph(i).VS,'R',2)}]; %#ok<AGROW>
    end
    for r = refs, elec{end+1} = P(r{1}, 'L', 1); end %#ok<AGROW>
    elec = [elec, {P(cs_in,'L',1), P(cs_in,'R',2), P(cs_cap,'L',1), P(cs_cap,'R',2), ...
                   P(cs_load,'L',1), P(cs_load,'R',2), P(vs_out,'L',1), P(vs_out,'R',2), ...
                   P(cap,'L',1), P(cap,'R',1), P(rload,'L',2), P(rload,'R',1), P(vin,'R',1)}];

    % Remove every electrical connection of the power stage
    for k = 1:numel(elec)
        l = get_param(elec{k}, 'Line');
        if l ~= -1 && ishandle(l)
            delete_line(l);
        end
    end

    if options.Synchronous
        ph = make_synchronous(s, ph);
    end

    % Nets of the buck
    nets = {};
    nets{end+1} = [{P(vin,'R',1), P(cs_in,'L',1)}];                                   % Vin+
    nets{end+1} = [{P(cs_in,'R',2)}, arrayfun(@(i) P(ph(i).Q,'R',1), 1:3, 'Uni', 0), ...
                   arrayfun(@(i) P(ph(i).VS,'L',1), 1:3, 'Uni', 0)];                   % switch collectors
    for i = 1:3
        nets{end+1} = {P(ph(i).Q,'R',2), P(ph(i).GD,'R',2), P(ph(i).D,'R',1), ...
                       P(ph(i).L,'L',1), P(ph(i).VS,'R',2)};                           %#ok<AGROW> SW_i
        % (synchronous: ph(i).D is the lower MOSFET, drain = RConn1 on SW_i)
        nets{end+1} = {P(ph(i).L,'R',1), P(ph(i).CS,'L',1)};                          %#ok<AGROW>
    end
    nets{end+1} = [arrayfun(@(i) P(ph(i).CS,'R',2), 1:3, 'Uni', 0), ...
                   {P(cs_cap,'L',1), P(cs_load,'L',1), P(vs_out,'L',1)}];              % output node
    nets{end+1} = {P(cs_cap,'R',2), P(cap,'L',1)};
    nets{end+1} = {P(cs_load,'R',2), P(rload,'L',2)};
    if options.Synchronous
        low = [arrayfun(@(i) P(ph(i).D,'R',2), 1:3, 'Uni', 0), arrayfun(@(i) P(ph(i).GDlow,'R',2), 1:3, 'Uni', 0)];
    else
        low = arrayfun(@(i) P(ph(i).D,'L',1), 1:3, 'Uni', 0);      % diode anodes
    end
    nets{end+1} = [low, ...
                   cellfun(@(r) P(r,'L',1), refs, 'Uni', 0), ...
                   {P(cap,'R',1), P(rload,'R',1), P(vs_out,'R',2)}];                   % ground
    if options.Synchronous          % gate of each MOSFET (the old gate lines went with the IGBTs)
        for i = 1:3
            nets{end+1} = {P(ph(i).GD,'R',1), P(ph(i).Q,'L',1)};                     %#ok<AGROW>
            nets{end+1} = {P(ph(i).GDlow,'R',1), P(ph(i).D,'L',1)};                  %#ok<AGROW>
        end
    end
    for k = 1:numel(nets)
        net = nets{k};
        for j = 2:numel(net)
            add_line(s, net{1}, net{j}, 'autorouting', 'smart');
        end
    end

    desc = ['3-phase interleaved buck (Simscape, near-ideal devices), ' ...
            'built from interleaved_boost_switching.slx by GSSAM/build_buck_switching_model.m'];
    if options.Synchronous
        desc = ['Synchronous (bidirectional) ' desc ': ideal MOSFETs, complementary gates, no dead time'];
    end
    set_param(m, 'Description', desc);
    save_system(m);
    fprintf("Saved %s\n", dst_file);
end

function h = get_port(blk, side, k)
    ph = get_param(blk, 'PortHandles');
    if side == 'L'
        h = ph.LConn(k);
    else
        h = ph.RConn(k);
    end
end

function ph = make_synchronous(s, ph)
%MAKE_SYNCHRONOUS Replace, in every phase, the IGBT and the diode by ideal MOSFETs
%   (G = LConn1, D = RConn1, S = RConn2, like the IGBT) and drive the lower one with
%   1 - pwm_i (From pwm_i -> 1-u -> Simulink-PS -> gate driver copy).
    mos_lib = sprintf('ee_lib/Semiconductors &\nConverters/MOSFET (Ideal,\nSwitching)');
    sps = [s '/Simulink-PS' newline 'Converter'];         % existing converter to copy
    for i = 1:3
        tag = sprintf('pwm%d', i);
        for which = ["Q", "D"]
            old = ph(i).(which);
            pos = get_param(old, 'Position');
            if which == "Q", name = sprintf('M%d high', i); else, name = sprintf('M%d low', i); end
            delete_block(old);
            new = [s '/' name];
            add_block(mos_lib, new, 'Position', pos);
            set_param(new, 'port_option', 'ee.enum.controlport.elec', ...      % electrical gate, as the IGBT
                      'Rds', 'mosfet.R_ds', 'Vth', 'mosfet.Vth', 'Goff', 'mosfet.G_off', ...
                      'diode_param', 'ee.enum.semiconductors.protectionDiode.nodynamics', ...
                      'diode_Vf', 'mosfet.body_Vf', 'diode_Ron', 'mosfet.body_R_on');
            % Body diode: carries the current only while both gates are low (at t = 0,
            % before the gate drivers charge, and during the ~20 ns gate edges); without
            % it the initial inductor currents cannot flow and Simscape drops the ICs.
            ph(i).(which) = new;
        end
        % Gate of the lower MOSFET: 1 - pwm_i
        base = [200 600 + 80*i];
        frm = [s '/' sprintf('From low %d', i)];
        add_block('simulink/Signal Routing/From', frm, 'GotoTag', tag, 'Position', [base 30 + base(1) 20 + base(2)]);
        inv = [s '/' sprintf('Complement %d', i)];
        add_block('simulink/User-Defined Functions/Fcn', inv, 'Expression', '1-u', ...
                  'Position', [60 + base(1) base(2) 120 + base(1) 20 + base(2)]);
        cnv = [s '/' sprintf('S-PS low %d', i)];
        add_block(sps, cnv, 'Position', [150 + base(1) base(2) 180 + base(1) 20 + base(2)]);
        gd = [s '/' sprintf('Gate Driver low %d', i)];
        add_block(ph(i).GD, gd, 'Position', [230 + base(1) base(2) - 10 290 + base(1) 30 + base(2)]);
        add_line(s, [sprintf('From low %d', i) '/1'], [sprintf('Complement %d', i) '/1']);
        add_line(s, [sprintf('Complement %d', i) '/1'], [sprintf('S-PS low %d', i) '/1']);
        pc = get_param(cnv, 'PortHandles'); pg = get_param(gd, 'PortHandles');
        add_line(s, pc.RConn(1), pg.LConn(1));
        ph(i).GDlow = gd;
    end
end
