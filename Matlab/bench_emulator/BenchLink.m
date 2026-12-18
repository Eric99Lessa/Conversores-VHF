classdef BenchLink < handle
%BENCHLINK The bench's link to the PC, emulated: the communication ESP32's protocol over a local TCP port.
%   The emulated bench (run_bench_emulator) runs the PWL plant with the firmware's controller (the MEX of
%   Firmware/main/control_step.c); firmware_control_task calls before_step / after_step once per control period.
%   To the PC this is the board: the commands of Firmware/main/console.c (INFO, M, O, D, I, V, G, B, ?), with the same
%   answers, and the firmware's own telemetry frames (Firmware/main/telemetry.c through the MEX: fw('encode')). One
%   client at a time, on 127.0.0.1:Port, either raw TCP (Firmware/python/serial_telemetry.py, PORT =
%   'socket://127.0.0.1:5555') or WebSocket (Firmware/web/bench.html, ws://127.0.0.1:5555): the first bytes decide.
%
%   Emulator only: profiles on simulated time, sent by the client point by point, then started:
%     F <t> <command>   queue a command at t [s] from the start (any command above)
%     F go | F stop     start the queued profile at the next control period | stop it and clear the queue
%   The answer [PROFILE DONE] / [PROFILE STOPPED] comes as a log line.
%
%   Time: the simulation's (seq counts control periods), at most real time (RealTime; slower with an AC source). Without a client the simulation waits (its time stops) until one connects.

    properties (SetAccess = private)
        Port
        observer = 1        % observer (OBS_NONE / OBS_KF / OBS_MODEL_KF, O command): the board boots with the KF
        mode = 0            % control mode (CTRL_OPEN / CTRL_CASCADE / CTRL_FBLIN): the board boots in open loop
        d_cmd = [0; 0; 0]   % open-loop duty per phase (D command), fraction
        IL_ref = 0          % current reference (I command), per phase, control direction
        Vout_ref = 24       % voltage reference (V command; the board's boot value, main.c)
        mask                % telemetry groups (G command, TELEM_ALWAYS_MASK added)
        k = 0               % control periods run
        fw                  % the firmware MEX as flashed (build_firmware_control Board=true)
        info                % the firmware MEX's compile-time settings (duty limits, rate)
    end

    properties (Access = private)
        server
        always
        valid
        ws = []             % [] not decided yet, true WebSocket, false raw TCP
        connected = false
        rx = uint8([])      % received, not parsed (WebSocket framing)
        line = ''           % command line being received
        out = uint8([])     % frames not sent yet (sent in batches)
        n_out = 0
        t_flush
        t_wall0             % wall clock of period k0 (pacing)
        k0 = 0
        real_time
        prof_t = []         % profile: times [s] and commands
        prof_cmd = strings(0)
        prof_i = 0          % next point; 0: not running
        prof_k0 = 0         % period the profile started at
    end

    properties (Constant, Access = private)
        BATCH_FRAMES = 50   % frames per write (and at most BATCH_S apart)
        BATCH_S = 0.05
        WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
    end

    methods
        function obj = BenchLink(fw, port, real_time)
            obj.fw = fw;
            obj.Port = port;
            obj.real_time = real_time;
            obj.info = fw('info');
            lines = fw('telem');
            tok = regexp(lines{1}, 'always=0x([0-9a-fA-F]+)', 'tokens', 'once');
            obj.always = hex2dec(tok{1});
            obj.valid = 2^(numel(lines) - 2) - 1;           % one TGROUP line per group
            obj.mask = obj.always;
            for attempt = 1:60      % the last run's connection keeps the port ~60 s (TIME_WAIT): wait for it
                try
                    obj.server = tcpserver("127.0.0.1", port);
                    break
                catch e
                    if attempt == 60 || ~contains(e.message, "in use")
                        rethrow(e)
                    elseif attempt == 1
                        fprintf("  bench emulator: port %d in use (the last run's connection closing?), waiting...\n", port);
                    end
                    pause(2);
                end
            end
            obj.t_flush = tic;
        end

        function delete(obj)
            delete(obj.server);                             % closes the port
        end

        function [mode, IL_ref, d_cmd, Vout_ref, observer] = before_step(obj)
        %BEFORE_STEP The commands received since the last period (and the profile's due ones), then the references.
            obj.wait_client();
            obj.poll();
            obj.run_profile();
            mode = obj.mode;  IL_ref = obj.IL_ref;  d_cmd = obj.d_cmd;  Vout_ref = obj.Vout_ref;
            observer = obj.observer;
        end

        function after_step(obj, t_exec_us)
        %AFTER_STEP This period's telemetry frame (the firmware's bytes), sent in batches; real-time pacing.
            seq = mod(obj.k, 65536);
            frame = obj.fw('encode', seq, obj.mask, t_exec_us, 1e6/obj.info.control_rate_hz);
            obj.out = [obj.out, frame];
            obj.n_out = obj.n_out + 1;
            obj.k = obj.k + 1;
            if obj.n_out >= obj.BATCH_FRAMES || toc(obj.t_flush) >= obj.BATCH_S
                obj.flush();
            end
            if obj.real_time
                ahead = (obj.k - obj.k0)/obj.info.control_rate_hz - toc(obj.t_wall0);
                if ahead > 0.01
                    obj.flush();
                    pause(ahead);
                end
            end
        end
    end

    methods (Access = private)
        % ── Connection ────────────────────────────────────────────────────────────────────────────────────────

        function wait_client(obj)
            if obj.server.Connected
                if ~obj.connected                           % a new client
                    obj.connected = true;  obj.ws = [];  obj.rx = uint8([]);  obj.line = '';
                    fprintf("  bench emulator: client %s:%d connected at t = %.3f s\n", ...
                            obj.server.ClientAddress, obj.server.ClientPort, obj.k/obj.info.control_rate_hz);
                    obj.restart_clock();
                end
                return
            end
            if obj.connected
                fprintf("  bench emulator: client gone at t = %.3f s; waiting (the simulation is paused)\n", ...
                        obj.k/obj.info.control_rate_hz);
            else
                fprintf("  bench emulator ready: ws://127.0.0.1:%d (bench.html) or socket://127.0.0.1:%d " + ...
                        "(serial_telemetry.py); Ctrl+C stops\n", obj.Port, obj.Port);
            end
            obj.connected = false;
            obj.out = uint8([]);  obj.n_out = 0;
            while ~obj.server.Connected
                pause(0.05);
            end
            obj.wait_client();
        end

        function restart_clock(obj)
            obj.t_wall0 = tic;  obj.k0 = obj.k;
        end

        function poll(obj)
            n = obj.server.NumBytesAvailable;
            if n == 0
                return
            end
            data = uint8(read(obj.server, n, "uint8"));
            if isempty(obj.ws)                              % the first bytes decide: an HTTP upgrade or raw text
                obj.rx = [obj.rx, data];
                if numel(obj.rx) < 4
                    return
                end
                if isequal(char(obj.rx(1:4)), 'GET ')
                    if ~contains(char(obj.rx), sprintf('\r\n\r\n'))
                        return
                    end
                    obj.handshake(char(obj.rx));
                    obj.rx = uint8([]);
                    return
                end
                obj.ws = false;
                data = obj.rx;  obj.rx = uint8([]);
            end
            if obj.ws
                obj.rx = [obj.rx, data];
                data = obj.ws_receive();
            end
            obj.text_in(data);
        end

        function handshake(obj, req)
            key = regexp(req, 'Sec-WebSocket-Key:\s*(\S+)', 'tokens', 'ignorecase');   % the last: a client gone
            if ~isempty(key), key = key{end}; end                                          % before may have left one
            if isempty(key)
                write(obj.server, uint8(sprintf('HTTP/1.1 400 Bad Request\r\n\r\n')));
                return
            end
            md = java.security.MessageDigest.getInstance('SHA-1');
            h = typecast(int8(md.digest(uint8([key{1}, obj.WS_GUID]))), 'uint8');
            accept = matlab.net.base64encode(h(:)');
            write(obj.server, uint8(sprintf(['HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n' ...
                                             'Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n'], accept)));
            obj.ws = true;
        end

        function data = ws_receive(obj)
        %WS_RECEIVE The payloads of the complete WebSocket messages in obj.rx (client frames are masked).
            data = uint8([]);
            b = obj.rx;
            while numel(b) >= 2
                op = bitand(b(1), 15);
                len = double(bitand(b(2), 127));
                off = 2;
                if len == 126
                    if numel(b) < 4, break, end
                    len = double(b(3))*256 + double(b(4));  off = 4;
                elseif len == 127
                    if numel(b) < 10, break, end
                    len = sum(double(b(3:10)).*256.^(7:-1:0));  off = 10;
                end
                masked = bitand(b(2), 128) ~= 0;
                n_head = off + 4*masked;
                if numel(b) < n_head + len, break, end
                payload = b(n_head + 1:n_head + len);
                if masked
                    m = b(off + 1:off + 4);
                    payload = bitxor(payload, m(mod(0:len - 1, 4) + 1));
                end
                b = b(n_head + len + 1:end);
                switch op
                    case {0, 1, 2}                          % continuation, text, binary
                        data = [data, payload]; %#ok<AGROW>
                    case 8                                  % close: answer it, the client goes
                        write(obj.server, uint8([136, 0]));
                    case 9                                  % ping -> pong
                        write(obj.server, BenchLink.ws_frame(payload, 10));
                end
            end
            obj.rx = b;
        end

        function send(obj, bytes)
            if isempty(bytes) || ~obj.server.Connected
                return
            end
            if isequal(obj.ws, true)
                bytes = BenchLink.ws_frame(bytes, 2);
            end
            try
                write(obj.server, bytes);
            catch
                % client gone: wait_client notices at the next period
            end
        end

        function flush(obj)
            obj.send(obj.out);
            obj.out = uint8([]);  obj.n_out = 0;  obj.t_flush = tic;
        end

        function say(obj, fmt, varargin)
        %SAY One text line to the client, after the frames already queued (the order of the board's UART).
            obj.out = [obj.out, unicode2native(sprintf([fmt '\n'], varargin{:}), 'UTF-8')];   % as the board: UTF-8
            obj.flush();
        end

        function log(obj, level, tag, fmt, varargin)
            obj.say(['%s (%d) %s: ' fmt], level, round(obj.k*1000/obj.info.control_rate_hz), tag, varargin{:});
        end

        % ── Commands (Firmware/main/console.c) ───────────────────────────────────────────────────────────────

        function text_in(obj, data)
            for ch = char(data)
                if ch == 13 || ch == 10
                    if ~isempty(obj.line)
                        l = strtrim(obj.line);  obj.line = '';
                        if ~isempty(l)
                            obj.command(l);
                        end
                    end
                elseif ch == 8 || ch == 127
                    obj.line = obj.line(1:end - 1);
                elseif numel(obj.line) < 127
                    obj.line(end + 1) = ch;
                else
                    obj.log('W', 'UART_TASK', 'Line buffer overflow, resetting');
                    obj.line = '';
                end
            end
        end

        function command(obj, l)
            c = upper(l(1));
            arg = strtrim(l(2:end));
            if strcmpi(l, 'INFO')
                lines = obj.fw('telem');
                obj.say('%s', strjoin(lines', newline));
            elseif c == 'B'                                 % the UART's baud (uart_task.c): no baud here
                baud = sscanf(arg, '%lu', 1);
                if isempty(baud) || baud < 9600 || baud > 5000000
                    obj.say('CMD_ERR: B <baud>, 9600..5000000');
                else
                    obj.say('CMD_OK: baud=%lu', baud);
                end
            elseif c == 'G'
                m = obj.parse_uint(arg);
                if isempty(m) || m > obj.valid
                    obj.say('CMD_ERR: G <mask>, mask 0..0x%x', obj.valid);
                else
                    obj.ok(5, 0, m);
                    obj.mask = bitor(m, obj.always);
                end
            elseif c == 'M' && ~isempty(arg)
                modes = ["open", "cascade", "ipi", "idapbc"];  vals = [0, 1, 2, 2];
                hit = find(arrayfun(@(s) strncmpi(arg, s, strlength(s)), modes), 1);
                if isempty(hit)
                    obj.say('CMD_ERR: Unknown mode. Use open|cascade|ipi|idapbc');
                else
                    obj.ok(1, 0, vals(hit));
                    obj.mode = vals(hit);
                end
            elseif c == 'O'
                val = find(strcmpi(arg, ["none", "kf", "mkf"])) - 1;
                if isempty(val)
                    obj.say('CMD_ERR: Unknown observer. Use none|kf|mkf');
                else
                    obj.ok(6, 0, val);
                    obj.observer = val;
                end
            elseif c == 'V' && ~isempty(arg) && ~isempty(obj.number(arg))
                obj.Vout_ref = obj.number(arg);  obj.ok(2, 0, obj.Vout_ref);
            elseif c == 'I' && ~isempty(arg) && ~isempty(obj.number(arg))
                obj.IL_ref = obj.number(arg);  obj.ok(3, 0, obj.IL_ref);
            elseif c == 'V' || c == 'I'
                obj.say('CMD_ERR: Invalid float for %c command', c);
            elseif c == 'D' && ~isempty(arg)
                v = sscanf(arg, '%f').';
                v = v(1:min(3, end));
                d = min(max(v/1000, obj.info.duty_min), obj.info.duty_max);   % permille -> fraction, clamped
                if isscalar(d)
                    obj.d_cmd(:) = d;  obj.ok(4, 255, d);
                elseif numel(d) == 3
                    for i = 1:3
                        obj.d_cmd(i) = d(i);  obj.ok(4, i - 1, d(i));
                    end
                else
                    obj.say('CMD_ERR: D requires 1 or 3 values');
                end
            elseif l(1) == '?'
                obj.say(['Commands: M open|cascade|ipi|idapbc, O none|kf|mkf, V <f>, I <f>, D <permille> | D <u> <v> <w>, ' ...
                         'G <mask>, B <baud> (UART only), INFO; emulator: F <t> <command>, F go, F stop']);
            elseif c == 'F'
                obj.profile_command(arg);
            else
                obj.log('W', 'CONSOLE', 'CMD_ERR: Use M|O|V|I|D|G|B|INFO — type ? for help');
            end
        end

        function ok(obj, id, idx, val)
            obj.log('I', 'CONSOLE', 'CMD_OK: id=0x%02X idx=%u val=%.4f', id, idx, val);
        end

        % ── Profiles on simulated time (emulator only) ───────────────────────────────────────────────────────

        function profile_command(obj, arg)
            if strcmpi(arg, 'go')
                if isempty(obj.prof_t)
                    obj.say('CMD_ERR: F: no profile points (F <t> <command> first)');
                    return
                end
                obj.prof_i = 1;  obj.prof_k0 = obj.k;
                obj.log('I', 'EMULATOR', '[PROFILE] %d points, %g s of simulated time', numel(obj.prof_t), obj.prof_t(end));
            elseif strcmpi(arg, 'stop')
                if obj.prof_i > 0
                    obj.log('I', 'EMULATOR', '[PROFILE STOPPED]');
                end
                obj.prof_i = 0;  obj.prof_t = [];  obj.prof_cmd = strings(0);
            else
                tok = regexp(arg, '^(\S+)\s+(.+)$', 'tokens', 'once');
                t = [];
                if ~isempty(tok), t = str2double(tok{1}); end
                if isempty(t) || ~isfinite(t) || t < 0 || (~isempty(obj.prof_t) && t < obj.prof_t(end))
                    obj.say('CMD_ERR: F <t> <command> (t increasing, >= 0) | F go | F stop');
                    return
                end
                if obj.prof_i > 0                           % a new profile replaces the one running
                    obj.prof_i = 0;  obj.prof_t = [];  obj.prof_cmd = strings(0);
                end
                obj.prof_t(end + 1) = t;  obj.prof_cmd(end + 1) = string(tok{2});
            end
        end

        function run_profile(obj)
            if obj.prof_i == 0
                return
            end
            t = (obj.k - obj.prof_k0)/obj.info.control_rate_hz;
            while obj.prof_i <= numel(obj.prof_t) && obj.prof_t(obj.prof_i) <= t + 1e-9
                obj.command(char(obj.prof_cmd(obj.prof_i)));
                obj.prof_i = obj.prof_i + 1;
            end
            if obj.prof_i > numel(obj.prof_t)
                obj.log('I', 'EMULATOR', '[PROFILE DONE]');
                obj.prof_i = 0;  obj.prof_t = [];  obj.prof_cmd = strings(0);
            end
        end
    end

    methods (Static, Access = private)
        function f = ws_frame(payload, opcode)
            n = numel(payload);
            if n < 126
                head = uint8([128 + opcode, n]);
            elseif n < 65536
                head = uint8([128 + opcode, 126, floor(n/256), mod(n, 256)]);
            else
                head = uint8([128 + opcode, 127, mod(floor(n./256.^(7:-1:0)), 256)]);
            end
            f = [head, uint8(payload(:)')];
        end

        function v = parse_uint(s)
        %PARSE_UINT strtoul(s, 0): decimal, 0x hexadecimal or 0 octal; [] if not a number.
            s = strtrim(s);
            if startsWith(s, ["0x", "0X"])
                v = hex2dec(regexp(s(3:end), '^[0-9a-fA-F]+', 'match', 'once'));
            elseif startsWith(s, "0") && numel(s) > 1
                v = base2dec(regexp(s(2:end), '^[0-7]+', 'match', 'once'), 8);
            else
                v = str2double(regexp(s, '^\d+', 'match', 'once'));
                if isnan(v), v = []; end
            end
        end

        function v = number(s)
        %NUMBER strtof: the leading number of s, [] if none.
            v = sscanf(s, '%f', 1);
        end
    end
end
