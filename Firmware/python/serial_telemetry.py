import serial
import serial.tools.list_ports
import time
import csv
import threading
import os

from telemetry_frame import Layout, StreamSplitter, derived, DERIVED_COLUMNS

PORT = None  # None = auto-detect; set e.g. '/dev/ttyACM0' to force a port, or 'socket://127.0.0.1:5555' for the
#              emulated bench (Matlab/bench_emulator/run_bench_emulator.m: PWL plant, firmware controller)
BAUD = 115200  # boot / idf.py monitor baud of the communication ESP32
# Telemetry baud, set at runtime with the B command (Firmware/main/uart_task.c). 921600 works with every USB-serial
# bridge of the ESP32-WROOM boards (CP2102 is the slowest); raise it once the board's chip is known.
BAUD_FAST = 921600
PROBE_SECONDS = 0.5  # how long to wait for the INFO answer on each port / baud
DISPLAY_PERIOD_S = 0.2  # 'Show': print at most one frame per period

# Profiles (F command): one command per point, sent at its time. The communication ESP32 forwards one command per
# SPI exchange, one exchange per control period (1 ms); 'D u v w' takes three. Closer points would queue up.
MIN_PROFILE_STEP_S = 0.005
# Firmware/bench_data (shared with the browser console Firmware/web/bench.html): profiles/ and results/bench|emulator/
BENCH_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'bench_data')
PROFILES_DIR = os.path.normpath(os.path.join(BENCH_DATA, 'profiles'))
RESULTS_DIR = os.path.normpath(os.path.join(BENCH_DATA, 'results'))

# Global state
recording = True  # every run is recorded from the connection (P pauses, R resumes)
show_prints = False
recording_lock = threading.Lock()
print_lock = threading.Lock()
running = True
profile_stop = threading.Event()
profile_thread = None
cmd_log = None  # csv.writer of <name>_commands.csv (set in main)
cmd_log_file = None
t0 = time.perf_counter()
layout = Layout()  # frame layout, from the firmware's answer to INFO
mask_now = None  # group mask of the last frame


def send_command(ser, cmd):
    """Send a command to the ESP32 via serial."""
    try:
        ser.write((cmd + '\n').encode('utf-8'))
        if cmd_log is not None:
            cmd_log.writerow([f"{time.perf_counter() - t0:.6f}", cmd])
            cmd_log_file.flush()
        print(f"[SENT] {cmd}")
    except Exception as e:
        print(f"[ERROR] Could not send command: {e}")


def show_help():
    """Display help menu."""
    print("\n" + "=" * 50)
    print("  COMMAND MENU")
    print("=" * 50)
    print("  H                    - Show this help")
    print("  R                    - Resume recording (on from the connection)")
    print("  P                    - Pause recording")
    print("  Hide                 - Stop showing ESP32 prints")
    print("  Show                 - Show ESP32 prints")
    print("  D <duty>             - Set all 3 phases to <duty> (0-1000 permille)")
    print("  D <u> <v> <w>        - Set U, V, W duty cycles individually")
    print("  M open               - Change mode to open loop")
    print("  M cascade            - Change mode to cascade (PI) control")
    print("  M idapbc             - Change mode to IDA-PBC control")
    print("  O none|kf|mkf        - Observer: measurements, model-free KF, model-based KF")
    print("  V <float>            - Set Vout reference")
    print("  I <float>            - Set IL reference")
    print("  G                    - List the telemetry groups (* = in the frames now)")
    print("  G <id> <id> ...      - Send these selectable groups (G - : only the always-sent ones)")
    print("  F                    - List the profiles (bench_data/profiles)")
    print("  F <name>             - Run a profile (duty or IL_ref, see load_profile); starts recording")
    print("  F stop               - Stop the running profile")
    print("  Q                    - Quit program")
    print("=" * 50 + "\n")


def load_profile(path):
    """
    Reads a profile CSV and returns the list of (t, command) to send.
    Header 't,d' (all phases), 't,d_u,d_v,d_w' (per phase) or 't,IL_ref'. t [s] from the
    start of the profile, increasing, at least MIN_PROFILE_STEP_S apart. d is a fraction
    (0-1) in the convention of the firmware's D command: the LOW IGBT's duty (d_bot) in Boost
    and complementary mode, the HIGH IGBT's in Buck, as the simulation's p.d0 (until
    2026-12-16 d_top in complementary mode). Each value is held until the next point.
    """
    if not os.path.isfile(path):
        path = os.path.join(PROFILES_DIR, path if path.endswith('.csv') else path + '.csv')
    with open(path, newline='') as f:
        rows = [r for r in csv.reader(f) if r and not r[0].startswith('#')]
    header = [h.strip() for h in rows[0]]
    data = [[float(x) for x in r] for r in rows[1:]]
    if header == ['t', 'IL_ref']:
        fmt = lambda v: f'I {v[0]:g}'
    elif header in (['t', 'd'], ['t', 'd_u', 'd_v', 'd_w']):
        fmt = lambda v: 'D ' + ' '.join(f'{1000 * x:.1f}' for x in v)  # fraction -> permille
    else:
        raise ValueError(f"header {header}: use t,d | t,d_u,d_v,d_w | t,IL_ref")
    t = [r[0] for r in data]
    if any(b - a < MIN_PROFILE_STEP_S - 1e-9 for a, b in zip(t, t[1:])):
        raise ValueError(f"points must be at least {MIN_PROFILE_STEP_S} s apart (one command per control period, D u v w takes three)")
    return [(r[0], fmt(r[1:])) for r in data]


def is_emulator(ser):
    """The emulated bench (PORT 'socket://...'): no baud, profiles on simulated time."""
    return str(ser.port).startswith('socket://')


def run_profile(ser, points):
    """Sends each point's command at its time (from now), one at a time. The emulator runs the profile itself on
    simulated time: every point as 'F <t> <command>', then 'F go' (it answers [PROFILE DONE])."""
    if is_emulator(ser):
        for t, cmd in points:
            send_command(ser, f'F {t!r} {cmd}')
        send_command(ser, 'F go')
        return
    start = time.perf_counter()
    for t, cmd in points:
        if profile_stop.wait(max(0.0, start + t - time.perf_counter())):
            print("[PROFILE STOPPED]")
            return
        send_command(ser, cmd)
    print("[PROFILE DONE]")


def user_input_thread(ser_container):
    """Thread to handle user keyboard input."""
    global recording, show_prints, running, profile_thread

    show_help()

    while running:
        try:
            user_input = input().strip()

            if not user_input:
                continue

            cmd_upper = user_input.upper()

            # Help
            if cmd_upper == 'H':
                show_help()
                continue

            # Quit
            if cmd_upper == 'Q':
                print("Shutting down...")
                profile_stop.set()
                running = False
                break

            # Recording control
            if cmd_upper == 'R':
                with recording_lock:
                    recording = True
                print("[RECORDING STARTED]")
                continue

            if cmd_upper == 'P':
                with recording_lock:
                    recording = False
                print("[RECORDING PAUSED]")
                continue

            # Print visibility
            if cmd_upper == 'HIDE':
                with print_lock:
                    show_prints = False
                print("[PRINTS HIDDEN]")
                continue

            if cmd_upper == 'SHOW':
                with print_lock:
                    show_prints = True
                print("[PRINTS VISIBLE]")
                continue

            ser = ser_container['ser']

            # Profiles: F (list) | F <name> | F stop
            if cmd_upper == 'F':
                names = sorted(n[:-4] for n in os.listdir(PROFILES_DIR) if n.lower().endswith('.csv'))
                print(f"[PROFILES] {PROFILES_DIR}: " + (', '.join(names) or 'none'))
                continue
            if cmd_upper.startswith('F '):
                arg = user_input[2:].strip()
                busy = profile_thread is not None and profile_thread.is_alive()
                if arg.lower() == 'stop':
                    profile_stop.set()
                    if ser and ser.is_open and is_emulator(ser):
                        send_command(ser, 'F stop')
                    continue
                if busy:
                    print("[ERROR] A profile is running. 'F stop' first.")
                    continue
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                try:
                    points = load_profile(arg)
                except (OSError, ValueError, IndexError) as e:
                    print(f"[ERROR] Profile '{arg}': {e}")
                    continue
                with recording_lock:
                    recording = True
                print(f"[PROFILE] {len(points)} points, {points[-1][0]:g} s (recording)")
                profile_stop.clear()
                profile_thread = threading.Thread(target=run_profile, args=(ser, points), daemon=True)
                profile_thread.start()
                continue

            # Telemetry groups: G | G <id> ... | G -
            if cmd_upper == 'G' or cmd_upper.startswith('G '):
                if not layout.complete:
                    print("[ERROR] Frame layout unknown (no INFO answer yet).")
                    continue
                if cmd_upper == 'G':
                    always = int(str(layout.info.get('always', '0')), 0)
                    for gid in sorted(layout.groups):
                        name, cols = layout.groups[gid]
                        on = '*' if mask_now is not None and mask_now >> gid & 1 else ' '
                        kind = 'always' if always >> gid & 1 else 'select'
                        print(f"  {on} G{gid:<2} {name:<12} {kind}  {len(cols)} values")
                    continue
                args = user_input[2:].replace(',', ' ').split()
                try:
                    ids = [] if args == ['-'] else [int(a.lstrip('Gg')) for a in args]
                except ValueError:
                    print("[ERROR] Use G <id> <id> ... (numbers from the G list) or G -")
                    continue
                if any(i not in layout.groups for i in ids):
                    print("[ERROR] Unknown group id. Type G for the list.")
                    continue
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                send_command(ser, f'G {layout.group_bits(ids)}')
                continue

            # Mode commands — forward to ESP32 (open|cascade|idapbc)
            if cmd_upper.startswith('M '):
                mode_arg = user_input[2:].strip().lower()
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                if mode_arg in ('open', 'cascade', 'idapbc'):
                    send_command(ser, f'M {mode_arg}')
                else:
                    print(f"[ERROR] Unknown mode '{mode_arg}'. Use: open, cascade, idapbc")
                continue

            # Observer commands — forward to ESP32
            if cmd_upper.startswith('O '):
                obs_arg = user_input[2:].strip().lower()
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                if obs_arg in ('none', 'kf', 'mkf'):
                    send_command(ser, f'O {obs_arg}')
                else:
                    print(f"[ERROR] Unknown observer '{obs_arg}'. Use: none, kf, mkf")
                continue

            # Duty command — forward raw to ESP32 (D <float> or D <f0> <f1> <f2>)
            if cmd_upper.startswith('D '):
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                send_command(ser, user_input)
                continue

            # Vout reference
            if cmd_upper.startswith('V '):
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                send_command(ser, user_input)
                continue

            # IL reference
            if cmd_upper.startswith('I '):
                if not ser or not ser.is_open:
                    print("[ERROR] No device connected. Command ignored.")
                    continue
                send_command(ser, user_input)
                continue

            print(f"[ERROR] Unknown command '{user_input}'. Type 'H' for help.")

        except EOFError:
            running = False
            break
        except Exception as e:
            print(f"[INPUT ERROR] {e}")

def list_candidate_ports():
    """Return likely USB serial devices (skips built-in ttyS* ports)."""
    candidates = []
    for p in serial.tools.list_ports.comports():
        dev = p.device
        if p.vid is not None or any(k in dev for k in ('ttyACM', 'ttyUSB', 'usbmodem', 'usbserial', 'COM')):
            candidates.append(dev)
    return sorted(candidates)


def request_info(ser):
    """Sends INFO and reads until the layout is complete (TINFO ... TINFO_END). Returns True on success."""
    ser.reset_input_buffer()
    ser.write(b'INFO\n')
    splitter = StreamSplitter(layout)
    end = time.time() + PROBE_SECONDS
    while time.time() < end:
        for ev in splitter.feed(ser.read(ser.in_waiting or 1)):
            if ev[0] == 'text' and ev[1] == 'TINFO_END' and layout.complete:
                return True
    return False


def connect(dev):
    """
    Opens dev and leaves the ESP32 and the port at BAUD_FAST with the frame layout read. The ESP32 may already be at
    BAUD_FAST (this script restarted without an ESP32 reset), else it is at BAUD and gets 'B <BAUD_FAST>'.
    Returns the open port or None.
    """
    try:
        if dev.startswith('socket://'):  # the emulator: INFO only (it may still be compiling the model)
            ser = serial.serial_for_url(dev, timeout=0.1)
            for _ in range(240):
                if request_info(ser):
                    return ser
            ser.close()
            return None
        ser = serial.Serial(dev, BAUD_FAST, timeout=0.1)
        if request_info(ser):
            return ser
        ser.baudrate = BAUD
        if not request_info(ser):
            ser.close()
            return None
        ser.write(f'B {BAUD_FAST}\n'.encode())
        ser.flush()
        time.sleep(0.05)  # the ESP32 answers CMD_OK at BAUD, then switches
        ser.baudrate = BAUD_FAST
        if request_info(ser):
            return ser
        print(f"[ERROR] No answer at {BAUD_FAST} baud: the USB-serial bridge may not support it. Reset the ESP32 "
              f"and lower BAUD_FAST.")
        ser.close()
    except (serial.SerialException, OSError):
        pass
    return None


def find_and_connect():
    """Connects to PORT, or to the first candidate port that answers INFO."""
    for dev in [PORT] if PORT else list_candidate_ports():
        ser = connect(dev)
        if ser is not None:
            return ser
    return None


def open_csv(path, header):
    """Opens the telemetry CSV for appending; a file with another header gets a new name (_2, _3...)."""
    base, n = path[:-4], 1
    while os.path.isfile(path) and os.path.getsize(path) > 0:
        with open(path, newline='') as f:
            if next(csv.reader(f), None) == header:
                break
        n += 1
        path = f'{base}_{n}.csv'
    new = not os.path.isfile(path) or os.path.getsize(path) == 0
    f = open(path, mode='a', newline='')
    writer = csv.writer(f)
    if new:
        writer.writerow(header)
    return f, writer, path


def main():
    global recording, show_prints, running, cmd_log, cmd_log_file, t0, mask_now

    print("=" * 50)
    stamp = time.strftime('%Y-%m-%d_%H-%M-%S')  # the run's start, as bench.html names its runs
    csv_filename = input(f"Enter CSV name (default: {stamp}): ").strip() or stamp
    if not csv_filename.endswith('.csv'):
        csv_filename += '.csv'
    kind = 'emulator' if str(PORT).startswith('socket://') else 'bench'
    print(f"Logging to: bench_data/results/{kind}/{csv_filename} (P pauses)")
    print("=" * 50 + "\n")

    ser_container = {'ser': None}

    input_thread = threading.Thread(target=user_input_thread, args=(ser_container,), daemon=True)
    input_thread.start()

    tests_dir = os.path.join(RESULTS_DIR, kind)
    os.makedirs(tests_dir, exist_ok=True)
    csv_filepath = os.path.join(tests_dir, csv_filename)
    f, writer = None, None  # opened on the first frame (the columns come from the layout)

    # Every command sent, on the telemetry's time base (t_rel_s), to align profiles with the data
    cmd_log_path = csv_filepath[:-4] + '_commands.csv'
    new_log = not os.path.isfile(cmd_log_path)
    cmd_log_file = open(cmd_log_path, mode='a', newline='')
    cmd_log = csv.writer(cmd_log_file)
    if new_log:
        cmd_log.writerow(['t_rel_s', 'command'])

    # Frame statistics. sample: seq unwrapped (control periods since the first frame)
    stats = {'frames': 0, 'gaps': 0, 'lost': 0, 'duplicates': 0, 'overruns': 0}
    last_seq, sample, last_display, unflushed = None, 0, 0.0, 0
    splitter = None

    t0 = time.perf_counter()
    print("Searching for device...")

    while running:
        # ── Connection ────────────────────────────────────────────────────────
        if ser_container['ser'] is None or not ser_container['ser'].is_open:
            ser = find_and_connect()
            if ser is None:
                time.sleep(1)
                continue
            ser_container['ser'] = ser
            splitter = StreamSplitter(layout)
            last_seq = None
            link = "(emulated bench, simulated time)" if is_emulator(ser) else f"at {ser.baudrate} baud"
            print(f"\n[CONNECTED] {ser.port} {link}, {len(layout.groups)} telemetry groups")

        # ── Read ──────────────────────────────────────────────────────────────
        try:
            ser = ser_container['ser']
            data = ser.read(ser.in_waiting or 1)
            if not data:
                continue
            for ev in splitter.feed(data):
                if ev[0] == 'text':
                    line = ev[1]
                    if 'CMD_OK' in line or 'CMD_ERR' in line or '[PROFILE' in line:
                        print(f"[ESP32] {line}")
                    elif not line.startswith(('TINFO', 'TGROUP')):
                        with print_lock:
                            if show_prints:
                                print(f"[ESP32] {line}")
                    continue

                _, seq, mask, values, sat = ev
                if last_seq is not None:
                    step = (seq - last_seq) & 0xFFFF
                    if step == 0:
                        stats['duplicates'] += 1
                        continue
                    if step > 1:
                        stats['gaps'] += 1
                        stats['lost'] += step - 1
                    sample += step
                last_seq = seq
                mask_now = mask
                stats['frames'] += 1
                flags = derived(values, layout.info)
                stats['overruns'] += flags['overrun']

                with print_lock:
                    now = time.perf_counter()
                    if show_prints and now - last_display >= DISPLAY_PERIOD_S:
                        last_display = now
                        vals_str = ' '.join(f'{k}={v:.4g}' for k, v in values.items())
                        print(f"[TELEM] seq={seq} {vals_str}" + (f" SATURATED {sat}" if sat else ""))

                with recording_lock:
                    if recording:
                        if writer is None:
                            header = ['t_rel_s', 'sample', 't_ctrl_s', 'mask'] + DERIVED_COLUMNS + layout.all_columns()
                            f, writer, path = open_csv(csv_filepath, header)
                            columns = layout.all_columns()
                            print(f"[CSV] {os.path.relpath(path, os.path.dirname(tests_dir))}")
                        t_rel = time.perf_counter() - t0
                        row = [f"{t_rel:.6f}", sample, f"{sample / layout.info['ctrl_hz']:.6f}", mask]
                        row += [flags[c] for c in DERIVED_COLUMNS]
                        row += [f"{values[c]:.6g}" if c in values else '' for c in columns]
                        writer.writerow(row)
                        unflushed += 1
                        if unflushed >= 100:
                            f.flush()
                            unflushed = 0

        except (serial.SerialException, OSError):
            print("\n[DISCONNECTED] Device lost. Waiting for reconnect...")
            if ser_container['ser']:
                ser_container['ser'].close()
            ser_container['ser'] = None
            time.sleep(1)

    # ── Cleanup ───────────────────────────────────────────────────────────────
    ser = ser_container['ser']
    if ser and ser.is_open:
        try:
            if not is_emulator(ser):
                ser.write(f'B {BAUD}\n'.encode())  # back to the boot baud (idf.py monitor, next run)
            ser.flush()
        except (serial.SerialException, OSError):
            pass
        ser.close()
    if f:
        f.close()
        print(f"\nData saved to {f.name}")
    cmd_log_file.close()
    print(f"Frames: {stats['frames']}, gaps: {stats['gaps']} ({stats['lost']} samples lost), "
          f"duplicates: {stats['duplicates']}, overruns: {stats['overruns']}, CRC errors: "
          f"{splitter.crc_errors if splitter else 0}")
    print("Program exited cleanly.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        running = False
        print("\nStopped by user.")
