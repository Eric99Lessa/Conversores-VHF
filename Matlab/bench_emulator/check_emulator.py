"""
Checks run_bench_emulator over raw TCP as serial_telemetry.py would see it (stdlib + telemetry_frame.py).
Start the emulator in MATLAB (run_bench_emulator(StopTime=...)), then:
  python3 check_emulator.py [port] [I1 I2]   (reference step [A per phase], default 5 8; a Boost cannot go below V_LV/(3 R_load))
Any converter and source (one emulator run each). Sends INFO, G, M, D, a refused command, a step I1 -> I2 with the PI and
with the feedback linearization, a profile on simulated time, one stopped midway, every telemetry group; checks the
currents against the reference, the observers (O) switched while running, the frames (CRC, seq without gaps, mask) and the answers. ~10 s simulated; prints PASS / FAIL.
"""
import os, socket, sys, time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'Firmware', 'python'))
from telemetry_frame import Layout, StreamSplitter, derived  # noqa: E402

port = int(sys.argv[1]) if len(sys.argv) > 1 else 5555
I1, I2 = (float(a) for a in sys.argv[2:4]) if len(sys.argv) > 3 else (5.0, 8.0)
s = None
for _ in range(600):  # the model compiles first (up to minutes the first time)
    try:
        s = socket.create_connection(('127.0.0.1', port), timeout=1)
        break
    except OSError:
        time.sleep(1)
assert s, 'no emulator on the port'
s.settimeout(0.2)
layout = Layout()
sp = StreamSplitter(layout)
frames, texts = [], []


def pump(sec):
    end = time.time() + sec
    while time.time() < end:
        try:
            data = s.recv(65536)
        except socket.timeout:
            continue
        if not data:
            raise SystemExit('emulator closed the link')
        for ev in sp.feed(data):
            (texts if ev[0] == 'text' else frames).append(ev)


def send(cmd):
    s.sendall((cmd + '\n').encode())


def until(pred, sec, what):
    end = time.time() + sec
    while time.time() < end:
        pump(0.2)
        if pred():
            return True
    print('FAIL', what)
    return False


results = []
def check(ok, what):
    results.append(ok)
    print('PASS' if ok else 'FAIL', what)


def wait_frames(n, what):
    n0 = len(frames)
    return until(lambda: len(frames) >= n0 + n, 300, what)


def mean(col, n=100):
    v = [fr[3][col] for fr in frames[-n:]]
    return sum(v) / len(v)


def show(label, n=100):
    """Prints the means over the last n periods; returns the three phase currents."""
    il = [mean(f'z_IL{i}', n) for i in (1, 2, 3)]
    v1 = [fr[3]['z_IL1'] for fr in frames[-n:]]
    print(f"   {label}: IL {il[0]:.2f} {il[1]:.2f} {il[2]:.2f} A (IL1 {min(v1):.2f} .. {max(v1):.2f}), "
          f"V_LV {mean('z_V_LV', n):.2f} V, V_HV {mean('z_V_HV', n):.2f} V, "
          f"duty {mean('d_bot_ctrl_U', n):.3f} / {mean('d_top_ctrl_U', n):.3f}")
    return il


def follows(il, ref, label, tol=0.5):
    check(all(abs(i - ref) < tol for i in il), f'{label}: every phase within {tol} A of {ref} A')
    v = [fr[3][f'z_IL{i}'] for fr in frames[-100:] for i in (1, 2, 3)]
    check(min(v) > ref - 3*tol and max(v) < ref + 3*tol, f'{label}: no oscillation ({min(v):.2f} .. {max(v):.2f} A)')


def wait_text(s_, what):
    return until(lambda: any(s_ in t[1] for t in texts), 300, what)


send('INFO')
check(until(lambda: layout.complete, 300, 'INFO answered'), f'INFO: {len(layout.groups)} groups')
send('G 40992')   # duty_ctrl, adc_raw, gains
send('M open')
send('D 383')
send('X')
wait_frames(400, 'open loop')
f = derived(frames[-1][3], layout.info)
d_col = 'd_top_ctrl_U' if f['pwm_mode'] == 1 else 'd_bot_ctrl_U'   # the switched IGBT
print(f"   PWM mode {f['pwm_mode']} (0 boost, 1 buck, 2 complementary)")
check(abs(mean(d_col) - 0.383) < 1e-3, f'D 383: {d_col} {mean(d_col):.4f}')
show('open loop, duty 0.383')
check(frames[-1][2] == 40992 | int(str(layout.info['always']), 0), f'mask in the frames: {hex(frames[-1][2])}')
errs = [t[1] for t in texts if 'CMD_ERR' in t[1]]
check(len(errs) == 1, f'a bad command refused: {errs[:1]}')
send('D 950')   # firmware clamps to duty_max 0.9 (the page refuses it; the board does not)
check(until(lambda: abs(frames[-1][3][d_col] - 0.9) < 1e-3, 60, 'D 950 applied'), 'D 950 clamped to 0.9')
send('D 383')

# PI with the boot observer (model-free KF), feedback linearization with the model-based one (the others oscillate: #47)
for mode, ctrl_mode, obs, label in (('cascade', 1, 'kf', 'PI'), ('ipi', 2, 'mkf', 'feedback linearization')):
    send('M open')
    send(f'O {obs}')
    send('D 200')
    wait_frames(400, 'back to open loop')
    send(f'I {I1:g}')
    send(f'M {mode}')
    wait_frames(600, label)
    f = derived(frames[-1][3], layout.info)
    check(f['ctrl_mode'] == ctrl_mode, f"M {mode}: ctrl_mode {f['ctrl_mode']}")
    follows(show(f'{label}, I {I1:g}'), I1, f'{label}, I {I1:g}')
    Kp, Ki = frames[-1][3]['Kp_i'], frames[-1][3]['Ki_i']
    check(Kp > 0 and Ki > 0 and (mode == 'cascade' or abs(Kp - 8/0.03) < 0.1), f'{label}: gains of the firmware Kp {Kp:.6g}, Ki {Ki:.6g}')
    n0 = len(frames)
    send(f'I {I2:g}')
    wait_frames(600, label)
    step = [fr[3]['z_IL1'] for fr in frames[n0:] if abs(fr[3]['IL_ref'] - I2) < 0.01]
    print(f'   {label}, step {I1:g} -> {I2:g} A: IL1 peak {max(step):.2f} A')
    follows(show(f'{label}, I {I2:g}'), I2, f'{label}, I {I2:g}')

# from one law to the other without open loop between: the gains change, the integral restarts, the current comes back
send('M cascade')
wait_frames(400, 'ipi -> cascade')
check(frames[-1][3]['Kp_i'] < 1, f"ipi -> cascade: Kp {frames[-1][3]['Kp_i']:.6g}")
follows(show('PI after the feedback linearization'), I2, 'PI after the feedback linearization')
# the observers switched with the PI running: the current stays
send('M cascade')
for k, obs in enumerate(('none', 'kf', 'mkf', 'none', 'mkf', 'kf')):
    send(f'O {obs}')
    n0 = len(frames)
    wait_frames(300, f'O {obs}')
    f = derived(frames[-1][3], layout.info)
    check(f['observer'] == ('none', 'kf', 'mkf').index(obs), f"O {obs}: observer {f['observer']}")
    if k:   # the first one also ends the feedback linearization
        v = [fr[3]['z_IL1'] for fr in frames[n0:]]
        check(min(v) > I2 - 1.5 and max(v) < I2 + 1.5, f'PI, switched to O {obs}: IL1 {min(v):.2f} .. {max(v):.2f} A')
n_err = len([1 for t in texts if 'CMD_ERR' in t[1]])
send('O foo')
wait_frames(50, 'O foo')
check(len([1 for t in texts if 'CMD_ERR' in t[1]]) == n_err + 1, 'O foo refused')
# profile on simulated time: two steps 50 ms apart
for line in ['F 0 I 6', 'F 0.05 I 7', 'F go']:
    send(line)
wait_text('[PROFILE DONE]', 'profile done')
wait_frames(20, 'frames after the profile')
first = {r: next(fr[1] for fr in frames if fr[3]['IL_ref'] == r) for r in (6.0, 7.0)}
d = (first[7.0] - first[6.0]) & 0xffff
check(49 <= d <= 51, f'profile on simulated time: I 6 -> I 7 after {d} periods (50)')
# a profile stopped midway: the last point sent stays
for line in ['F 0 I 4', 'F 0.2 I 6.5', 'F 1.5 I 9', 'F go']:
    send(line)
until(lambda: frames[-1][3]['IL_ref'] == 6.5, 300, 'second point of the profile')
send('F stop')
wait_text('[PROFILE STOPPED]', 'F stop answered')
wait_frames(1600, 'frames after F stop')
check(all(fr[3]['IL_ref'] == 6.5 for fr in frames[-1500:]), 'F stop midway: IL_ref stays at the last point sent (6.5)')
# every telemetry group
all_groups = (1 << len(layout.groups)) - 1
send(f'G {all_groups}')
wait_frames(500, 'all groups')
check(frames[-1][2] == all_groups, f'G {all_groups:#x}: {len(frames[-1][3])} columns per frame')
seqs = [fr[1] for fr in frames]
gaps = sum(((b - a) & 0xffff) != 1 for a, b in zip(seqs, seqs[1:]))
check(gaps == 0 and sp.crc_errors == 0, f'{len(frames)} frames, {gaps} seq gaps, {sp.crc_errors} CRC errors')
s.close()
print('ALL PASS' if all(results) else 'SOME FAILED')
