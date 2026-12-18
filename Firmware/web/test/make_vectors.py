"""
Test vectors for the page's decoder (bench.js, part 1) against Firmware/python/telemetry_frame.py.
Writes vectors.js: a random layout (INFO text), a byte stream (frames, text lines, a bad CRC, an unknown mask, stray
magic bytes, seq gaps) cut into random chunks, and what telemetry_frame.py decodes from it chunk by chunk.
Run: python3 make_vectors.py [seed]; then open decoder_test.html (README.md).
"""
import base64, json, os, random, struct, sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'python'))
from telemetry_frame import Layout, StreamSplitter, crc16_x25, derived, TYPES, INT_LIMITS  # noqa: E402

rng = random.Random(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
scales = ['1', '0.005', '0.01', '0.0001', '0.02', '0.125', '0.5', '1e-05']

# Layout: group 0 as the firmware's (state, timings), group 1 duties, then random groups
groups = [['state', [('state', 'u16', '1'), ('t_exec_us', 'u16', '1'), ('t_period_us', 'u16', '1')]],
          ['duty', [(f'd_{s}_{p}', 'u16', '0.02') for s in ('bot', 'top') for p in 'UVW']]]
for g in range(2, 12):
    groups.append([f'g{g}', [(f'c{g}_{k}', rng.choice(list(TYPES)), rng.choice(scales)) for k in range(rng.randint(1, 8))]])
info = ['TINFO,ver=2,ctrl_hz=1000,pwm_hz=20000,period_ticks=50,duty_min=0.0000,duty_max=0.9000,always=0x3,vctrl=0']
info += [f'TGROUP,{g},{n},' + ','.join(':'.join(c) for c in cols) for g, (n, cols) in enumerate(groups)] + ['TINFO_END']

ref = Layout()
for line in info:
    ref.feed_line(line)


def raw_value(typ, name):
    if name == 'state':
        return rng.choice([0, 1, 2, 4, 5, 6, 9, 64 + 5, 128 + 10])
    if name.startswith('d_'):
        return rng.choice([0, 1, 25, 44, 45, 50])
    if name == 't_period_us':
        return rng.choice([1000, 1099, 1101, 2000])
    if typ == 'f32':
        return struct.unpack('<f', struct.pack('<f', rng.uniform(-1e3, 1e3)))[0]
    lo, hi = INT_LIMITS[typ]
    return rng.choice([lo, hi, 0, rng.randint(lo, hi), rng.randint(lo, hi)])


def frame(seq, mask, corrupt=False):
    body = struct.pack('<2sHH', b'\xfe\xca', seq & 0xffff, mask)
    for gid in sorted(ref.groups):
        if mask >> gid & 1:
            for name, typ, _ in ref.groups[gid][1]:
                body += struct.pack('<' + TYPES[typ], raw_value(typ, name))
    crc = crc16_x25(body) ^ (0x5555 if corrupt else 0)
    return body + struct.pack('<H', crc)


# frames before the layout is known (bytes with a magic, no newline) end up in front of the TINFO line
stream = b'boot text before the layout\n\xfe\xca\x07\x00\x1f\x00\x99' + b'\n'.join(l.encode() for l in info) + b'\n'
seq = 65500  # wraps
for k in range(400):
    r = rng.random()
    if r < 0.05:
        stream += f'I (123) UART_TASK: CMD_OK: id=0x04 idx=255 val={rng.random():.4f}\n'.encode()
    elif r < 0.07:
        stream += frame(seq, 0x3 | 1 << 5, corrupt=True)
    elif r < 0.09:
        stream += b'\xfe\xca\x01\x00\x00\x80 garbage after an unknown mask\n'
    elif r < 0.10:
        stream += b'stray \xfe byte and \xfe'
    else:
        seq += rng.choice([1, 1, 1, 1, 2, 5, 0])
        stream += frame(seq, 0x3 | rng.getrandbits(10) << 2)
stream += b'tail line\n'

chunks, i = [], 0
while i < len(stream):
    n = rng.choice([1, 2, 3, 7, 50, 300, 2000])
    chunks.append(stream[i:i + n])
    i += n

layout = Layout()
sp = StreamSplitter(layout)
events, fmt = [], []
for c in chunks:
    for ev in sp.feed(c):
        if ev[0] == 'text':
            events.append(['text', ev[1]])
        else:
            _, s, mask, values, sat = ev
            events.append(['frame', s, mask, list(values.items()), sat, derived(values, layout.info)])
            fmt += [[v, f'{v:.6g}'] for v in values.values()]
fmt += [[v, f'{v:.6g}'] for v in [1e-5, 1.5e-5, 0.0001, 123456.5, 1234567.0, -0.000123456789, 99999.95, 0.5, 2.0, 1e20, -3.25e-7, 4095.125, 4095.375, 0.0000125, 1.25, 999999.5, 9999995.0, 0.5, 2.5, -2.5]]

vec = {'chunks': [base64.b64encode(c).decode() for c in chunks], 'events': events, 'crc_errors': sp.crc_errors,
       'fmt': fmt, 'all_columns': layout.all_columns(), 'crc_check': crc16_x25(b'123456789')}
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vectors.js')
with open(out, 'w') as f:
    f.write('window.VECTORS = ' + json.dumps(vec) + ';\n')
print(f'{len(chunks)} chunks, {len(stream)} bytes, {sum(e[0] == "frame" for e in events)} frames, '
      f'{sum(e[0] == "text" for e in events)} text lines, {sp.crc_errors} CRC errors -> {out}')
