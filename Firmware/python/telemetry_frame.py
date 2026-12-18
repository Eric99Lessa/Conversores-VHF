"""
Binary telemetry frames of the communication ESP32 (Firmware/main/communication.c).

Frame (little-endian): magic 0xCAFE (2) | seq uint16 (2) | mask uint16 (2) | groups in the mask, in id order | CRC16 (2).
seq is the control loop's sample counter (wraps at 65536), the mask says which groups follow. CRC16/X-25
(esp_crc16_le(0, ...)) over everything before it. Each value is an integer times a scale (or a float32).

The layout (groups, columns, types, scales) is not hard-coded here: the firmware prints it as text on the
INFO command, one TINFO line, one TGROUP line per group, then TINFO_END:
  TINFO,ver=2,ctrl_hz=1000,pwm_hz=20000,period_ticks=50,duty_min=0,duty_max=0.9,always=0x1f
  TGROUP,<id>,<name>,<column>:<type>:<scale>,...      type u8 | u16 | i16 | f32; value = raw * scale
"""
import struct

MAGIC = b'\xfe\xca'
HEADER = struct.Struct('<2sHH')
CRC = struct.Struct('<H')
TYPES = {'u8': 'B', 'u16': 'H', 'i16': 'h', 'f32': 'f'}
INT_LIMITS = {'u8': (0, 255), 'u16': (0, 65535), 'i16': (-32768, 32767)}
MAX_FRAME = 1024


def _crc_table():
    table = []
    for b in range(256):
        c = b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
        table.append(c)
    return table


_CRC_TABLE = _crc_table()


def crc16_x25(data):
    """CRC-16/X-25 (the ESP32 ROM's crc16_le with init 0): check value of b'123456789' is 0x906E."""
    crc = 0xFFFF
    for b in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc ^ 0xFFFF


def layout_tag_start(s):
    """A layout line (TINFO, TGROUP, TINFO_END) from its tag: before the layout is known, the frames ahead of the INFO
    answer are taken as text and end up in front of its first line."""
    for tag in ('TINFO_END', 'TINFO,', 'TGROUP,'):
        i = s.rfind(tag)
        if i > 0:
            return s[i:]
    return s


class Layout:
    """Groups and columns of the frame, from the firmware's TINFO / TGROUP lines."""

    def __init__(self):
        self.info = {}
        self.groups = {}  # id -> (name, [(column, type, scale)])
        self.complete = False
        self._cache = {}  # mask -> (Struct, columns, scales, saturation limits)

    def feed_line(self, line):
        """Takes one text line; returns True if it was part of the layout description."""
        parts = line.strip().split(',')
        if parts[0] == 'TINFO':
            self.info = {k: float(v) if '.' in v or v.isdigit() else v
                         for k, v in (p.split('=', 1) for p in parts[1:])}
            self.groups, self._cache, self.complete = {}, {}, False
            return True
        if parts[0] == 'TGROUP':
            cols = []
            for c in parts[3:]:
                name, typ, scale = c.split(':')
                cols.append((name, typ, float(scale)))
            self.groups[int(parts[1])] = (parts[2], cols)
            return True
        if parts[0] == 'TINFO_END':
            self.complete = bool(self.groups)
            return True
        return False

    def all_columns(self):
        """Every column of every group, in frame order (the CSV columns)."""
        return [c[0] for g in sorted(self.groups) for c in self.groups[g][1]]

    def group_bits(self, ids):
        return sum(1 << i for i in ids)

    def decoder(self, mask):
        if mask not in self._cache:
            fmt, cols, scales, limits = '<', [], [], []
            for gid in sorted(self.groups):
                if mask >> gid & 1:
                    for name, typ, scale in self.groups[gid][1]:
                        fmt += TYPES[typ]
                        cols.append(name)
                        scales.append(scale)
                        limits.append(INT_LIMITS.get(typ))
            if mask >> 16 or any(mask >> i & 1 and i not in self.groups for i in range(16)):
                return None
            self._cache[mask] = (struct.Struct(fmt), cols, scales, limits)
        return self._cache[mask]

    def frame_len(self, mask):
        d = self.decoder(mask)
        return None if d is None else HEADER.size + d[0].size + CRC.size


class StreamSplitter:
    """
    Splits the serial byte stream into frames and text lines (ESP32 logs, CMD_OK, TINFO...).
    feed(bytes) -> list of ('frame', seq, mask, {column: value}, saturated_columns) and ('text', line).
    Bytes that are not a frame with a valid CRC are taken as text.
    """

    def __init__(self, layout):
        self.layout = layout
        self.buf = bytearray()
        self.text = bytearray()
        self.crc_errors = 0

    def _text(self, data, out):
        self.text += data
        while b'\n' in self.text:
            line, _, rest = self.text.partition(b'\n')
            self.text = bytearray(rest)
            s = layout_tag_start(line.decode('utf-8', errors='replace').strip())
            if s:
                self.layout.feed_line(s)
                out.append(('text', s))

    def feed(self, data):
        out = []
        self.buf += data
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                keep = 1 if self.buf.endswith(MAGIC[:1]) else 0
                self._text(self.buf[:len(self.buf) - keep], out)
                del self.buf[:len(self.buf) - keep]
                return out
            if i:
                self._text(self.buf[:i], out)
                del self.buf[:i]
            if len(self.buf) < HEADER.size:
                return out
            _, seq, mask = HEADER.unpack_from(self.buf)
            n = self.layout.frame_len(mask) if self.layout.complete else None
            if n is None or n > MAX_FRAME:
                self._text(self.buf[:1], out)  # not a frame (or layout unknown yet): skip the magic's 1st byte
                del self.buf[:1]
                continue
            if len(self.buf) < n:
                return out
            frame = bytes(self.buf[:n])
            if CRC.unpack_from(frame, n - 2)[0] != crc16_x25(frame[:-2]):
                self.crc_errors += 1
                self._text(self.buf[:1], out)
                del self.buf[:1]
                continue
            del self.buf[:n]
            st, cols, scales, limits = self.layout.decoder(mask)
            raw = st.unpack_from(frame, HEADER.size)
            values = {c: r * s for c, r, s in zip(cols, raw, scales)}
            sat = [c for c, r, lim in zip(cols, raw, limits) if lim and r in lim and r != 0]
            out.append(('frame', seq, mask, values, sat))


def derived(values, info):
    """
    Flags worked out here instead of in the firmware (task_plan.md #33/#38): PWM mode, control mode and
    observer from the state word, overrun (loop period or execution time beyond the control period, 10 % margin) and duty_clamped (the
    switched IGBT's applied duty of any phase at the duty limits, after the MCPWM quantization).
    """
    state = int(values.get('state', 0))
    pwm_mode, ctrl_mode, observer = state & 0x3, (state >> 2) & 0xF, (state >> 6) & 0xF
    t_ctrl = 1e6 / info['ctrl_hz']
    overrun = int(values.get('t_period_us', 0) > 1.1 * t_ctrl or values.get('t_exec_us', 0) > t_ctrl)
    ticks = info['period_ticks']
    d_hi = int(info['duty_max'] * ticks) / ticks  # mcpwm_set_duty truncates
    d_lo = int(info['duty_min'] * ticks) / ticks
    side = 'd_top_' if pwm_mode == 1 else 'd_bot_'  # Buck: high IGBT; Boost, complementary: low IGBT (until 2026-12-16 d_top)
    eps = 0.5 / ticks
    d = [values[side + p] for p in 'UVW' if side + p in values]
    clamped = int(any(x >= d_hi - eps or x <= d_lo + eps for x in d))
    return {'pwm_mode': pwm_mode, 'ctrl_mode': ctrl_mode, 'observer': observer, 'overrun': overrun, 'duty_clamped': clamped}


DERIVED_COLUMNS = ['pwm_mode', 'ctrl_mode', 'observer', 'overrun', 'duty_clamped']
