'use strict';
/*
 * Bench console in the browser (Web Serial): the same link, commands and CSV as Firmware/python/serial_telemetry.py.
 * Part 1, the decoder, is a line-by-line port of Firmware/python/telemetry_frame.py (same names, same rules): keep the
 * two in step. The frame layout comes from the firmware's answer to INFO (telem_print_info, Firmware/main/communication.c).
 */

// ═══ Part 1: decoder (telemetry_frame.py) ═══════════════════════════════════════════════════════════════════════════

const MAGIC = [0xfe, 0xca];
const HEADER_SIZE = 6; // magic, seq uint16, mask uint16
const CRC_SIZE = 2;
const TYPES = { u8: [1, 'getUint8'], u16: [2, 'getUint16'], i16: [2, 'getInt16'], f32: [4, 'getFloat32'] };
const INT_LIMITS = { u8: [0, 255], u16: [0, 65535], i16: [-32768, 32767] };
const MAX_FRAME = 1024;

const CRC_TABLE = (() => {
  const t = new Uint16Array(256);
  for (let b = 0; b < 256; b++) {
    let c = b;
    for (let k = 0; k < 8; k++) c = c & 1 ? (c >>> 1) ^ 0x8408 : c >>> 1;
    t[b] = c;
  }
  return t;
})();

/** CRC-16/X-25 (the ESP32 ROM's crc16_le with init 0): check value of "123456789" is 0x906E. */
function crc16_x25(bytes, start = 0, end = bytes.length) {
  let crc = 0xffff;
  for (let i = start; i < end; i++) crc = (crc >>> 8) ^ CRC_TABLE[(crc ^ bytes[i]) & 0xff];
  return (crc ^ 0xffff) & 0xffff;
}

/** Groups and columns of the frame, from the firmware's TINFO / TGROUP lines. */
class Layout {
  constructor() {
    this.info = {};
    this.groups = new Map(); // id -> [name, [[column, type, scale]]]
    this.complete = false;
    this._cache = new Map(); // mask -> decoder
  }

  /** Takes one text line; returns true if it was part of the layout description. */
  feedLine(line) {
    const parts = line.trim().split(',');
    if (parts[0] === 'TINFO') {
      this.info = {};
      for (const p of parts.slice(1)) {
        const i = p.indexOf('=');
        const k = p.slice(0, i), v = p.slice(i + 1);
        this.info[k] = v.includes('.') || /^[0-9]+$/.test(v) ? parseFloat(v) : v;
      }
      this.groups = new Map();
      this._cache = new Map();
      this.complete = false;
      return true;
    }
    if (parts[0] === 'TGROUP') {
      const cols = parts.slice(3).map(c => {
        const [name, typ, scale] = c.split(':');
        return [name, typ, parseFloat(scale)];
      });
      this.groups.set(parseInt(parts[1], 10), [parts[2], cols]);
      return true;
    }
    if (parts[0] === 'TINFO_END') {
      this.complete = this.groups.size > 0;
      return true;
    }
    return false;
  }

  groupIds() { return [...this.groups.keys()].sort((a, b) => a - b); }

  /** Every column of every group, in frame order (the CSV columns). */
  allColumns() { return this.groupIds().flatMap(g => this.groups.get(g)[1].map(c => c[0])); }

  groupBits(ids) { return ids.reduce((m, i) => m + 2 ** i, 0); }

  alwaysMask() { return parseInt(String(this.info.always ?? '0'), String(this.info.always ?? '').startsWith('0x') ? 16 : 10) || 0; }

  decoder(mask) {
    if (!this._cache.has(mask)) {
      if (mask >= 1 << 16) return null;
      for (let i = 0; i < 16; i++) if ((mask >> i) & 1 && !this.groups.has(i)) return null;
      const cols = [];
      let size = 0;
      for (const gid of this.groupIds()) {
        if (!((mask >> gid) & 1)) continue;
        for (const [name, typ, scale] of this.groups.get(gid)[1]) {
          cols.push({ name, typ, scale, off: size, get: TYPES[typ][1], lim: INT_LIMITS[typ] });
          size += TYPES[typ][0];
        }
      }
      this._cache.set(mask, { cols, size });
    }
    return this._cache.get(mask);
  }

  frameLen(mask) {
    const d = this.decoder(mask);
    return d === null ? null : HEADER_SIZE + d.size + CRC_SIZE;
  }
}

/**
 * A layout line (TINFO, TGROUP, TINFO_END) from its tag: before the layout is known, the frames ahead of the INFO
 * answer are taken as text and end up in front of its first line (telemetry_frame.py layout_tag_start).
 */
function layoutTagStart(s) {
  for (const tag of ['TINFO_END', 'TINFO,', 'TGROUP,']) {
    const i = s.lastIndexOf(tag);
    if (i > 0) return s.slice(i);
  }
  return s;
}

/**
 * Splits the serial byte stream into frames and text lines (ESP32 logs, CMD_OK, TINFO...).
 * feed(Uint8Array) -> list of {kind:'frame', seq, mask, values:{column: value}, sat:[columns]} and {kind:'text', line}.
 * Bytes that are not a frame with a valid CRC are taken as text.
 */
class StreamSplitter {
  constructor(layout) {
    this.layout = layout;
    this.buf = new Uint8Array(0);
    this.text = [];
    this.crcErrors = 0;
    this._dec = new TextDecoder('utf-8');
  }

  _text(bytes, out) {
    for (const b of bytes) {
      if (b !== 0x0a) { this.text.push(b); continue; }
      const s = layoutTagStart(this._dec.decode(new Uint8Array(this.text)).trim());
      this.text = [];
      if (s) {
        this.layout.feedLine(s);
        out.push({ kind: 'text', line: s });
      }
    }
  }

  feed(data) {
    const out = [];
    const b = new Uint8Array(this.buf.length + data.length);
    b.set(this.buf);
    b.set(data, this.buf.length);
    let p = 0; // start of the unprocessed bytes
    for (;;) {
      let i = -1;
      for (let k = p; k + 1 < b.length; k++) if (b[k] === MAGIC[0] && b[k + 1] === MAGIC[1]) { i = k; break; }
      if (i < 0) {
        const keep = b.length > p && b[b.length - 1] === MAGIC[0] ? 1 : 0;
        this._text(b.subarray(p, b.length - keep), out);
        this.buf = b.slice(b.length - keep);
        return out;
      }
      if (i > p) { this._text(b.subarray(p, i), out); p = i; }
      if (b.length - p < HEADER_SIZE) { this.buf = b.slice(p); return out; }
      const seq = b[p + 2] | (b[p + 3] << 8);
      const mask = b[p + 4] | (b[p + 5] << 8);
      const n = this.layout.complete ? this.layout.frameLen(mask) : null;
      if (n === null || n > MAX_FRAME) { // not a frame (or layout unknown yet): skip the magic's 1st byte
        this._text(b.subarray(p, p + 1), out);
        p += 1;
        continue;
      }
      if (b.length - p < n) { this.buf = b.slice(p); return out; }
      const crc = b[p + n - 2] | (b[p + n - 1] << 8);
      if (crc !== crc16_x25(b, p, p + n - 2)) {
        this.crcErrors += 1;
        this._text(b.subarray(p, p + 1), out);
        p += 1;
        continue;
      }
      const dv = new DataView(b.buffer, b.byteOffset + p + HEADER_SIZE, n - HEADER_SIZE - CRC_SIZE);
      const values = {}, sat = [];
      for (const c of this.layout.decoder(mask).cols) {
        const raw = dv[c.get](c.off, true);
        values[c.name] = raw * c.scale;
        if (c.lim && (raw === c.lim[0] || raw === c.lim[1]) && raw !== 0) sat.push(c.name);
      }
      out.push({ kind: 'frame', seq, mask, values, sat });
      p += n;
    }
  }
}

/**
 * Flags worked out here instead of in the firmware: PWM mode, control mode and observer from the state word, overrun (loop period or
 * execution time beyond the control period, 10 % margin) and duty_clamped (the switched IGBT's applied duty of any
 * phase at the duty limits, after the MCPWM quantization).
 */
function derived(values, info) {
  const state = Math.trunc(values.state ?? 0);
  const pwm_mode = state & 0x3, ctrl_mode = (state >> 2) & 0xf, observer = (state >> 6) & 0xf;
  const t_ctrl = 1e6 / info.ctrl_hz;
  const overrun = Number((values.t_period_us ?? 0) > 1.1 * t_ctrl || (values.t_exec_us ?? 0) > t_ctrl);
  const ticks = info.period_ticks;
  const d_hi = Math.trunc(info.duty_max * ticks) / ticks; // mcpwm_set_duty truncates
  const d_lo = Math.trunc(info.duty_min * ticks) / ticks;
  const side = pwm_mode === 1 ? 'd_top_' : 'd_bot_'; // Buck: high IGBT; Boost, complementary: low IGBT
  const eps = 0.5 / ticks;
  const d = ['U', 'V', 'W'].filter(p => side + p in values).map(p => values[side + p]);
  const duty_clamped = Number(d.some(x => x >= d_hi - eps || x <= d_lo + eps));
  return { pwm_mode, ctrl_mode, observer, overrun, duty_clamped };
}

const DERIVED_COLUMNS = ['pwm_mode', 'ctrl_mode', 'observer', 'overrun', 'duty_clamped'];

/** Python's f'{v:.{p}g}' (the CSV's number format), with its round-half-even on exact ties (JS rounds them up). */
function fmtG(v, p = 6) {
  if (Number.isNaN(v)) return 'nan';
  if (!Number.isFinite(v)) return v > 0 ? 'inf' : '-inf';
  if (v === 0) return Object.is(v, -0) ? '-0' : '0';
  const s = Math.abs(v).toExponential(99); // the double's decimal expansion (exact to 100 digits)
  let exp = parseInt(s.slice(s.indexOf('e') + 1), 10);
  const digits = s[0] + s.slice(2, s.indexOf('e'));
  let d = digits.slice(0, p);
  const rest = digits.slice(p);
  const up = rest[0] > '5' || (rest[0] === '5' && (/[1-9]/.test(rest.slice(1)) || +d[p - 1] % 2 === 1));
  if (up) {
    const n = (BigInt(d) + 1n).toString();
    if (n.length > p) { exp += 1; d = n.slice(0, p); } else d = n;
  }
  const sign = v < 0 ? '-' : '';
  const strip = (i, f) => (f = f.replace(/0+$/, '')) ? `${i}.${f}` : i;
  if (exp < -4 || exp >= p) return `${sign}${strip(d[0], d.slice(1))}e${exp < 0 ? '-' : '+'}${String(Math.abs(exp)).padStart(2, '0')}`;
  if (exp >= 0) return sign + strip(d.slice(0, exp + 1), d.slice(exp + 1));
  return sign + strip('0', '0'.repeat(-exp - 1) + d);
}

const PWM_MODES = ['Boost', 'Buck', 'Bidirectional']; // PWM_MODE_* (control_config.h): low, high, complementary
const CTRL_MODES = ['open loop', 'cascade (PI)', 'FBLIN'];  // control_mode_t (control_types.h)
const OBSERVERS = ['none', 'kf', 'mkf'];  // observer_type_t (control_types.h), as the O command

// Exposed for the decoder test (test/decoder_test.html)
window.BenchDecoder = { Layout, StreamSplitter, derived, DERIVED_COLUMNS, crc16_x25, fmtG };

// ═══ Part 2: the page ═══════════════════════════════════════════════════════════════════════════════════════════════

const BAUD = 115200;       // boot baud of the communication ESP32
const BAUD_FAST = 921600;  // telemetry baud (serial_telemetry.py BAUD_FAST)
const PROBE_MS = 500;      // wait for the INFO answer (USB)
const PROBE_BT_MS = 2000;  // same over Bluetooth (pairing, link setup)
const MIN_PROFILE_STEP_S = 0.005; // one command per SPI exchange (1 ms); 'D u v w' takes three
const BUF_SECONDS = 300;   // plot history (84 columns x 1 kHz x 4 B: 100 MB when full, taken as it fills)
const COLORS = ['#0072BD', '#D95319', '#EDB120', '#7E2F8E', '#77AC30', '#4DBEEE', '#A2142F']; // MATLAB order
const REFERENCE_COLUMNS = new Set(['IL_ref']); // drawn black (references)

const $ = id => document.getElementById(id);
const t0 = performance.now();
const tRel = () => (performance.now() - t0) / 1000;

const S = {
  port: null, reader: null, readLoop: null, splitter: null, wantConnected: false, connecting: false,
  layout: new Layout(), baud: 0,
  lastSeq: null, sample: 0, maskNow: null, last: null, lastSat: [], lastFlags: null,
  stats: { frames: 0, gaps: 0, lost: 0, duplicates: 0, overruns: 0 },
  rateCount: 0, rate: 0,
  clock: null, // { sample0, wall0, marks }: first frame of this connection (updateClock)
  textWaiters: [],
};

// ── Serial ─────────────────────────────────────────────────────────────────────────────────────────────────────────

async function openAt(baud) {
  await S.port.open({ baudRate: baud, bufferSize: 1 << 16 });
  S.baud = baud;
  S.splitter = new StreamSplitter(S.layout);
  S.lastSeq = null;
  S.reader = S.port.readable.getReader();
  S.readLoop = (async () => {
    try {
      for (;;) {
        const { value, done } = await S.reader.read();
        if (done) break;
        if (value) {
          try { onBytes(value); } catch (e) { logLine(`[page] error: ${e.message}`); console.error(e); } // a page bug, not a lost link
        }
      }
    } catch (e) {
      if (S.wantConnected && !S.connecting) setTimeout(() => lost(e)); // after this loop ends (closePort awaits it)
    } finally {
      S.reader.releaseLock();
    }
  })();
}

async function closePort() {
  if (!S.port) return;
  try { if (S.reader) await S.reader.cancel(); } catch (e) { /* already gone */ }
  try { await S.readLoop; } catch (e) { /* ignore */ }
  S.reader = null;
  try { await S.port.close(); } catch (e) { /* already closed */ }
  S.baud = 0;
}

let writeChain = Promise.resolve(); // one write at a time (the writable has one writer)
function write(text) {
  const p = writeChain.then(async () => {
    const w = S.port.writable.getWriter();
    try { await w.write(new TextEncoder().encode(text + '\n')); } finally { w.releaseLock(); }
  });
  writeChain = p.catch(() => {});
  return p;
}

/** Resolves true when a text line passes test(line) within ms. */
function waitText(test, ms) {
  return new Promise(res => {
    const w = { test, res };
    S.textWaiters.push(w);
    setTimeout(() => { const i = S.textWaiters.indexOf(w); if (i >= 0) { S.textWaiters.splice(i, 1); res(false); } }, ms);
  });
}

/** Bluetooth SPP port (Firmware/main/bluetooth.c): no baud to set, the B command is UART only. */
function isBluetooth(port) { return !!(port.getInfo && port.getInfo().bluetoothServiceClassId); }

/**
 * The emulated bench (Matlab/bench_emulator/run_bench_emulator.m): the board's protocol over a WebSocket on
 * localhost, behind the SerialPort interface the page uses (open, close, readable, writable, getInfo).
 */
class SocketPort {
  constructor(url) { this.url = url; this.ws = null; this.readable = null; this.writable = null; }
  getInfo() { return { simulation: this.url }; }
  open() {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(this.url);
      ws.binaryType = 'arraybuffer';
      let opened = false;
      this.readable = new ReadableStream({
        start: c => {
          ws.onmessage = e => c.enqueue(typeof e.data === 'string' ? new TextEncoder().encode(e.data) : new Uint8Array(e.data));
          ws.onclose = () => { if (!opened) reject(new Error(`no emulator at ${this.url}`)); else try { c.error(new Error('emulator closed the link')); } catch (_) { /* cancelled */ } };
        },
        cancel: () => ws.close(),
      });
      this.writable = new WritableStream({ write: chunk => { if (ws.readyState !== 1) throw new Error('emulator link closed'); ws.send(chunk); } });
      ws.onopen = () => { opened = true; resolve(); };
      this.ws = ws;
    });
  }
  async close() { if (this.ws) this.ws.close(); this.ws = null; }
}
function isSimulation(port) { return port instanceof SocketPort; }
/** No baud to set: Bluetooth and the emulator take INFO only, and never B. */
function noBaud(port) { return isBluetooth(port) || isSimulation(port); }

async function requestInfo() {
  const got = waitText(l => l === 'TINFO_END' && S.layout.complete, noBaud(S.port) ? PROBE_BT_MS : PROBE_MS);
  await write('INFO');
  return got;
}

/** As serial_telemetry.py connect(): the ESP32 may already be at BAUD_FAST, else it is at BAUD and gets 'B BAUD_FAST'. */
async function connectSequence() {
  if (noBaud(S.port)) { // INFO only (twice: the first may come before the link is up)
    await openAt(BAUD_FAST);
    if ((await requestInfo()) || (await requestInfo())) return true;
    await closePort();
    return false;
  }
  for (let attempt = 0; attempt < 2; attempt++) { // 2nd try: reopening the port may have reset the ESP32
    await openAt(BAUD_FAST);
    if (await requestInfo()) return true;
    await closePort();
    await openAt(BAUD);
    if (!(await requestInfo())) { await closePort(); continue; }
    await write(`B ${BAUD_FAST}`);
    await new Promise(r => setTimeout(r, 50)); // the ESP32 answers CMD_OK at BAUD, then switches
    await closePort();
    await openAt(BAUD_FAST);
    if (await requestInfo()) return true;
    await closePort();
  }
  return false;
}

async function connect(port) {
  S.port = port;
  S.wantConnected = true;
  S.connecting = true;
  setStatus('busy', 'Connecting…');
  let ok = false;
  try { ok = await connectSequence(); } catch (e) { logLine(`[page] ${e.message}`); }
  S.connecting = false;
  if (!ok) {
    setStatus('off', isSimulation(port) ? `No emulator at ${port.url} (run_bench_emulator in MATLAB)` :
      isBluetooth(port) ? 'No answer to INFO over Bluetooth' : `No answer to INFO at ${BAUD_FAST} or ${BAUD} baud`);
    S.wantConnected = false;
    await closePort();
    return;
  }
  onConnected();
}

function onConnected() {
  S.clock = null; // both clocks from 0 at the next frame
  const i = S.layout.info, p = S.port.getInfo ? S.port.getInfo() : {};
  const id = isSimulation(S.port) ? ` to the simulation (${S.port.url}, simulated time)` : isBluetooth(S.port) ? ' Bluetooth' :
    p.usbVendorId ? ` ${p.usbVendorId.toString(16)}:${(p.usbProductId || 0).toString(16)}` : '';
  setStatus('on', `Connected${id}${noBaud(S.port) ? '' : ` · ${S.baud} baud`} · ${S.layout.groups.size} groups · ctrl ${i.ctrl_hz} Hz · ` +
    `PWM ${i.pwm_hz} Hz · duty ${i.duty_min}–${i.duty_max}`);
  $('btnConnect').disabled = true;
  $('btnSim').disabled = true;
  $('btnDisconnect').disabled = false;
  $('dutyLimits').textContent = `firmware clamps to ${i.duty_min}–${i.duty_max}`;
  buildGroups();
  buildBuffers();
  buildPanels();
  logLine(isSimulation(S.port) ? `[page] connected to the simulation at ${S.port.url}` : `[page] connected at ${S.baud} baud`);
  recordStart(); // every connection is recorded (Pause to stop); its own file
}

async function disconnect() {
  S.wantConnected = false;
  profileStop();
  if (S.port && S.baud && !noBaud(S.port)) {
    try { await write(`B ${BAUD}`); } catch (e) { /* port gone */ } // back to the boot baud (idf.py monitor)
  }
  await closePort();
  await recordPause();
  setStatus('off', 'Disconnected');
  $('btnConnect').disabled = !navigator.serial;
  $('btnSim').disabled = false;
  $('btnDisconnect').disabled = true;
}

async function lost(e) {
  logLine(`[page] device lost (${e.message}); waiting for reconnect…`);
  setStatus('busy', 'Device lost: reconnecting…');
  await closePort();
  profileStop(); // after closePort: no 'F stop' to a closed link
  await recordPause(); // the run ends here: the next connection records into a new file
  const info = S.port.getInfo ? S.port.getInfo() : {};
  while (S.wantConnected) {
    await new Promise(r => setTimeout(r, 1000));
    if (!S.wantConnected) return;
    if (!isSimulation(S.port)) { // the emulator: the same URL again (a new run_bench_emulator)
      // the device may come back as another SerialPort object: take the one with the same USB ids
      const ports = await navigator.serial.getPorts();
      const key = JSON.stringify(info); // USB ids or the Bluetooth service
      const same = ports.filter(p => JSON.stringify(p.getInfo()) === key);
      if (!same.length) continue;
      S.port = same.includes(S.port) ? S.port : same[0];
    }
    S.connecting = true;
    let ok = false;
    try { ok = await connectSequence(); } catch (err) { await closePort(); }
    S.connecting = false;
    if (ok) { onConnected(); return; }
  }
}

function setStatus(kind, text) {
  const s = $('status');
  s.className = `status ${kind}`;
  s.textContent = text;
}

// ── Incoming bytes ─────────────────────────────────────────────────────────────────────────────────────────────────

function onBytes(bytes) {
  for (const ev of S.splitter.feed(bytes)) {
    if (ev.kind === 'text') { onText(ev.line); continue; }
    onFrame(ev);
  }
}

function onText(line) {
  for (const w of [...S.textWaiters]) {
    if (w.test(line)) { S.textWaiters.splice(S.textWaiters.indexOf(w), 1); w.res(true); }
  }
  if (line.includes('CMD_OK') || line.includes('CMD_ERR')) cmdAnswer(line);
  if (line.includes('[PROFILE')) profileSimText(line);
  if (!line.startsWith('TINFO') && !line.startsWith('TGROUP')) logLine(line);
}

function onFrame({ seq, mask, values, sat }) {
  const st = S.stats;
  if (S.lastSeq !== null) {
    const step = (seq - S.lastSeq) & 0xffff;
    if (step === 0) { st.duplicates += 1; return; }
    if (step > 1) { st.gaps += 1; st.lost += step - 1; }
    S.sample += step;
  }
  S.lastSeq = seq;
  S.clock ??= { sample0: S.sample, wall0: performance.now(), marks: [] };
  S.maskNow = mask;
  st.frames += 1;
  S.rateCount += 1;
  const flags = derived(values, S.layout.info);
  st.overruns += flags.overrun;
  S.last = values;
  S.lastSat = sat;
  S.lastFlags = flags;
  const tCtrl = S.sample / S.layout.info.ctrl_hz;
  pushBuffers(tCtrl, values);
  if (R.on) recordRow(tCtrl, mask, flags, values);
  profileSimFrame();
}

// ── Commands ───────────────────────────────────────────────────────────────────────────────────────────────────────

const cmdHistory = []; // [t_rel_s, command]: every command sent, for <name>_commands.csv

async function send(cmd) {
  if (!S.port || !S.baud || S.connecting) { cmdLog('err', `not connected: ${cmd} not sent`); return false; }
  const err = checkLimits(cmd);
  if (err) { cmdLog('err', `${cmd}: ${err}`); return false; }
  const t = tRel();
  cmdLog('sent', `→ ${cmd}`); // before the write: the answer may come first
  try { await write(cmd); } catch (e) { cmdLog('err', `${cmd}: ${e.message}`); return false; }
  cmdHistory.push([t, cmd]);
  if (R.cmdSink) R.cmdSink.push(`${t.toFixed(6)},${csvField(cmd)}\n`);
  return true;
}

function csvField(s) { return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s; }

/** Page limits (refuse, never clamp): duty as a fraction, IL_ref, Vout_ref. Not a safety measure. */
function checkLimits(cmd) {
  const [c, ...args] = cmd.trim().split(/\s+/);
  const nums = args.map(Number);
  const up = c.toUpperCase();
  if (up === 'B') return 'the baud is set by the page';
  if (up === 'D' && nums.some(x => !(x / 1000 <= +$('limDuty').value))) return `duty above the page limit ${$('limDuty').value}`;
  if (up === 'I' && nums.some(x => !(Math.abs(x) <= +$('limIL').value))) return `|IL_ref| above the page limit ${$('limIL').value} A`;
  if (up === 'V' && nums.some(x => !(x <= +$('limV').value))) return `Vout_ref above the page limit ${$('limV').value} V`;
  return null;
}

function cmdLog(kind, text) {
  const el = $('cmdLog');
  const d = document.createElement('div');
  d.className = kind;
  d.textContent = `${tRel().toFixed(2)} ${text}`;
  el.appendChild(d);
  while (el.childNodes.length > 200) el.removeChild(el.firstChild);
  el.scrollTop = el.scrollHeight;
}

function cmdAnswer(line) {
  const m = line.match(/CMD_(OK|ERR).*/);
  cmdLog(m[1] === 'OK' ? 'ok' : 'err', `← ${m[0]}`);
}

function dutyPermille(x) { return (1000 * x).toFixed(1); } // fraction -> permille, as load_profile

function setupControls() {
  document.querySelectorAll('[data-mode]').forEach(b => b.onclick = () => send(`M ${b.dataset.mode}`));
  document.querySelectorAll('[data-observer]').forEach(b => b.onclick = () => send(`O ${b.dataset.observer}`));
  document.querySelectorAll('input[name=dutyMode]').forEach(r => r.onchange = () => {
    const all = document.querySelector('input[name=dutyMode]:checked').value === 'all';
    $('dutyAll').hidden = !all;
    $('dutyPhase').hidden = all;
  });
  $('dAll').oninput = () => { $('dAllN').value = $('dAll').value; };
  $('dAllN').oninput = () => { $('dAll').value = $('dAllN').value; };
  const sendDuty = () => {
    const all = !$('dutyAll').hidden;
    const v = all ? [+$('dAllN').value] : ['dU', 'dV', 'dW'].map(id => +$(id).value);
    if (v.some(x => !Number.isFinite(x) || x < 0 || x > 1)) { cmdLog('err', 'duty: a fraction 0-1'); return; }
    send('D ' + v.map(dutyPermille).join(' '));
  };
  $('btnDuty').onclick = sendDuty;
  for (const id of ['dAllN', 'dU', 'dV', 'dW']) $(id).onkeydown = e => { if (e.key === 'Enter') sendDuty(); };
  const num = (id, c) => () => { const v = +$(id).value; if (Number.isFinite(v)) send(`${c} ${v}`); };
  $('btnIL').onclick = num('ilRef', 'I');
  $('btnV').onclick = num('vRef', 'V');
  $('ilRef').onkeydown = e => { if (e.key === 'Enter') num('ilRef', 'I')(); };
  $('vRef').onkeydown = e => { if (e.key === 'Enter') num('vRef', 'V')(); };
  const raw = () => { const c = $('rawCmd').value.trim(); if (c) { send(c); $('rawCmd').value = ''; } };
  $('btnRaw').onclick = raw;
  $('rawCmd').onkeydown = e => { if (e.key === 'Enter') raw(); };
}

// ── Telemetry groups ───────────────────────────────────────────────────────────────────────────────────────────────

function buildGroups() {
  const L = S.layout, always = L.alwaysMask();
  const el = $('groups');
  el.innerHTML = '';
  for (const gid of L.groupIds()) {
    const [name, cols] = L.groups.get(gid);
    const isAlways = (always >> gid) & 1;
    const lab = document.createElement('label');
    lab.className = isAlways ? 'always' : '';
    lab.innerHTML = `<input type="checkbox" data-g="${gid}" ${isAlways ? 'checked disabled' : ''}> G${gid} ${name} ` +
      `<span class="note">(${cols.length})</span>`;
    el.appendChild(lab);
  }
  el.querySelectorAll('input').forEach(c => c.onchange = groupRate);
  $('btnGroups').disabled = false;
  $('btnGroups').onclick = () => send(`G ${L.groupBits(selectedGroups())}`);
  groupRate();
}

function selectedGroups() {
  const always = S.layout.alwaysMask();
  return [...$('groups').querySelectorAll('input:checked')].map(c => +c.dataset.g).filter(g => !((always >> g) & 1));
}

function groupRate() {
  const L = S.layout;
  const mask = L.groupBits(selectedGroups()) | L.alwaysMask();
  const n = L.frameLen(mask);
  const fmax = (S.baud || BAUD_FAST) / 10 / n;
  const ok = fmax >= L.info.ctrl_hz;
  $('groupRate').innerHTML = `${n} B/frame, max ${Math.floor(fmax)} frames/s` +
    (ok ? '' : ` <span class="bad">&lt; ${L.info.ctrl_hz}: frames dropped</span>`);
}

function syncGroupChecks() { // show what the frames carry now
  if (S.maskNow === null || document.activeElement?.closest?.('#groups')) return;
  const always = S.layout.alwaysMask();
  $('groups').querySelectorAll('input').forEach(c => {
    const g = +c.dataset.g;
    if (!((always >> g) & 1)) c.parentElement.style.fontWeight = (S.maskNow >> g) & 1 ? '600' : '';
  });
}

// ── Plot buffers and panels ────────────────────────────────────────────────────────────────────────────────────────

// ring buffers, one per column; total: rows pushed so far, run0: total at the start of the run ("From start")
const B = { n: 0, cap: 0, head: 0, total: 0, run0: 0, t: null, cols: new Map() };

function buildBuffers() {
  const cap = Math.ceil(BUF_SECONDS * S.layout.info.ctrl_hz);
  const keep = B.cap === cap && [...B.cols.keys()].join() === S.layout.allColumns().join();
  if (keep) return;
  Object.assign(B, { n: 0, cap, head: 0, total: 0, run0: 0, t: new Float64Array(cap), cols: new Map() });
  for (const c of S.layout.allColumns()) B.cols.set(c, new Float32Array(cap)); // only the n rows pushed are read
}

function pushBuffers(t, values) {
  if (!B.cap) return;
  if (P.paused) { P.gap = true; return; } // frozen plots: the panels still redraw (new panel, signals)
  if (P.gap || P.newRun) pushRow(t, {}); // a NaN row: no line across the paused time or from the last run
  if (P.newRun) B.run0 = B.total; // set here: a frozen or ended run stays in view until the next one has data
  P.gap = P.newRun = false;
  pushRow(t, values);
}

function pushRow(t, values) {
  const i = B.head;
  B.t[i] = t;
  for (const [c, a] of B.cols) a[i] = c in values ? values[c] : NaN;
  B.head = (i + 1) % B.cap;
  B.n = Math.min(B.n + 1, B.cap);
  B.total += 1;
}

const P = { panels: [], paused: false, gap: false, newRun: false, hover: null };

function defaultPanels() {
  const cols = S.layout.allColumns();
  const have = l => l.filter(c => cols.includes(c));
  const buck = S.last && derived(S.last, S.layout.info).pwm_mode === 1;
  const side = buck ? 'd_top_' : 'd_bot_';
  return [
    { cols: have(['z_IL1', 'z_IL2', 'z_IL3', 'IL_ref']), unit: 'A' },
    { cols: have(['z_V_LV', 'z_V_HV']), unit: 'V' },
    { cols: have([side + 'U', side + 'V', side + 'W']), unit: 'duty' },
  ];
}

function buildPanels() {
  if (!P.panels.length) P.panels = defaultPanels();
  const host = $('panels');
  host.innerHTML = '';
  P.panels.forEach((pn, k) => {
    const div = document.createElement('div');
    div.className = 'panel';
    const all = S.layout.allColumns();
    div.innerHTML = `<div class="ptools"><details><summary>Signals</summary><div>${all.map(c =>
      `<label><input type="checkbox" value="${c}" ${pn.cols.includes(c) ? 'checked' : ''}> ${c}</label>`).join('')}</div></details>
      <span class="legend"></span><span style="flex:1"></span><button class="rm" title="Remove panel">×</button></div><canvas></canvas>`;
    div.querySelectorAll('details input').forEach(c => c.onchange = () => {
      pn.cols = [...div.querySelectorAll('details input:checked')].map(x => x.value);
      legend(div, pn);
    });
    div.querySelector('.rm').onclick = () => { P.panels.splice(k, 1); buildPanels(); };
    const cv = div.querySelector('canvas');
    cv.onmousemove = e => { const r = cv.getBoundingClientRect(); P.hover = { k, x: (e.clientX - r.left) / r.width }; };
    cv.onmouseleave = () => { P.hover = null; };
    pn.div = div;
    legend(div, pn);
    host.appendChild(div);
  });
}

function colorOf(pn, c) {
  if (REFERENCE_COLUMNS.has(c)) return getComputedStyle(document.body).color; // black (references), white in dark
  const others = pn.cols.filter(x => !REFERENCE_COLUMNS.has(x));
  return COLORS[others.indexOf(c) % COLORS.length];
}

function legend(div, pn) {
  div.querySelector('.legend').innerHTML = pn.cols.map(c => `<span><i style="background:${colorOf(pn, c)}"></i>${c}</span>`).join('');
}

function niceStep(range, n) {
  const raw = range / n, p = 10 ** Math.floor(Math.log10(raw)), m = raw / p;
  return (m < 1.5 ? 1 : m < 3 ? 2 : m < 7 ? 5 : 10) * p;
}

/** Axis label of a column (Firmware/main/telemetry.c telem_cols). */
const AXIS_LABELS = [
  [/^x_dot_.*IL|^x_dot_I/, 'Current derivative [A/s]'], [/^x_dot_/, 'Voltage derivative [V/s]'],
  [/^(z_|x_|x_pred_)I|^IL_ref$|^IDC_load$/, 'Current [A]'], [/^(z_|x_|x_pred_)V/, 'Voltage [V]'],
  [/^d_/, 'Duty'], [/^err_I_/, 'Current error [A]'], [/^int_err_I_/, 'Integral of the current error'],
  [/^t_.*_us$/, 'Time [µs]'], [/^RL_/, 'Resistance [Ω]'], [/^VD_/, 'Voltage drop [V]'], [/^G_load$/, 'Conductance [S]'],
  [/^adc_/, 'ADC [counts]'], [/^p\d\d_/, 'Kalman covariance'], [/^K[pi]_i$/, 'Gain'], [/^state$/, 'State word'],
];
function yLabel(cols) {
  return [...new Set(cols.map(c => (AXIS_LABELS.find(([re]) => re.test(c)) || [0, c])[1]))].join(' / ');
}

/** The rows in view: the last seconds of the Window list, or the whole run ("From start", as far back as is kept). */
function plotView() {
  const iLast = (B.head - 1 + B.cap) % B.cap, tEnd = B.t[iLast];
  let count = 0, win;
  if ($('winSel').value === 'start') {
    count = Math.min(B.n, B.total - B.run0);
    win = Math.max(tEnd - B.t[(iLast - count + 1 + B.cap) % B.cap], 10 / S.layout.info.ctrl_hz);
  } else {
    win = +$('winSel').value;
    while (count < B.n && B.t[(iLast - count + B.cap) % B.cap] >= tEnd - win) count++;
  }
  return { count, win, tStart: tEnd - win, tEnd, first: (iLast - count + 1 + B.cap) % B.cap };
}

/**
 * Draws one panel into W x H pixels of g, from (0, 0). k: pixels per CSS pixel (text and line size); css: colours
 * { fg, grid, muted }; legend: the signals' names above the axes (PNG; the page has them in the panel's bar).
 */
function drawPanel(g, W, H, k, pn, view, css, legend, hover) {
  const { count, win, tStart, tEnd, first } = view;
  const color = c => REFERENCE_COLUMNS.has(c) ? css.fg : colorOf(pn, c);
  g.font = `${11 * k}px system-ui, sans-serif`;
  const L = 68 * k, Rm = 12 * k, Bm = 36 * k;
  let T = 8 * k;
  if (legend) { // as many rows as the names need
    g.textAlign = 'left'; g.textBaseline = 'middle';
    let x = L, y = 12 * k;
    for (const c of pn.cols) {
      const w = 24 * k + g.measureText(c).width;
      if (x > L && x + w > W - Rm) { x = L; y += 16 * k; }
      g.strokeStyle = color(c); g.lineWidth = 2.5 * k;
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + 18 * k, y); g.stroke();
      g.fillStyle = css.fg; g.fillText(c, x + 24 * k, y);
      x += w + 16 * k;
    }
    T = y + 12 * k;
  }
  const pw = W - L - Rm, ph = H - T - Bm;
  // y range over the window
  let lo = Infinity, hi = -Infinity;
  for (const c of pn.cols) {
    const a = B.cols.get(c);
    if (!a) continue;
    for (let j = 0; j < count; j++) { const v = a[(first + j) % B.cap]; if (v < lo) lo = v; if (v > hi) hi = v; }
  }
  if (!(hi >= lo)) { lo = 0; hi = 1; }
  if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
  const pad = 0.06 * (hi - lo); lo -= pad; hi += pad;
  const X = t => L + ((t - tStart) / win) * pw, Y = v => T + (1 - (v - lo) / (hi - lo)) * ph;
  g.lineWidth = k;
  g.strokeStyle = css.grid; g.fillStyle = css.muted;
  const ys = niceStep(hi - lo, Math.max(5, Math.round(ph / k / 60)));
  g.textAlign = 'right'; g.textBaseline = 'middle';
  for (let n = Math.ceil(lo / ys), v = n * ys; v <= hi; v = ++n * ys) {
    g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(L + pw, Y(v)); g.stroke();
    g.fillText(fmtG(Math.abs(v) < ys * 1e-6 ? 0 : v, 4), L - 4 * k, Y(v));
  }
  const xs = niceStep(win, 6);
  g.textAlign = 'center'; g.textBaseline = 'top';
  for (let n = Math.ceil(tStart / xs), t = n * xs; t <= tEnd; t = ++n * xs) {
    g.beginPath(); g.moveTo(X(t), T); g.lineTo(X(t), T + ph); g.stroke();
    g.fillText(fmtG(t, 6), X(t), T + ph + 4 * k);
  }
  g.strokeStyle = css.muted; g.strokeRect(L, T, pw, ph);
  // axis labels
  g.fillStyle = css.fg;
  g.fillText('Time [s]', L + pw / 2, T + ph + 19 * k);
  g.save();
  g.translate(4 * k, T + ph / 2); g.rotate(-Math.PI / 2);
  g.fillText(yLabel(pn.cols), 0, 0, H);
  g.restore();
  // traces: min/max per pixel column
  g.save(); g.beginPath(); g.rect(L, T, pw, ph); g.clip();
  g.lineWidth = 1.5 * k;
  for (const c of pn.cols) {
    const a = B.cols.get(c);
    if (!a) continue;
    g.strokeStyle = color(c);
    g.beginPath();
    let px = -1, mn = 0, mx = 0, started = false;
    const flush = () => {
      if (px < 0) return;
      if (!started) { g.moveTo(px, Y(mn)); started = true; } else g.lineTo(px, Y(mn));
      if (mx !== mn) g.lineTo(px, Y(mx));
    };
    for (let j = 0; j < count; j++) {
      const i = (first + j) % B.cap, v = a[i];
      if (Number.isNaN(v)) { flush(); px = -1; started = false; continue; }
      const x = Math.round(X(B.t[i]));
      if (x !== px) { flush(); px = x; mn = mx = v; } else { if (v < mn) mn = v; if (v > mx) mx = v; }
    }
    flush();
    g.stroke();
  }
  g.restore();
  if (hover !== null && count) { // readout at the pointer (fraction of the width)
    const t = tStart + ((hover * W - L) / pw) * win;
    let j = Math.round((t - B.t[first]) * S.layout.info.ctrl_hz);
    j = Math.max(0, Math.min(count - 1, j));
    const i = (first + j) % B.cap;
    g.strokeStyle = css.fg; g.lineWidth = k;
    g.beginPath(); g.moveTo(X(B.t[i]), T); g.lineTo(X(B.t[i]), T + ph); g.stroke();
    g.textAlign = 'left'; g.textBaseline = 'top'; g.fillStyle = css.fg;
    const lines = [`t = ${B.t[i].toFixed(3)} s`, ...pn.cols.map(c => `${c} = ${fmtG(B.cols.get(c)[i], 5)}`)];
    lines.forEach((s, n) => g.fillText(s, L + 6 * k, T + (4 + 14 * n) * k));
  }
}

function drawPanels() {
  if (!B.n) return;
  const st = getComputedStyle(document.documentElement);
  const css = { fg: st.getPropertyValue('--fg'), grid: st.getPropertyValue('--grid'), muted: st.getPropertyValue('--muted') };
  const view = plotView(), k = window.devicePixelRatio || 1;
  for (const [n, pn] of P.panels.entries()) {
    const cv = pn.div.querySelector('canvas');
    const W = Math.round(cv.clientWidth * k), H = Math.round(cv.clientHeight * k);
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const g = cv.getContext('2d');
    g.clearRect(0, 0, W, H);
    drawPanel(g, W, H, k, pn, view, css, false, P.hover && P.hover.k === n ? P.hover.x : null);
  }
}

// PNG: drawn again for the file (white background, legend), not copied from the screen
const PNG_SCALE = 2, PNG_W = 1000, PNG_H_STACK = 300, PNG_H_ALONE = 650; // CSS pixels; the files are PNG_SCALE times that
const PNG_CSS = { fg: '#000', grid: '#dfe2e8', muted: '#555' };

/** The signals of a panel for a file name: z_IL1-z_IL2-IL_ref; a long list is cut (z_IL1-...-and9more). */
function signalsName(cols) {
  let n = cols.length;
  while (n > 1 && cols.slice(0, n).join('-').length > 100) n--;
  return cols.slice(0, n).join('-') + (n < cols.length ? `-and${cols.length - n}more` : '');
}

/**
 * Saves into the run's image folder, <run>_images/ next to its CSV (the last run's once its recording ended):
 * every panel stacked (<time>_panel.png) and one, taller, per panel (<time>_<signals>.png).
 */
async function snapshot() {
  const pns = P.panels.filter(pn => pn.cols.length);
  if (!pns.length || !B.n) { cmdLog('err', 'PNG: nothing plotted'); return; }
  const view = plotView(); // one view, and every image drawn before the first wait: the same instant in all of them
  const image = (list, h) => {
    const cv = document.createElement('canvas');
    cv.width = PNG_W * PNG_SCALE; cv.height = h * PNG_SCALE * list.length;
    const g = cv.getContext('2d');
    g.fillStyle = '#fff'; g.fillRect(0, 0, cv.width, cv.height);
    for (const pn of list) {
      g.save(); drawPanel(g, cv.width, h * PNG_SCALE, PNG_SCALE, pn, view, PNG_CSS, true, null); g.restore();
      g.translate(0, h * PNG_SCALE);
    }
    return cv;
  };
  const time = runStamp().slice(11), names = ['panel'];
  for (const pn of pns) { // two panels with the same signals: _2, _3...
    const s = signalsName(pn.cols);
    let name = s;
    for (let n = 2; names.includes(name); n++) name = `${s}_${n}`;
    names.push(name);
  }
  const files = [image(pns, PNG_H_STACK), ...pns.map(pn => image([pn], PNG_H_ALONE))];
  try {
    const parent = (R.run && R.dir) || await resultsDir();
    if (!parent) { cmdLog('err', 'PNG: no bench data folder'); return; }
    const dir = await parent.getDirectoryHandle(`${R.run || runStamp()}_images`, { create: true });
    for (const [n, cv] of files.entries()) {
      const blob = await new Promise(res => cv.toBlob(res));
      const w = await (await dir.getFileHandle(`${time}_${names[n]}.png`, { create: true })).createWritable();
      await w.write(blob);
      await w.close();
    }
    cmdLog('ok', `PNG: results/${parent.name}/${dir.name}/${time}_panel.png + ${pns.length} single plots`);
  } catch (e) { cmdLog('err', `PNG: ${e.message}`); }
}


// ── Live values and link health ────────────────────────────────────────────────────────────────────────────────────

/** Simulated (the board's) time against the PC's, both from the first frame of this connection; frozen once it ends. */
function updateClock() {
  const c = S.clock;
  if (!c || !S.baud || !S.layout.complete) return;
  const now = performance.now(), sim = (S.sample - c.sample0) / S.layout.info.ctrl_hz, real = (now - c.wall0) / 1000;
  c.marks.push([now, sim]);
  while (c.marks.length > 11) c.marks.shift(); // 5 Hz: the last 2 s
  const [t0, s0] = c.marks[0], speed = now > t0 ? (sim - s0) / ((now - t0) / 1000) : 0;
  const clock = s => `${Math.floor(s / 60)}:${(s % 60).toFixed(1).padStart(4, '0')}`;
  $('clock').innerHTML = `${isSimulation(S.port) ? 'Simulated' : 'Board'} <b>${clock(sim)}</b> · Real <b>${clock(real)}</b> · ` +
    `<b>${(real > 0 ? sim / real : 0).toFixed(2)}x</b> real time (now ${speed.toFixed(2)}x)`;
}

function updateValues() {
  updateClock();
  const st = S.stats;
  S.rate = S.rateCount * 5; // called at 5 Hz
  S.rateCount = 0;
  const bad = (n, s) => n ? `<span class="bad">${s}</span>` : s;
  $('health').innerHTML = S.baud ? `${S.rate} frames/s · ${st.frames} frames · ` +
    bad(st.gaps, `${st.gaps} gaps (${st.lost} lost)`) + ' · ' + bad(st.duplicates, `${st.duplicates} dup`) + ' · ' +
    bad(S.splitter?.crcErrors, `${S.splitter?.crcErrors ?? 0} CRC`) + ' · ' + bad(st.overruns, `${st.overruns} overruns`) : '';
  if (!S.last || !S.layout.complete) return;
  const f = S.lastFlags;
  $('modeNow').textContent = CTRL_MODES[f.ctrl_mode] ?? `#${f.ctrl_mode}`;
  $('pwmNow').textContent = PWM_MODES[f.pwm_mode] ?? `#${f.pwm_mode}`;
  document.querySelectorAll('[data-mode]').forEach(b =>
    b.classList.toggle('on', ['open', 'cascade', 'ipi'].indexOf(b.dataset.mode) === f.ctrl_mode));
  document.querySelectorAll('[data-observer]').forEach(b => b.classList.toggle('on', OBSERVERS[f.observer] === b.dataset.observer));
  $('flags').innerHTML = (f.overrun ? '<span class="flag">overrun</span>' : '') +
    (f.duty_clamped ? '<span class="flag">duty clamped</span>' : '') +
    (S.lastSat.length ? `<span class="flag">saturated: ${S.lastSat.join(', ')}</span>` : '');
  const el = $('values');
  if (el.dataset.layout !== S.layout.allColumns().join()) {
    el.dataset.layout = S.layout.allColumns().join();
    el.innerHTML = S.layout.groupIds().map(g => {
      const [name, cols] = S.layout.groups.get(g);
      return `<table data-g="${g}"><caption>G${g} ${name}</caption>${cols.map(c =>
        `<tr><td>${c[0]}</td><td data-c="${c[0]}"></td></tr>`).join('')}</table>`;
    }).join('');
  }
  el.querySelectorAll('table').forEach(tb => tb.classList.toggle('stale', !((S.maskNow >> +tb.dataset.g) & 1)));
  el.querySelectorAll('td[data-c]').forEach(td => {
    const c = td.dataset.c;
    if (c in S.last) td.textContent = fmtG(S.last[c], 5);
    td.classList.toggle('sat', S.lastSat.includes(c));
  });
  syncGroupChecks();
}

// ── ESP32 log ──────────────────────────────────────────────────────────────────────────────────────────────────────

const logLines = [];
function logLine(s) {
  logLines.push(s);
  if (logLines.length > 2000) logLines.shift();
  if (!$('logShow').checked) return;
  const f = $('logFilter').value.toLowerCase();
  if (f && !s.toLowerCase().includes(f)) return;
  const el = $('log');
  const atEnd = el.scrollTop + el.clientHeight >= el.scrollHeight - 4;
  el.append(s + '\n');
  if (el.childNodes.length > 1000) el.removeChild(el.firstChild);
  if (atEnd) el.scrollTop = el.scrollHeight;
}
function relog() {
  const f = $('logFilter').value.toLowerCase();
  $('log').textContent = $('logShow').checked ? logLines.filter(s => !f || s.toLowerCase().includes(f)).slice(-1000).join('\n') + '\n' : '';
}

// ── Recording (serial_telemetry.py: same CSV header, <name>_commands.csv) ───────────────────────────────────────────

const R = { on: false, dir: null, sink: null, cmdSink: null, columns: null, run: null, rows: 0 }; // run: name of the current or last recording

// ── Bench data folder (Firmware/bench_data: profiles/, results/bench/, results/emulator/) ─────────────────────────
// The browser writes only to a folder the user picked: picked once, its handle kept in IndexedDB; the permission is
// asked again (a click: Connect, Simulation, the folder button) when the browser has dropped it.

const D = { root: null, ok: false, server: false };

/**
 * Firmware/bench_data through serve.py (the page served by it: no folder to pick), with the methods of a folder handle
 * of the File System Access API that the page uses, so the recording and the profiles take either.
 */
const apiPath = p => '/api/fs/' + p.split('/').filter(Boolean).map(encodeURIComponent).join('/');
async function apiOk(r) { if (!r.ok) throw new DOMException(await r.text(), r.status === 404 ? 'NotFoundError' : 'NotAllowedError'); return r; }
function serverDir(path = '') {
  return {
    kind: 'directory', name: path.split('/').filter(Boolean).pop() || 'bench_data',
    queryPermission: async () => 'granted', requestPermission: async () => 'granted',
    async getDirectoryHandle(name, opt) {
      const p = path + name + '/';
      await apiOk(await fetch(apiPath(p) + (opt?.create ? '?mkdir=1' : '?list=1'), { method: opt?.create ? 'PUT' : 'GET' }));
      return serverDir(p);
    },
    async *entries() {
      const r = await apiOk(await fetch(apiPath(path) + '?list=1'));
      for (const e of await r.json())
        yield [e.name, e.kind === 'directory' ? serverDir(path + e.name + '/') : serverFile(path + e.name)];
    },
    async getFileHandle(name, opt) {
      const p = path + name, r = await fetch(apiPath(p) + '?stat=1');
      if (!r.ok) {
        if (r.status !== 404 || !opt?.create) await apiOk(r);
        await apiOk(await fetch(apiPath(p) + '?offset=0', { method: 'POST', body: '' }));
      }
      return serverFile(p);
    },
  };
}
function serverFile(p) {
  const range = (a, b) => ({ text: async () => (await apiOk(await fetch(`${apiPath(p)}?start=${a}&end=${b}`))).text() });
  return {
    kind: 'file', name: p.split('/').pop(),
    getFile: async () => {
      const { size } = await (await apiOk(await fetch(apiPath(p) + '?stat=1'))).json();
      return { size, slice: range, text: () => range(0, size).text() };
    },
    // written straight to the file (no swap file): each flush is on disk
    createWritable: async () => {
      let pos = 0;
      return {
        seek: async q => { pos = q; },
        write: async data => {
          const b = data instanceof Blob ? data : new Blob([data]);
          await apiOk(await fetch(`${apiPath(p)}?offset=${pos}`, { method: 'POST', body: b }));
          pos += b.size;
        },
        close: async () => {},
      };
    },
  };
}

const SERVE_URL = 'http://127.0.0.1:8000'; // serve.py's default port

/** Opened from the disk: move to serve.py when it runs (bench_data with nothing to pick), else say how to start it. */
async function fileStart(first = true) {
  const idle = !S.wantConnected && !R.on; // never leave in the middle of a run
  try {
    if (idle && (await fetch(SERVE_URL + '/api/ping')).ok) {
      location.replace(SERVE_URL + '/bench.html' + location.search + location.hash);
      return;
    }
  } catch (e) { /* not running */ }
  if (first) {
    $('noServer').hidden = false;
    const h = await idbHandle(); // the last resort: a folder picked once
    if (h) { D.root = h; dataReady(false); } else profilesRefresh();
  }
  setTimeout(() => fileStart(false), 3000); // started later: move then
}

/** Served by serve.py? Then bench_data is the folder, nothing to pick. */
async function useServer() {
  if (!location.protocol.startsWith('http')) return false;
  try { if (!(await fetch('/api/ping')).ok) return false; } catch (e) { return false; }
  D.root = serverDir();
  D.server = true;
  $('btnFolder').hidden = true;
  await dataReady(false);
  return true;
}

function idbHandle(value) { // value given: store it; else read it
  return new Promise(resolve => {
    const rq = indexedDB.open('bench-console', 1);
    rq.onupgradeneeded = () => rq.result.createObjectStore('handles');
    rq.onerror = () => resolve(null);
    rq.onsuccess = () => {
      const tx = rq.result.transaction('handles', value ? 'readwrite' : 'readonly');
      const st = tx.objectStore('handles');
      const r = value ? st.put(value, 'bench_data') : st.get('bench_data');
      r.onsuccess = () => resolve(value ? value : r.result || null);
      r.onerror = () => resolve(null);
    };
  });
}

/** Is the folder usable? ask = in a click: ask the browser's permission again if needed. */
async function dataReady(ask) {
  if (!D.root) return false;
  const opt = { mode: 'readwrite' };
  let st = D.root.queryPermission ? await D.root.queryPermission(opt) : 'granted';
  if (st !== 'granted' && ask) { try { st = await D.root.requestPermission(opt); } catch (e) { /* no gesture */ } }
  const was = D.ok;
  D.ok = st === 'granted';
  $('dataStatus').innerHTML = D.server ? 'Bench data: <code>Firmware/bench_data/</code> (serve.py; runs in <code>results/</code>)' :
    D.ok ? `Bench data: <code>${D.root.name}/</code> (runs in <code>results/</code>)` :
    `Bench data <code>${D.root.name}/</code>: access to confirm (Connect, Simulation or the folder button)`;
  if (D.ok && !was) profilesRefresh();
  return D.ok;
}

/** Opens the folder picker (in a click): Firmware/bench_data only, remembered for the next visits. */
async function chooseFolder() {
  if (!window.showDirectoryPicker) {
    $('dataStatus').innerHTML = '<span class="bad">This browser cannot write to a folder: use Chrome or Edge.</span>';
    return false;
  }
  let dir;
  try { dir = await showDirectoryPicker({ id: 'bench-data', mode: 'readwrite' }); } catch (e) { return false; } // cancelled
  if (dir.name !== 'bench_data') { // Firmware/ is taken for its bench_data/; another folder would scatter the runs
    let sub = null;
    try { sub = await dir.getDirectoryHandle('bench_data'); } catch (e) { /* not Firmware/ */ }
    if (!sub) {
      const msg = `${dir.name}/ is not the bench data folder: pick Firmware/bench_data (or Firmware)`;
      $('dataStatus').innerHTML = `<span class="bad"></span>`;
      $('dataStatus').firstChild.textContent = msg;
      setStatus('off', msg);
      return false;
    }
    dir = sub;
  }
  D.root = dir;
  D.ok = false;
  await idbHandle(D.root);
  return dataReady(true);
}

/** The folder usable, asked for if needed (in a click: Connect, Simulation, the folder button). */
async function ensureFolder() {
  if (window.MOCK_INFO) return true; // the demo: connects without the folder (and records nothing)
  if (await dataReady(true)) return true;
  if (await chooseFolder()) return true;
  setStatus('off', 'Not connected: choose Firmware/bench_data first (every run is saved there)');
  return false;
}

/** results/bench or results/emulator, created when missing. */
async function resultsDir() {
  if (!(await dataReady(false))) return null;
  const res = await D.root.getDirectoryHandle('results', { create: true });
  return res.getDirectoryHandle(S.port && isSimulation(S.port) ? 'emulator' : 'bench', { create: true });
}

/** Default run name: the date and time of the start, 2026-12-18_14-35-02. */
function runStamp() {
  const d = new Date(), z = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${z(d.getMonth() + 1)}-${z(d.getDate())}_${z(d.getHours())}-${z(d.getMinutes())}-${z(d.getSeconds())}`;
}

/**
 * A sink appends text to one file of the results folder (File System Access API: written while recording, the file is
 * complete at Pause).
 */
class Sink {
  constructor(name) { this.name = name; this.parts = []; this.w = null; this.busy = false; }
  push(s) { this.parts.push(s); }
  async open(dir, header) {
    this.isNew = true;
    // as open_csv: a file that exists with another header gets a new name (_2, _3...)
    const base = this.name.slice(0, -4);
    for (let n = 1; ; n++) {
      const name = n === 1 ? this.name : `${base}_${n}.csv`;
      let fh = null, size = 0;
      try { fh = await dir.getFileHandle(name); } catch (e) { /* not there */ }
      if (fh) {
        const f = await fh.getFile();
        if (f.size > 0 && (await f.slice(0, 65536).text()).split(/\r?\n/)[0] !== header) continue;
        size = f.size;
      } else fh = await dir.getFileHandle(name, { create: true });
      this.isNew = size === 0;
      this.w = await fh.createWritable({ keepExistingData: true });
      await this.w.seek(size);
      this.name = name;
      return name;
    }
  }
  async flush() {
    if (!this.w || !this.parts.length || this.busy) return;
    this.busy = true;
    const text = this.parts.join('');
    this.parts = [];
    try { await this.w.write(text); } finally { this.busy = false; }
  }
  async close() {
    if (this.w) {
      while (this.busy) await new Promise(r => setTimeout(r, 10));
      await this.flush();
      await this.w.close();
      this.w = null;
      return;
    }
    this.parts = [];
  }
}

function csvHeader() { return ['t_rel_s', 'sample', 't_ctrl_s', 'mask', ...DERIVED_COLUMNS, ...S.layout.allColumns()]; }

async function recordStart() {
  if (R.on || R.starting) return;
  if (!S.layout.complete) { cmdLog('err', 'record: frame layout unknown (connect first)'); return; }
  P.newRun = true; // "From start" plots from here
  R.run = null;
  R.starting = true; // the folder calls below wait: no second start meanwhile
  try { R.dir = await resultsDir(); } catch (e) { R.dir = null; cmdLog('err', `results folder: ${e.message}`); }
  if (!R.dir) { // runs only go to the folder: never a download
    R.starting = false;
    $('recStatus').innerHTML = '<span class="bad">Not recording: no access to <code>bench_data</code> (Bench data folder…).</span>';
    cmdLog('err', 'record: no bench data folder');
    return;
  }
  let name = $('recName').value.trim() || runStamp();
  if (!name.endsWith('.csv')) name += '.csv';
  const header = csvHeader().join(',');
  R.columns = S.layout.allColumns();
  let cmdSink; // R.cmdSink once its header and the earlier commands are in (send() writes to it)
  try {
    R.sink = new Sink(name);
    name = await R.sink.open(R.dir, header);
    cmdSink = new Sink(name.slice(0, -4) + '_commands.csv');
    await cmdSink.open(R.dir, 't_rel_s,command');
  } catch (e) {
    R.starting = false; R.cmdSink = null;
    cmdLog('err', `record: ${e.message}`);
    return;
  }
  if (R.sink.isNew) R.sink.push(header + '\n');
  if (cmdSink.isNew) cmdSink.push('t_rel_s,command\n');
  // the commands sent before this recording (the script logs every command from its start)
  const done = R.cmdDone ?? 0;
  for (const [t, c] of cmdHistory.slice(done)) cmdSink.push(`${t.toFixed(6)},${csvField(c)}\n`);
  R.cmdSink = cmdSink;
  R.rows = 0;
  R.run = name.slice(0, -4);
  R.on = true;
  R.starting = false;
  R.timer = setInterval(() => {
    $('recStatus').textContent = `Recording results/${R.dir.name}/${R.sink.name}: ${R.rows} rows`;
    R.sink.flush().catch(e => cmdLog('err', `write: ${e.message}`));
    R.cmdSink.flush().catch(e => cmdLog('err', `write: ${e.message}`));
  }, 500);
  $('btnRec').classList.add('rec');
  $('btnPause').disabled = false;
  cmdLog('ok', `recording ${R.sink.name}`);
}

function recordRow(tCtrl, mask, flags, values) {
  let row = `${tRel().toFixed(6)},${S.sample},${tCtrl.toFixed(6)},${mask}`;
  for (const c of DERIVED_COLUMNS) row += ',' + flags[c];
  for (const c of R.columns) row += ',' + (c in values ? fmtG(values[c], 6) : '');
  R.sink.push(row + '\n');
  R.rows += 1;
}

async function recordPause() {
  if (!R.on) return;
  R.on = false;
  clearInterval(R.timer);
  R.cmdDone = cmdHistory.length;
  const s = R.sink, c = R.cmdSink;
  R.cmdSink = null;
  $('btnRec').classList.remove('rec');
  $('btnPause').disabled = true;
  try {
    await s.close();
    await c.close();
    $('recStatus').textContent = `${s.name}: ${R.rows} rows written to results/${R.dir.name}/`;
  } catch (e) {
    $('recStatus').textContent = `Write failed: ${e.message}`;
  }
}

// ── Profiles (serial_telemetry.py load_profile / run_profile) ───────────────────────────────────────────────────────

const F = { points: null, worker: null, name: '', sim: null }; // sim: {k0, n} while the emulator runs one

/** Reads a profile CSV: header t,d | t,d_u,d_v,d_w | t,IL_ref; returns [[t, command, values]]. */
function loadProfile(text) {
  const rows = text.split(/\r?\n/).map(l => l.split(',')).filter(r => r[0].trim() && !r[0].trim().startsWith('#'));
  const header = rows[0].map(h => h.trim());
  const data = rows.slice(1).map(r => r.map(x => { const v = Number(x); if (x.trim() === '' || Number.isNaN(v)) throw new Error(`not a number: '${x}'`); return v; }));
  let fmt;
  if (header.join() === 't,IL_ref') fmt = v => `I ${fmtG(v[0], 6)}`;
  else if (header.join() === 't,d' || header.join() === 't,d_u,d_v,d_w') fmt = v => 'D ' + v.map(dutyPermille).join(' ');
  else throw new Error(`header ${header.join(',')}: use t,d | t,d_u,d_v,d_w | t,IL_ref`);
  const t = data.map(r => r[0]);
  for (let i = 1; i < t.length; i++)
    if (t[i] - t[i - 1] < MIN_PROFILE_STEP_S - 1e-9) throw new Error(`points must be at least ${MIN_PROFILE_STEP_S} s apart (one command per control period, D u v w takes three)`);
  const points = data.map(r => [r[0], fmt(r.slice(1)), r.slice(1)]);
  for (const [, c] of points) { const e = checkLimits(c); if (e) throw new Error(`${c}: ${e}`); }
  return { header, points };
}

function drawProfile(prof) {
  const cv = $('profPreview'), dpr = window.devicePixelRatio || 1;
  cv.width = cv.clientWidth * dpr; cv.height = cv.clientHeight * dpr;
  const g = cv.getContext('2d'), W = cv.width, H = cv.height, m = 6 * dpr;
  g.clearRect(0, 0, W, H);
  if (!prof) return;
  const pts = prof.points, tEnd = pts[pts.length - 1][0] * 1.1 || 1;
  const all = pts.flatMap(p => p[2]);
  let lo = Math.min(...all), hi = Math.max(...all);
  if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
  const X = t => m + (t / tEnd) * (W - 2 * m), Y = v => H - m - ((v - lo) / (hi - lo)) * (H - 2 * m);
  g.font = `${10 * dpr}px system-ui`; g.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--muted');
  g.fillText(`${fmtG(hi, 4)}`, m, m + 8 * dpr); g.fillText(`${fmtG(lo, 4)}`, m, H - m);
  g.textAlign = 'right'; g.fillText(`${fmtG(pts[pts.length - 1][0], 4)} s`, W - m, H - m);
  g.lineWidth = 1.5 * dpr;
  pts[0][2].forEach((_, k) => {
    g.strokeStyle = COLORS[k];
    g.beginPath();
    pts.forEach(([t, , v], i) => { if (i) g.lineTo(X(t), Y(pts[i - 1][2][k])); else g.moveTo(X(t), Y(v[k])); g.lineTo(X(t), Y(v[k])); });
    g.lineTo(X(tEnd), Y(pts[pts.length - 1][2][k]));
    g.stroke();
  });
}

// Timer in a worker: a background tab throttles the page's own timers to 1 s
const WORKER_SRC = `onmessage = e => {
  const pts = e.data, start = performance.now();
  let i = 0;
  const tick = () => {
    while (i < pts.length && performance.now() - start >= 1000 * pts[i]) postMessage(i++);
    if (i < pts.length) setTimeout(tick, Math.max(0, Math.min(50, 1000 * pts[i] - (performance.now() - start) - 1)));
    else postMessage(-1);
  };
  tick();
};`;

async function profileRun() {
  if (!F.points || F.worker || F.sim) return;
  if (!S.baud) { cmdLog('err', 'profile: not connected'); return; }
  await recordStart();
  const pts = F.points.points;
  if (isSimulation(S.port)) return profileRunSim(pts);
  F.worker = new Worker(URL.createObjectURL(new Blob([WORKER_SRC], { type: 'text/javascript' })));
  F.worker.onmessage = e => {
    const i = e.data;
    if (i < 0) { profileEnd('done'); return; }
    send(pts[i][1]);
    $('profProgress').value = (i + 1) / pts.length;
  };
  F.worker.postMessage(pts.map(p => p[0]));
  $('btnProfRun').disabled = true;
  $('btnProfStop').disabled = false;
  $('profStatus').textContent = `Running ${F.name}: ${pts.length} points, ${fmtG(pts[pts.length - 1][0], 6)} s (recording)`;
}

/** The emulator runs the profile on simulated time: every point as 'F <t> <command>', then 'F go'. */
async function profileRunSim(pts) {
  const t = tRel();
  for (const [tp, c] of pts) {
    const line = `F ${tp} ${c}`;
    await write(line);
    cmdHistory.push([t, line]);
    if (R.cmdSink) R.cmdSink.push(`${t.toFixed(6)},${csvField(line)}\n`);
  }
  F.sim = { k0: null, n: Math.max(1, pts[pts.length - 1][0] * S.layout.info.ctrl_hz) };
  await send('F go');
  $('btnProfRun').disabled = true;
  $('btnProfStop').disabled = false;
  $('profStatus').textContent = `Running ${F.name} on simulated time: ${pts.length} points, ${fmtG(pts[pts.length - 1][0], 6)} s (recording)`;
}

/** The emulator's profile lines ([PROFILE] start, [PROFILE DONE] / [PROFILE STOPPED]) and its progress. */
function profileSimText(line) {
  if (!F.sim) return;
  if (line.includes('[PROFILE]')) F.sim.k0 = S.sample;
  else if (line.includes('[PROFILE DONE]')) profileEnd('done');
  else if (line.includes('[PROFILE STOPPED]')) profileEnd('stopped');
}
function profileSimFrame() {
  if (F.sim && F.sim.k0 !== null) $('profProgress').value = Math.min(1, (S.sample - F.sim.k0) / F.sim.n);
}

function profileEnd(how) {
  if (F.sim) {
    if (how === 'stopped' && S.baud) send('F stop');
    F.sim = null;
  } else if (!F.worker) return;
  else F.worker.terminate();
  F.worker = null;
  $('btnProfRun').disabled = !F.points;
  $('btnProfStop').disabled = true;
  $('profStatus').textContent = `Profile ${how}: ${F.name}`;
  cmdLog(how === 'done' ? 'ok' : 'err', `[PROFILE ${how.toUpperCase()}]`);
}
function profileStop() { profileEnd('stopped'); }

/** The profiles of bench_data/profiles/, one button each; a click shows its preview and description. */
async function profilesRefresh() {
  const list = $('profList');
  if (!D.ok) {
    list.innerHTML = '<p class="note">Choose the bench data folder (Recording) to list <code>bench_data/profiles/</code>.</p>';
    return;
  }
  let dir;
  try { dir = await D.root.getDirectoryHandle('profiles'); } catch (e) {
    list.innerHTML = `<p class="note bad">No <code>profiles/</code> in <code>${D.root.name}/</code>.</p>`;
    return;
  }
  const files = [];
  for await (const [name, h] of dir.entries()) if (h.kind === 'file' && name.toLowerCase().endsWith('.csv')) files.push([name, h]);
  files.sort((a, b) => a[0].localeCompare(b[0]));
  list.innerHTML = files.length ? '' : '<p class="note">No .csv in <code>profiles/</code>.</p>';
  for (const [name, h] of files) {
    const b = document.createElement('button');
    b.textContent = name.slice(0, -4);
    b.title = name;
    b.onclick = () => profileSelect(name, h, b);
    if (name === F.name) b.classList.add('on');
    list.appendChild(b);
  }
}

/** Selects a profile: points (loadProfile, the page limits), preview, its # lines as the description. */
async function profileSelect(name, handle, button) {
  if (F.worker || F.sim) { cmdLog('err', 'profile: one is running (Stop first)'); return; }
  $('profList').querySelectorAll('button').forEach(b => b.classList.toggle('on', b === button));
  F.points = null;
  F.name = name;
  $('btnProfRun').disabled = true;
  $('profProgress').value = 0;
  let text = '';
  try {
    text = await (await handle.getFile()).text();
    F.points = loadProfile(text);
    const p = F.points.points;
    $('profStatus').textContent = `${name}: ${p.length} points, ${fmtG(p[p.length - 1][0], 6)} s (${F.points.header.slice(1).join(', ')})`;
    $('btnProfRun').disabled = false;
    button.classList.remove('bad');
  } catch (e) {
    $('profStatus').innerHTML = '<span class="bad"></span>';
    $('profStatus').firstChild.textContent = `Profile '${name}': ${e.message}`;
    button.classList.add('bad');
  }
  $('profInfo').textContent = text.split(/\r?\n/).filter(l => l.trim().startsWith('#')).map(l => l.trim().replace(/^#\s?/, '')).join(' ');
  drawProfile(F.points);
}

// ── Start ──────────────────────────────────────────────────────────────────────────────────────────────────────────

function init() {
  if (!navigator.serial) { $('noSerial').hidden = false; $('btnConnect').disabled = true; }
  $('btnConnect').onclick = async () => {
    if (!(await ensureFolder())) return; // first: the folder picker needs this click
    let port;
    try { port = await navigator.serial.requestPort(); } catch (e) {
      if (e.name === 'SecurityError') setStatus('off', 'Folder chosen: click Connect again to pick the port');
      return; // no port chosen
    }
    connect(port);
  };
  $('btnDisconnect').onclick = disconnect;
  setupControls();
  $('btnFolder').onclick = async () => { if (!(await dataReady(true))) await chooseFolder(); };
  $('btnRec').onclick = recordStart;
  $('btnPause').onclick = recordPause;
  $('btnProfRefresh').onclick = async () => { await dataReady(true); profilesRefresh(); };
  $('btnProfRun').onclick = profileRun;
  $('btnProfStop').onclick = profileStop;
  $('btnPlotPause').onclick = () => { P.paused = !P.paused; $('btnPlotPause').classList.toggle('on', P.paused); };
  $('btnAddPanel').onclick = () => { if (S.layout.complete) { P.panels.push({ cols: [] }); buildPanels(); } };
  $('btnSnap').onclick = snapshot;
  $('logShow').onchange = relog;
  $('logFilter').oninput = relog;
  $('btnLogClear').onclick = () => { logLines.length = 0; relog(); };
  $('btnSim').onclick = async () => {
    if (!(await ensureFolder())) return;
    connect(new SocketPort(`ws://127.0.0.1:${+$('simPort').value}`));
  };
  if (window.MOCK_INFO) profilesRefresh(); // the demo: never the real folder (its runs would land in results/bench)
  else if (location.protocol === 'file:') fileStart();
  else useServer().then(srv => {
    if (!srv) idbHandle().then(h => { if (h) { D.root = h; dataReady(false); } else profilesRefresh(); });
  });
  window.addEventListener('beforeunload', e => { if (R.on || F.worker || F.sim) { e.preventDefault(); e.returnValue = ''; } });
  setInterval(updateValues, 200);
  let idleUntil = 0; // a long window takes long to draw: at most ~1/4 of the time goes to drawing
  const frame = () => {
    const a = performance.now();
    if (a >= idleUntil) { drawPanels(); const b = performance.now(); if (b - a > 8) idleUntil = b + 3 * (b - a); }
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}

if (document.getElementById('btnConnect')) init();

// For the demo / test mode (mock_serial.js)
window.Bench = { S, R, F, P, B, D, plotView, snapshot, serverDir, send, dataReady, profilesRefresh, profileSelect, connect, SocketPort, recordStart, recordPause, loadProfile, drawProfile, profileRun, csvHeader, cmdHistory };
