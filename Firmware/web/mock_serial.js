'use strict';
/*
 * Simulated communication ESP32 for bench.html?mock (demo without the board) and bench.html?mock=auto (the page's
 * headless self-test, test/README.md). Replaces navigator.serial with one port that behaves as Firmware/main/uart_task.c
 * at the link level: boots at 115200, answers INFO with the layout of communication.c, B switches the baud, G / M / D /
 * I / V answer CMD_OK, and 1 kHz telemetry frames (0xCAFE, CRC16) are sent. The "plant" is a toy (first-order currents,
 * ideal Boost voltage), only there to move the plots: not a model of the converter.
 */
(() => {
  const MODE = new URLSearchParams(location.search).get('mock');
  const BT = MODE === 'bt' || MODE === 'auto-bt'; // a Bluetooth SPP port (bluetooth.c) instead of the USB UART
  const PH = ['U', 'V', 'W'];
  const SIG = (p, t, sI, sV) => ['IL1', 'IL2', 'IL3', 'V_LV', 'V_HV', 'I_HV'].map((s, k) => `${p}${s}:${t}:${k === 3 || k === 4 ? sV : sI}`);
  const PHC = (p, t, s) => PH.map(x => `${p}${x}:${t}:${s}`);
  // telem_groups / telem_cols of communication.c (IL_OUT_NO_SENSOR: no adc_I_HV), scales as printed with %.7g
  const GROUPS = [
    ['state', ['state:u16:1', 't_exec_us:u16:1', 't_period_us:u16:1']],
    ['z', SIG('z_', 'i16', 0.005, 0.01)],
    ['x', SIG('x_', 'i16', 0.005, 0.01)],
    ['IL_ref', ['IL_ref:i16:0.005']],
    ['duty', [...PHC('d_bot_', 'u16', 0.02), ...PHC('d_top_', 'u16', 0.02)]],
    ['duty_ctrl', [...PHC('d_bot_ctrl_', 'i16', 0.0001), ...PHC('d_top_ctrl_', 'i16', 0.0001)]],
    ['d_cmd', PHC('d_cmd_', 'i16', 0.0001)],
    ['x_pred', SIG('x_pred_', 'i16', 0.005, 0.01)],
    ['x_dot', SIG('x_dot_', 'i16', 0.5, 0.5)],
    ['x_dot_model', ['x_dot_model_IL1:i16:0.5', 'x_dot_model_IL2:i16:0.5', 'x_dot_model_IL3:i16:0.5', 'x_dot_model_Vc:i16:0.5']],
    ['theta_sys', ['RL_U:i16:0.0001', 'VD_U:i16:0.0001', 'RL_V:i16:0.0001', 'VD_V:i16:0.0001', 'RL_W:i16:0.0001', 'VD_W:i16:0.0001']],
    ['theta_load', ['G_load:i16:0.0001', 'IDC_load:i16:0.005']],
    ['err_I', [...PHC('err_I_', 'i16', 0.005), ...PHC('int_err_I_', 'i16', 0.0001)]],
    ['adc_raw', ['adc_IL1:u16:0.125', 'adc_IL2:u16:0.125', 'adc_IL3:u16:0.125', 'adc_V_LV:u16:0.125', 'adc_V_HV:u16:0.125']],
    ['kf_p', [...SIG('p11_', 'f32', 1, 1), ...SIG('p12_', 'f32', 1, 1), ...SIG('p22_', 'f32', 1, 1)]],
    ['gains', ['Kp_i:f32:1', 'Ki_i:f32:1']],
  ];
  const ALWAYS = 0x1f;
  const INFO = [
    'TINFO,ver=2,ctrl_hz=1000,pwm_hz=20000,period_ticks=50,duty_min=0.0000,duty_max=0.9000,always=0x1f,vctrl=0',
    ...GROUPS.map(([n, c], g) => `TGROUP,${g},${n},${c.join(',')}`),
    'TINFO_END',
  ];
  const SIZE = { u8: 1, u16: 2, i16: 2, f32: 4 };
  const LIM = { u8: [0, 255], u16: [0, 65535], i16: [-32768, 32767] };

  class MockPort {
    constructor() {
      this.espBaud = 115200; this.openBaud = 0; this.mask = ALWAYS; this.seq = 0;
      this.ctrl = 0; this.d = [0, 0, 0]; this.ILref = 0; this.Vref = 0; this.IL = [0, 0, 0]; this.Vhv = 48; this.ms = 0;
      this.line = ''; this.out = []; this.sent = [];
    }
    getInfo() { return BT ? { bluetoothServiceClassId: '00001101-0000-1000-8000-00805f9b34fb' } : { usbVendorId: 0x10c4, usbProductId: 0xea60 }; }
    async open({ baudRate }) {
      if (this.openBaud) throw new DOMException('The port is already open.', 'InvalidStateError');
      this.openBaud = baudRate;
      this.out = [];
      let ctl;
      this.readable = new ReadableStream({ start: c => { ctl = c; }, cancel: () => { clearInterval(this.timer); } });
      this.ctl = ctl;
      this.writable = new WritableStream({ write: chunk => this.rx(chunk) });
      this.t = performance.now();
      this.timer = setInterval(() => this.tick(), 20);
    }
    async close() {
      clearInterval(this.timer);
      try { this.ctl.close(); } catch (e) { /* cancelled */ }
      this.openBaud = 0;
    }
    emit(bytes) {
      if (!BT && this.openBaud !== this.espBaud) { // wrong baud: garbage
        bytes = bytes.map(b => (b * 7 + 13) & 0xff).filter((_, i) => i % 3 === 0);
      }
      this.ctl.enqueue(new Uint8Array(bytes));
    }
    print(s) { this.emit([...new TextEncoder().encode(s + '\n')]); }
    ok(id, idx, val) { this.print(`I (${Math.round(performance.now())}) UART_TASK: CMD_OK: id=0x0${id} idx=${idx} val=${val.toFixed(4)}`); }
    rx(chunk) {
      if (!BT && this.openBaud !== this.espBaud) return; // the ESP32 sees garbage
      for (const b of chunk) {
        if (b !== 10 && b !== 13) { this.line += String.fromCharCode(b); continue; }
        const l = this.line.trim();
        this.line = '';
        if (l) { this.sent.push(l); this.command(l); }
      }
    }
    command(l) {
      const [c, ...a] = l.split(/\s+/), n = a.map(Number);
      const C = c.toUpperCase();
      if (l.toUpperCase() === 'INFO') { INFO.forEach(s => this.print(s)); return; }
      if (C === 'B' && BT) { this.print('CMD_ERR: B only on the UART (link 1)'); return; }
      if (C === 'B') { this.print(`I (0) UART_TASK: CMD_OK: baud ${n[0]}`); setTimeout(() => { this.espBaud = n[0]; }, 5); return; }
      if (C === 'G') { this.mask = (n[0] | ALWAYS) & 0xffff; this.ok(5, 0, this.mask); return; }
      if (C === 'M') {
        const m = { open: 0, cascade: 1, ipi: 2, idapbc: 2 }[(a[0] || '').toLowerCase()];
        if (m === undefined) { this.print('CMD_ERR: Unknown mode. Use open|cascade|ipi|idapbc'); return; }
        this.ctrl = m; this.ok(1, 0, m); return;
      }
      if (C === 'O') {
        const o = ['none', 'kf', 'mkf'].indexOf((a[0] || '').toLowerCase());
        if (o < 0) { this.print('CMD_ERR: Unknown observer. Use none|kf|mkf'); return; }
        this.obs = o; this.ok(6, 0, o); return;
      }
      if (C === 'I' && a.length) { this.ILref = n[0]; this.ok(3, 0, n[0]); return; }
      if (C === 'V' && a.length) { this.Vref = n[0]; this.ok(2, 0, n[0]); return; }
      if (C === 'D' && (n.length === 1 || n.length === 3)) {
        const d = n.map(x => Math.min(0.9, Math.max(0, x / 1000)));
        if (d.length === 1) { this.d = [d[0], d[0], d[0]]; this.ok(4, 255, d[0]); } else d.forEach((x, i) => { this.d[i] = x; this.ok(4, i, x); });
        return;
      }
      this.print('W (0) UART_TASK: CMD_ERR: Use M|O|V|I|D|G|B|INFO — type ? for help');
    }
    tick() {
      const now = performance.now();
      const n = Math.min(200, Math.floor(now - this.t));
      this.t += n;
      const bytes = [];
      for (let k = 0; k < n; k++) bytes.push(...this.frame());
      if (bytes.length) this.emit(bytes);
      if (Math.random() < 0.002) this.print(`I (${Math.round(now)}) CONTROL: heartbeat`);
    }
    frame() {
      // toy plant, 1 ms step
      const Vlv = 48, R = 5, tau = 0.004;
      const dEff = this.ctrl ? Math.min(0.9, Math.max(0, 1 - Vlv / Math.max(Vlv, this.Vhv))) : null;
      for (let p = 0; p < 3; p++) {
        const target = this.ctrl ? this.ILref : (Vlv * this.d[p]) / (R * Math.max(0.05, (1 - this.d[p]) ** 2)) / 3;
        this.IL[p] += (target - this.IL[p]) * (1e-3 / tau);
      }
      const Itot = this.IL.reduce((s, x) => s + x, 0);
      const dm = this.ctrl ? dEff : this.d.reduce((s, x) => s + x, 0) / 3;
      this.Vhv += ((this.ctrl ? Math.sqrt(Math.max(0, Vlv * Itot * R)) : Vlv / Math.max(0.1, 1 - dm)) - this.Vhv) * 0.05;
      this.ms++;
      const noise = s => s * (Math.random() - 0.5);
      const ripple = p => 0.3 * Math.sin(2 * Math.PI * (this.ms / 7 + p / 3));
      const z = [...this.IL.map((x, p) => x + ripple(p) + noise(0.1)), Vlv + noise(0.2), this.Vhv + noise(0.3), Itot * (1 - dm)];
      const dq = (this.ctrl ? [dm, dm, dm] : this.d).map(x => Math.round(x * 50) / 50);
      const v = {
        state: 0 | (this.ctrl << 2) | ((this.obs ?? 1) << 6), t_exec_us: 180 + Math.round(noise(40)), t_period_us: 1000 + Math.round(noise(6)),
        IL_ref: this.ILref, Kp_i: [0, 0.00293, 266.7][this.ctrl], Ki_i: [0, 6.44, 35556][this.ctrl],
      };
      ['IL1', 'IL2', 'IL3', 'V_LV', 'V_HV', 'I_HV'].forEach((s, i) => {
        v['z_' + s] = z[i]; v['x_' + s] = z[i] - noise(0.05); v['x_pred_' + s] = z[i]; v['x_dot_' + s] = noise(50);
        v['p11_' + s] = 0.01; v['p12_' + s] = 0.001; v['p22_' + s] = 0.02; v['adc_' + s] = 2048 + z[i] * 10;
      });
      PH.forEach((x, i) => {
        v['d_bot_' + x] = dq[i]; v['d_top_' + x] = 1 - dq[i]; v['d_bot_ctrl_' + x] = dq[i]; v['d_top_ctrl_' + x] = 1 - dq[i];
        v['d_cmd_' + x] = this.d[i]; v['err_I_' + x] = this.ILref - this.IL[i]; v['int_err_I_' + x] = 0;
        v['RL_' + x] = 0.05; v['VD_' + x] = 1.0;
      });
      v.G_load = 0.2; v.IDC_load = 0;
      const out = [0xfe, 0xca, this.seq & 0xff, this.seq >> 8, this.mask & 0xff, this.mask >> 8];
      this.seq = (this.seq + 1) & 0xffff;
      const dv = new DataView(new ArrayBuffer(4));
      GROUPS.forEach(([, cols], g) => {
        if (!((this.mask >> g) & 1)) return;
        for (const c of cols) {
          const [name, t, s] = c.split(':');
          let raw = (v[name] ?? 0) / +s;
          if (t === 'f32') { dv.setFloat32(0, raw, true); out.push(...new Uint8Array(dv.buffer)); continue; }
          raw = Math.round(Math.min(LIM[t][1], Math.max(LIM[t][0], raw)));
          dv.setInt32(0, raw, true);
          out.push(...new Uint8Array(dv.buffer).slice(0, SIZE[t]));
        }
      });
      const crc = window.BenchDecoder.crc16_x25(out);
      out.push(crc & 0xff, crc >> 8);
      return out;
    }
  }

  const port = new MockPort();
  Object.defineProperty(navigator, 'serial', {
    configurable: true,
    value: { requestPort: async () => port, getPorts: async () => [port] },
  });
  window.MOCK_INFO = INFO;

  // ── Self-test: bench.html?mock=auto runs a scripted session and writes a JSON report into <pre id="selftest"> ──
  if (MODE !== 'auto' && MODE !== 'auto-bt') return;
  // fake bench_data folder (File System Access API): files by path, profiles/ with two profiles
  const files = {
    'profiles/il_steps.csv': '# IL_ref steps for the self-test\nt,IL_ref\n0,5\n0.2,8\n0.4,10\n',
    'profiles/too_close.csv': 't,d\n0,0.3\n0.002,0.4\n',
  };
  const fakeDir = path => ({
    name: path.split('/').filter(Boolean).pop() || 'bench_data', kind: 'directory',
    queryPermission: async () => 'granted',
    async getDirectoryHandle(name, opt) {
      const p = path + name + '/';
      if (!opt?.create && !Object.keys(files).some(k => k.startsWith(p))) throw new DOMException('not found', 'NotFoundError');
      return fakeDir(p);
    },
    async *entries() {
      const seen = new Set();
      for (const k of Object.keys(files)) {
        if (!k.startsWith(path)) continue;
        const rest = k.slice(path.length), name = rest.split('/')[0];
        if (seen.has(name)) continue;
        seen.add(name);
        yield [name, rest.includes('/') ? fakeDir(path + name + '/') : await this.getFileHandle(name)];
      }
    },
    async getFileHandle(name, opt) {
      const k = path + name;
      if (!(k in files)) { if (!opt?.create) throw new DOMException('not found', 'NotFoundError'); files[k] = ''; }
      return {
        kind: 'file',
        getFile: async () => new Blob([files[k]]),
        createWritable: async () => {
          let pos = 0, buf = files[k];
          return { seek: async q => { pos = q; }, write: async t => { buf = buf.slice(0, pos) + t; pos = buf.length; },
            close: async () => { files[k] = buf; } };
        },
      };
    },
  });
  const errors = [];
  window.addEventListener('error', e => errors.push(String(e.message)));
  window.addEventListener('unhandledrejection', e => errors.push(String(e.reason)));
  const sleep = ms => new Promise(r => setTimeout(r, ms));
  window.addEventListener('load', async () => {
    const Bn = window.Bench, rep = { steps: [] };
    const step = s => rep.steps.push(s);
    try {
      const viaServer = new URLSearchParams(location.search).has('server'); // serve.py --data <scratch folder>
      Bn.D.root = viaServer ? Bn.serverDir('') : fakeDir('');
      Bn.D.server = viaServer;
      await Bn.dataReady(false);
      for (let i = 0; i < 40 && !document.querySelector('#profList button'); i++) await sleep(50);
      rep.profiles = [...document.querySelectorAll('#profList button')].map(b => b.textContent);
      await Bn.connect(port); // recording starts by itself: results/bench/<date_time>.csv
      step(`connected at ${Bn.S.baud}`);
      await Bn.send('G 8224'); // groups 5 and 13
      await Bn.send('M open');
      await Bn.send('D 383.0');
      await Bn.send('D 950.0'); // above the page limit 0.9: refused
      await sleep(300);
      rep.auto_recording = Bn.R.on;
      await Bn.recordPause();
      // plot pause, then a new panel and a signal ticked: the panels keep drawing (they went blank before)
      document.getElementById('btnPlotPause').click();
      document.getElementById('btnAddPanel').click();
      const last = [...document.querySelectorAll('.panel')].pop();
      const box = last.querySelector('details input[value="z_IL1"]');
      box.checked = true; box.onchange();
      await sleep(200);
      const cv = last.querySelector('canvas'), px = cv.getContext('2d').getImageData(0, 0, cv.width, cv.height).data;
      let ink = 0; for (let q = 3; q < px.length; q += 4) ink += px[q] > 0;
      rep.paused_new_panel_pixels = ink;
      document.getElementById('btnPlotPause').click();
      document.getElementById('recName').value = 'selftest';
      await Bn.recordStart();
      await sleep(500);
      await Bn.send('M cascade');
      rep.observer_buttons = [];   // each observer's button lights when the frames report it
      for (const o of ['none', 'mkf', 'kf']) {
        const btn = document.querySelector(`[data-observer=${o}]`);
        btn.click();
        await sleep(450);
        rep.observer_buttons.push(btn.classList.contains('on') && document.querySelectorAll('[data-observer].on').length === 1);
      }
      [...document.querySelectorAll('#profList button')].find(b => b.textContent === 'il_steps').click();
      await sleep(50);
      rep.profile_info = document.getElementById('profInfo').textContent;
      await Bn.profileRun();
      await sleep(1200);
      await Bn.recordPause();
      // a second recording appends to the same file (same header)
      await Bn.recordStart();
      await sleep(200);
      await Bn.recordPause();
      [...document.querySelectorAll('#profList button')].find(b => b.textContent === 'too_close').click();
      await sleep(50);
      rep.profile_error = document.getElementById('profStatus').textContent;
      rep.stats = Bn.S.stats;
      rep.crc_errors = Bn.S.splitter.crcErrors;
      rep.mask = Bn.S.maskNow;
      rep.files = Object.fromEntries(Object.entries(files).filter(([k]) => k.startsWith('results/')).map(([k, t]) => {
        const lines = t.split('\n').filter(Boolean);
        return [k, { lines: lines.length, header: lines[0], first: lines[1], last: lines[lines.length - 1],
          headers_repeated: lines.filter(l => l === lines[0]).length }];
      }));
      rep.cmdlog = [...document.querySelectorAll('#cmdLog div')].map(d => d.textContent.replace(/^[\d.]+ /, ''));
    } catch (e) {
      errors.push(`selftest: ${e.stack || e}`);
    }
    rep.bluetooth = BT;
    rep.sent = port.sent;
    rep.errors = errors;
    const pre = document.createElement('pre');
    pre.id = 'selftest';
    pre.textContent = JSON.stringify(rep, null, 1);
    document.body.appendChild(pre);
  });
})();
