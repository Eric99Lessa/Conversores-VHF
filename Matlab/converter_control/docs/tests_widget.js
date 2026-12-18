// Test widget of the control pages: built inside <div id="ct">, it plots and lists the runs of the source chosen from
// window.CONTROL_TESTS (tests_data.js, pi_data.js, fblin_data.js or model_free_data.js, loaded before this file); the
// table's checkboxes change the pick. window.CT_PICK: the runs shown first (default all).
(() => {
  const markup = `  <div class="switch ct-switch" id="ct-src" style="margin-top:14px"><b style="align-self:center"><span lang="en">Source:</span><span lang="pt-BR">Fonte:</span></b><button class="on" data-value="dc"><span lang="en">DC</span><span lang="pt-BR">CC</span></button><button data-value="generator"><span lang="en">Generator + rectifier</span><span lang="pt-BR">Gerador + retificador</span></button><button data-value="variac"><span lang="en">Variac + rectifier</span><span lang="pt-BR">Variac + retificador</span></button></div>
  <div class="switch" id="ct-sig"><b style="align-self:center"><span lang="en">Signal:</span><span lang="pt-BR">Sinal:</span></b><button class="on" data-value="IL"><span lang="en">Current (phase U)</span><span lang="pt-BR">Corrente (fase U)</span></button><button data-value="V_HV">V<sub>HV</sub></button><button data-value="V_LV">V<sub>LV</sub></button><button data-value="duty"><span lang="en">Duty (phase U)</span><span lang="pt-BR">Razão (fase U)</span></button></div>
  <div class="switch" id="ct-y"><b style="align-self:center"><span lang="en">Plant signal:</span><span lang="pt-BR">Sinal da planta:</span></b><button class="on" data-value="avg">y<sub>avg</sub> <span lang="en">(average)</span><span lang="pt-BR">(média)</span></button><button data-value="y">y <span lang="en">(with ripple)</span><span lang="pt-BR">(com ondulação)</span></button></div>
  <div class="card" style="position:relative; padding:10px 12px">
    <canvas id="ct-canvas" style="width:100%; height:420px; display:block; cursor:crosshair" aria-label="Closed-loop test signals"></canvas>
    <div id="ct-tip" style="display:none; position:absolute; top:16px; padding:6px 9px; font-size:0.8rem; background:var(--card); border:1px solid var(--line); border-radius:8px; pointer-events:none; line-height:1.5"></div>
    <div id="ct-legend" style="font-size:0.85rem; margin-top:6px"></div>
    <p class="muted" style="margin:6px 0 0; font-size:0.8rem"><span lang="en">Tick rows in the table to add or remove runs. Drag across the plot to zoom, double-click to reset; hover for values.</span><span lang="pt-BR">Marque linhas na tabela para incluir ou tirar simulações. Arraste sobre o gráfico para ampliar, clique duas vezes para voltar; passe o mouse para ver os valores.</span></p>
  </div>
  <style>#ct-table td:nth-child(2), #ct-table th:nth-child(2) { text-align: left; }</style>
  <div class="card scorecard" style="margin-top:14px; overflow-x:auto"><table id="ct-table"></table></div>
  <p class="muted" style="margin-top:6px"><span lang="en">Plant metrics on the true phase-mean current, averaged over one PWM period (the variac: over its 360 Hz ripple period,
      which the controller does not act on). <b>RMS vs design</b>: RMS of that current minus the designed response with the prefilter (4.3 % overshoot, for every run: the target), from the step to 100 ms.
      Rise 10 – 90 %, settling into a 2 % band (blank: not within 100 ms), overshoot, steady-state error (mean of the last 10 ms),
      pre-step error (largest deviation from the current at the switch, 5 ms to the switch: how far the open-loop start was from rest), phase spread (largest − smallest
      phase, last 10 ms), duty variance (raw duty of phase U, last 50 ms: the noise the law passes on). Smaller |value| is better in every
      column (click a column header to sort); highlighted rows: in the plot.</span>
    <span lang="pt-BR">Métricas da planta na corrente média real das fases, média de um período de PWM (o variac: do período da ondulação de
      360 Hz, sobre a qual o controlador não age). <b>RMS vs projeto</b>: RMS dessa corrente menos a resposta projetada com o pré-filtro (4,3 % de sobressinal, para toda simulação: o alvo), do degrau até 100 ms.
      Subida 10 – 90 %, acomodação numa faixa de 2 % (vazio: não em 100 ms), sobressinal, erro em regime (média dos últimos 10 ms), erro
      antes do degrau (maior desvio da corrente na troca, de 5 ms à troca: quão longe do repouso estava a partida em malha aberta), dispersão entre fases (maior − menor
      fase, últimos 10 ms), variância da razão (razão crua da fase U, últimos 50 ms: o ruído que a lei repassa). Menor |valor| é melhor em
      toda coluna (clique no cabeçalho para ordenar); linhas destacadas: no gráfico.</span></p>`;
  const $ = id => document.getElementById(id);
  const cols = [
    ['controller', 'Controller', 'Controlador', null], ['sampling', 'Sampling', 'Amostragem', null],
    ['rms_design_A', 'RMS vs design (A)', 'RMS vs projeto (A)', 3], ['rise_ms', 'Rise (ms)', 'Subida (ms)', 1],
    ['settling_ms', 'Settling 2 % (ms)', 'Acomodação 2 % (ms)', 1], ['overshoot_pct', 'Overshoot (%)', 'Sobressinal (%)', 1],
    ['ss_error_A', 'SS error (A)', 'Erro em regime (A)', 3], ['pre_step_error_A', 'Pre-step error (A)', 'Erro antes do degrau (A)', 3],
    ['phase_spread_A', 'Phase spread (A)', 'Dispersão entre fases (A)', 3], ['est_duty_var', 'Duty variance', 'Variância da razão', 6]];
  const signals = { IL: ['I_L,U (A)', 'I_L,U (A)'], V_HV: ['V_HV (V)', 'V_HV (V)'], V_LV: ['V_LV (V)', 'V_LV (V)'], duty: ['duty U', 'razão U'] };
  const palette = ['#0072BD', '#D95319', '#EDB120', '#7E2F8E', '#77AC30', '#4DBEEE', '#A2142F'];   // MATLAB default order
  const state = { src: 'dc', sort: 'rms_design_A', sig: 'IL', y: 'avg', pick: new Set(), view: null, hover: null };
  const pt = () => document.documentElement.dataset.lang === 'pt';
  const css = v => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  const num = (v, n) => v === null || v === undefined || !isFinite(v) ? '' :
    (n >= 6 ? v.toExponential(2) : v.toFixed(n)).replace('.', pt() ? ',' : '.');
  const score = v => v === null || v === undefined || !isFinite(v) ? Infinity : Math.abs(v);
  const src = () => window.CONTROL_TESTS.sources[state.src];
  function defaultPick() {
    state.pick = new Set(window.CT_PICK || src().runs.map(r => r.controller));
    state.view = null;
  }
  // one color per run, fixed; a run without the prefilter: its twin's color, dashed
  const twin = l => l.replace(', no prefilter', '');
  const color = l => { const all = [...new Set(src().runs.map(r => twin(r.controller)))]; return palette[all.indexOf(twin(l)) % palette.length]; };
  const dash = l => l === twin(l) ? [] : [9, 4];
  function table() {
    const runs = src().runs, sortName = cols.find(c => c[0] === state.sort);
    const sorted = sortName[3] === null ? [...runs].sort((a, b) => String(a[state.sort]).localeCompare(String(b[state.sort])))
                                        : [...runs].sort((a, b) => score(a[state.sort]) - score(b[state.sort]));
    const th = '<th></th>' + cols.map(c => `<th data-col="${c[0]}" style="cursor:pointer${c[0] === state.sort ? ';color:var(--accent)' : ''}">` +
      `${pt() ? c[2] : c[1]}${c[0] === state.sort ? ' ▲' : ''}</th>`).join('');
    const tr = sorted.map(r => { const on = state.pick.has(r.controller);
      const sw = on ? `<span style="display:inline-block;width:22px;border-top:3px ${dash(r.controller).length ? 'dashed' : 'solid'} ${color(r.controller)};vertical-align:middle;margin-left:4px"></span>` : '';
      return `<tr${on ? ' style="background:var(--accent-soft)"' : ''}><td style="white-space:nowrap"><input type="checkbox" data-run="${r.controller}"${on ? ' checked' : ''}>${sw}</td>` +
        cols.map(c => c[3] === null ? `<td>${r[c[0]]}</td>`
                                    : `<td>${num(r[c[0]], c[3])}</td>`).join('') + '</tr>'; }).join('');
    $('ct-table').innerHTML = `<tr>${th}</tr>${tr}`;
    $('ct-table').querySelectorAll('th[data-col]').forEach(h => h.addEventListener('click', () => {
      state.sort = h.dataset.col; render(); }));
    $('ct-table').querySelectorAll('input[data-run]').forEach(b => b.addEventListener('change', () => {
      b.checked ? state.pick.add(b.dataset.run) : state.pick.delete(b.dataset.run); render(); }));
  }
  // lines to draw: {x, y, color, dash, width, stairs, name}
  function lines() {
    const S = src(), ser = S.series, out = [], txt = css('--text');
    S.runs.forEach((r, j) => { if (!state.pick.has(r.controller)) return;
      const duty = state.sig === 'duty', run = ser.runs[j];
      if (!duty && state.y === 'y' && run[state.sig + '_lo'])   // the true signal's envelope (min..max per 0.1 ms): the ripple band
        out.push({ x: ser.t, y: run[state.sig + '_lo'], hi: run[state.sig + '_hi'], band: true, color: color(r.controller),
                   dash: [], width: 1, name: r.controller });
      else out.push({ x: duty ? ser.t_ctrl : ser.t, y: ser.runs[j][state.sig], color: color(r.controller),
                 dash: dash(r.controller), width: 2, stairs: duty, name: r.controller }); });
    if (state.sig === 'IL') {
      out.push({ x: ser.t_ctrl, y: ser.ref, color: txt, dash: [5, 4], width: 1.2, stairs: true, name: pt() ? 'referência' : 'reference' });
      out.push({ x: ser.t, y: ser.exp, color: txt, dash: [2, 3], width: 2, name: pt() ? 'projeto' : 'design' });
    }
    return out;
  }
  let geom = null;
  function plot() {
    const cv = $('ct-canvas'), dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
    cv.width = W * dpr; cv.height = H * dpr;
    const ctx = cv.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, W, H);
    const L = 62, R = 14, T = 12, B = 34, ls = lines(), ser = src().series;
    const [x0, x1] = state.view || [ser.t[0], ser.t[ser.t.length - 1]];
    let y0 = Infinity, y1 = -Infinity;
    ls.forEach(l => l.y.forEach((v, i) => { if (v !== null && l.x[i] >= x0 && l.x[i] <= x1) { y0 = Math.min(y0, v); y1 = Math.max(y1, l.band ? l.hi[i] : v); } }));
    if (!isFinite(y0)) { y0 = 0; y1 = 1; }
    const pad = 0.06 * (y1 - y0 || 1); y0 -= pad; y1 += pad;
    const X = x => L + (W - L - R) * (x - x0) / (x1 - x0), Y = y => T + (H - T - B) * (1 - (y - y0) / (y1 - y0));
    geom = { L, R, T, B, W, H, x0, x1, X, Y };
    const tick = (a, b, n) => { const s = Math.pow(10, Math.floor(Math.log10((b - a) / n))), m = [1, 2, 5, 10].find(k => (b - a) / (s * k) <= n) * s;
      const out = []; for (let v = Math.ceil(a / m) * m; v <= b + 1e-9; v += m) out.push(+v.toFixed(10)); return [out, m]; };
    ctx.font = '12px system-ui, sans-serif'; ctx.strokeStyle = css('--line'); ctx.fillStyle = css('--muted'); ctx.lineWidth = 1;
    const [yt, ym] = tick(y0, y1, 6), dec = Math.max(0, -Math.floor(Math.log10(ym)));
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    yt.forEach(v => { ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(W - R, Y(v)); ctx.stroke(); ctx.fillText(num(v, dec), L - 6, Y(v)); });
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    tick(x0, x1, 10)[0].forEach(v => { ctx.beginPath(); ctx.moveTo(X(v), T); ctx.lineTo(X(v), H - B); ctx.stroke(); ctx.fillText(num(v, 0), X(v), H - B + 6); });
    ctx.fillText('t (ms)', (L + W - R) / 2, H - 16);
    ctx.save(); ctx.translate(14, (T + H - B) / 2); ctx.rotate(-Math.PI / 2); ctx.fillText(signals[state.sig][pt() ? 1 : 0], 0, 0); ctx.restore();
    ctx.save(); ctx.beginPath(); ctx.rect(L, T, W - L - R, H - T - B); ctx.clip();
    ls.filter(l => l.band).forEach(l => {   // bands: filled between lo and hi, one polygon per run of non-null points
      ctx.fillStyle = l.color; ctx.globalAlpha = 0.18; let seg = [];
      const fill = () => { if (seg.length > 1) { ctx.beginPath(); seg.forEach((i, n) => n ? ctx.lineTo(X(l.x[i]), Y(l.hi[i])) : ctx.moveTo(X(l.x[i]), Y(l.hi[i])));
        [...seg].reverse().forEach(i => ctx.lineTo(X(l.x[i]), Y(l.y[i]))); ctx.closePath(); ctx.fill(); } seg = []; };
      l.y.forEach((v, i) => v === null || l.hi[i] === null ? fill() : seg.push(i)); fill(); ctx.globalAlpha = 1; });
    ls.flatMap(l => l.band ? [l, { ...l, y: l.hi }] : [l]).forEach(l => { ctx.strokeStyle = l.color; ctx.lineWidth = l.width; ctx.setLineDash(l.dash); ctx.beginPath(); let on = false;
      l.y.forEach((v, i) => { if (v === null) { on = false; return; }
        const px = X(l.x[i]), py = Y(v);
        if (!on) { ctx.moveTo(px, py); on = true; } else { if (l.stairs) ctx.lineTo(px, Y(l.y[i - 1])); ctx.lineTo(px, py); } });
      if (l.stairs && on) ctx.lineTo(X(l.x[l.x.length - 1] + (l.x[1] - l.x[0])), Y(l.y[l.y.length - 1]));
      ctx.stroke(); });
    ctx.setLineDash([]);
    if (state.hover !== null) { ctx.strokeStyle = css('--muted'); ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(X(state.hover), T); ctx.lineTo(X(state.hover), H - B); ctx.stroke(); }
    if (state.drag) { ctx.fillStyle = 'rgba(128,128,128,0.18)'; ctx.fillRect(Math.min(state.drag[0], state.drag[1]), T, Math.abs(state.drag[1] - state.drag[0]), H - T - B); }
    ctx.restore();
    $('ct-legend').innerHTML = ls.map(l => `<span style="white-space:nowrap;margin-right:14px"><span style="display:inline-block;width:24px;border-top:3px ${l.dash.length ? (l.dash[0] < 4 ? 'dotted' : 'dashed') : 'solid'} ${l.color};vertical-align:middle;margin-right:5px"></span>${l.name}</span>`).join('');
    tooltip(ls);
  }
  function tooltip(ls) {
    const tip = $('ct-tip');
    if (state.hover === null || !geom) { tip.style.display = 'none'; return; }
    const val = l => { let k = -1; l.x.forEach((x, i) => { if (x <= state.hover + 1e-9) k = i; });
      if (k < 0) return null; if (l.stairs || k === l.x.length - 1) return l.y[k];
      const a = l.x[k], b = l.x[k + 1], ya = l.y[k], yb = l.y[k + 1]; return ya === null || yb === null ? ya : ya + (yb - ya) * (state.hover - a) / (b - a); };
    const d = state.sig === 'duty' ? 4 : 3;
    tip.innerHTML = `<b>t = ${num(state.hover, 1)} ms</b><br>` + ls.map(l => `<span style="color:${l.color}">■</span> ${l.name}: ` +
      (l.band ? `${num(val(l), d)} … ${num(val({ ...l, y: l.hi }), d)}` : num(val(l), d))).join('<br>');
    tip.style.display = 'block';
    const px = geom.X(state.hover), right = px > geom.W * 0.6;
    tip.style.left = right ? '' : (px + 14) + 'px'; tip.style.right = right ? (geom.W - px + 14) + 'px' : '';
  }
  function render() { if (!window.CONTROL_TESTS) return; $('ct-date').textContent = window.CONTROL_TESTS.info.date; table(); plot(); }
  ready(() => {
    if (!window.CONTROL_TESTS || !$('ct')) return;
    $('ct').innerHTML = markup;
    [['ct-src', 'src'], ['ct-sig', 'sig'], ['ct-y', 'y']].forEach(([id, key]) =>
      $(id).querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
        $(id).querySelectorAll('button').forEach(o => o.classList.toggle('on', o === b));
        state[key] = b.dataset.value; if (!['sig', 'y'].includes(key)) defaultPick(); render();
      })));
    const cv = $('ct-canvas'), tAt = e => { const r = cv.getBoundingClientRect(), x = e.clientX - r.left;
      return geom && x >= geom.L && x <= geom.W - geom.R ? geom.x0 + (x - geom.L) / (geom.W - geom.L - geom.R) * (geom.x1 - geom.x0) : null; };
    cv.addEventListener('mousemove', e => { state.hover = tAt(e); if (state.drag) state.drag[1] = e.clientX - cv.getBoundingClientRect().left; plot(); });
    cv.addEventListener('mouseleave', () => { state.hover = null; state.drag = null; plot(); });
    cv.addEventListener('mousedown', e => { const x = e.clientX - cv.getBoundingClientRect().left; state.drag = [x, x]; state.dragT = tAt(e); });
    cv.addEventListener('mouseup', e => { const t1 = tAt(e), t0 = state.dragT;
      if (state.drag && Math.abs(state.drag[1] - state.drag[0]) > 8 && t0 !== null && t1 !== null) state.view = [Math.min(t0, t1), Math.max(t0, t1)];
      state.drag = null; plot(); });
    cv.addEventListener('dblclick', () => { state.view = null; plot(); });
    window.addEventListener('resize', plot);
    new MutationObserver(render).observe(document.documentElement, { attributes: true, attributeFilter: ['data-lang', 'data-theme'] });
    defaultPick(); render();
  });
})();
