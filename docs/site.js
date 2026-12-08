// Shared behaviour of the Conversores pages: night mode, image lightbox (element #lb), tab groups, switches.

// Night mode: a button at the end of the site bar; the choice (data-theme on <html>) is kept in
// localStorage for every page; without one the pages follow the system's theme (style.css)
{
  const root = document.documentElement;
  const darkNow = () => root.dataset.theme ? root.dataset.theme === 'dark'
                                           : matchMedia('(prefers-color-scheme: dark)').matches;
  try { const t = localStorage.getItem('theme'); if (t) root.dataset.theme = t; } catch (e) { /* file:// without storage */ }
  const bar = document.querySelector('.sitebar .wrap');
  if (bar) {
    const btn = document.createElement('button');
    btn.className = 'theme';
    const label = () => { btn.textContent = darkNow() ? '☀ Day' : '☾ Night'; };
    btn.addEventListener('click', () => {
      root.dataset.theme = darkNow() ? 'light' : 'dark';
      try { localStorage.setItem('theme', root.dataset.theme); } catch (e) { /* not kept */ }
      label();
    });
    label();
    bar.appendChild(btn);
  }
}

const lb = document.getElementById('lb'), lbImg = lb.querySelector('img');
document.querySelectorAll('figure img').forEach(img => img.addEventListener('click', () => {
  lbImg.src = img.src; lbImg.alt = img.alt; lb.classList.add('on');
}));
lb.addEventListener('click', () => lb.classList.remove('on'));
document.addEventListener('keydown', e => { if (e.key === 'Escape') lb.classList.remove('on'); });

// Tabs: each .tabs group switches the .pane elements named by its buttons
document.querySelectorAll('.tabs').forEach(group => {
  const buttons = group.querySelectorAll('button');
  buttons.forEach(b => b.addEventListener('click', () => {
    buttons.forEach(o => { o.classList.remove('on'); document.getElementById(o.dataset.pane).classList.remove('on'); });
    b.classList.add('on');
    const pane = document.getElementById(b.dataset.pane);
    pane.classList.add('on');
    if (window.MathJax && MathJax.typesetPromise) MathJax.typesetPromise([pane]);
  }));
});

// Switches: a .switch group (data-key) sets one choice of its section; every img[data-src] there shows
// data-src with each {key} replaced by that key's choice, and every [data-show="key=value"] is shown
// only while that key's choice is value
const choices = new WeakMap();
document.querySelectorAll('.switch').forEach(group => {
  const key = group.dataset.key;
  const scope = group.closest('section') || document.body;
  if (!choices.has(scope)) choices.set(scope, {});
  const state = choices.get(scope);
  const buttons = group.querySelectorAll('button');
  state[key] = (group.querySelector('button.on') || buttons[0]).dataset.value;
  buttons.forEach(b => b.addEventListener('click', () => {
    buttons.forEach(o => o.classList.remove('on'));
    b.classList.add('on');
    state[key] = b.dataset.value;
    scope.querySelectorAll('img[data-src]').forEach(img => {
      img.src = img.dataset.src.replace(/\{(\w+)\}/g, (m, k) => state[k] ?? m);
    });
    scope.querySelectorAll('[data-show]').forEach(el => {
      const [k, v] = el.dataset.show.split('=');
      if (k === key) el.style.display = v === state[key] ? '' : 'none';
    });
  }));
});
