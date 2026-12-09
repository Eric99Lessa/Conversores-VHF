// Shared behaviour of the Conversores pages: language, night mode, image lightbox (element #lb), tab groups,
// switches, side table of contents. Load it in <head> (no defer): the language and theme are set on <html>
// before the page is drawn; everything that needs the page waits for it (ready).

const root = document.documentElement;
const ready = f => document.readyState === 'loading' ? document.addEventListener('DOMContentLoaded', f) : f();
const store = {
  get: k => { try { return localStorage.getItem(k); } catch (e) { return null; } },   // file:// without storage
  set: (k, v) => { try { localStorage.setItem(k, v); } catch (e) { /* not kept */ } },
};

// Language: every text is written twice, lang="en" and lang="pt-BR"; style.css hides the one not chosen
// (data-lang on <html>). The choice is kept for every page; without one, the browser's language.
// <title data-en="..." data-pt="..."> gives the tab title in each language.
const setLang = lang => {
  root.dataset.lang = lang;
  root.lang = lang === 'pt' ? 'pt-BR' : 'en';
  const t = document.querySelector('title');
  if (t && t.dataset[lang]) document.title = t.dataset[lang];
};
setLang(store.get('lang') || ((navigator.language || '').toLowerCase().startsWith('pt') ? 'pt' : 'en'));

// Night mode: the system's theme until the button sets data-theme on <html> (style.css)
{
  const t = store.get('theme');
  if (t) root.dataset.theme = t;
}
const darkNow = () => root.dataset.theme ? root.dataset.theme === 'dark'
                                         : matchMedia('(prefers-color-scheme: dark)').matches;

ready(() => {
  setLang(root.dataset.lang);   // the <title> is parsed now
  const bar = document.querySelector('.sitebar .wrap');
  if (bar) {
    const tools = document.createElement('div');
    tools.className = 'tools';
    // language button only on pages written in both languages
    if (document.querySelector('body [lang="pt-BR"]')) {
      const lang = document.createElement('div');
      lang.className = 'langsw';
      lang.setAttribute('role', 'group');
      lang.setAttribute('aria-label', 'Language / Idioma');
      for (const [v, text] of [['en', 'EN'], ['pt', 'PT-BR']]) {
        const b = document.createElement('button');
        b.textContent = text;
        b.dataset.value = v;
        b.addEventListener('click', () => {
          setLang(v);
          store.set('lang', v);
          lang.querySelectorAll('button').forEach(o => o.classList.toggle('on', o.dataset.value === v));
          if (window.MathJax && MathJax.typesetPromise) MathJax.typesetPromise();
        });
        b.classList.toggle('on', root.dataset.lang === v);
        lang.appendChild(b);
      }
      tools.appendChild(lang);
    }
    const btn = document.createElement('button');
    btn.className = 'theme';
    const label = () => {
      const pt = root.dataset.lang === 'pt';
      btn.textContent = darkNow() ? (pt ? '☀ Dia' : '☀ Day') : (pt ? '☾ Noite' : '☾ Night');
    };
    btn.addEventListener('click', () => {
      root.dataset.theme = darkNow() ? 'light' : 'dark';
      store.set('theme', root.dataset.theme);
      label();
    });
    new MutationObserver(label).observe(root, { attributes: true, attributeFilter: ['data-lang'] });
    label();
    tools.appendChild(btn);
    bar.appendChild(tools);
  }

  // Lightbox: click a figure to see it full screen
  const lb = document.getElementById('lb');
  if (lb) {
    const lbImg = lb.querySelector('img');
    document.querySelectorAll('figure img').forEach(img => img.addEventListener('click', () => {
      lbImg.src = img.src; lbImg.alt = img.alt; lb.classList.add('on');
    }));
    lb.addEventListener('click', () => lb.classList.remove('on'));
    document.addEventListener('keydown', e => { if (e.key === 'Escape') lb.classList.remove('on'); });
  }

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

  // Side table of contents (.toc): marks the link of the section being read
  const links = [...document.querySelectorAll('.toc a[href^="#"]')];
  if (links.length && 'IntersectionObserver' in window) {
    const byId = new Map(links.map(a => [a.getAttribute('href').slice(1), a]));
    const seen = new Set();
    const io = new IntersectionObserver(entries => {
      entries.forEach(e => e.isIntersecting ? seen.add(e.target.id) : seen.delete(e.target.id));
      const first = [...byId.keys()].find(id => seen.has(id));
      if (first) links.forEach(a => a.classList.toggle('on', a === byId.get(first)));
    }, { rootMargin: '-10% 0px -60% 0px' });
    byId.forEach((a, id) => { const s = document.getElementById(id); if (s) io.observe(s); });
  }
});
