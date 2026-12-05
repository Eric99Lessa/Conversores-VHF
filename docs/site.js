// Shared behaviour of the Conversores pages: image lightbox (element #lb) and tab groups.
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
