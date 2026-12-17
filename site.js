{
  const root = document.documentElement;
  let saved = null;
  try { saved = localStorage.getItem('cm_lang'); } catch (e) {}
  const guess = (navigator.language || 'en').toLowerCase().startsWith('ru') ? 'ru' : 'en';
  const set = l => {
    root.lang = l;
    document.querySelectorAll('.lang button').forEach(b => b.setAttribute('aria-pressed', b.dataset.l === l));
    try { localStorage.setItem('cm_lang', l); } catch (e) {}
  };
  set(saved || guess);
  document.querySelectorAll('.lang button').forEach(b => b.addEventListener('click', () => set(b.dataset.l)));
}
{
  // Скачивание: внутри Claude — через возможность downloads, иначе обычная ссылка
  let dl = null;
  try { if (window.claude && claude.use) claude.use('downloads').then(d => { dl = d; }).catch(() => {}); } catch (e) {}
  document.addEventListener('click', async e => {
    const a = e.target.closest('a[data-file]');
    if (!a || !dl) return;
    e.preventDefault();
    try {
      const r = await fetch(a.getAttribute('href'));
      const data = new Uint8Array(await r.arrayBuffer());
      await dl.save({ filename: a.dataset.file, data });
    } catch (err) { location.href = a.getAttribute('href'); }
  });
}
