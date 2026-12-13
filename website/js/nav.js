// Shared header, nav and footer for every page.
// Edit NAV below to add or rename pages; every page picks it up.
// Each page sets <body data-page="..."> to highlight its nav item.

const NAV = [
  { label: 'Home', href: 'index.html', page: 'home' },
  {
    label: 'Project',
    items: [
      { label: 'Overview', href: 'project.html', page: 'project' },
      { label: 'Design Process', href: 'design.html', page: 'design' },
      { label: 'Gallery', href: 'gallery.html', page: 'gallery' },
    ],
  },
  {
    label: 'Subsystems',
    items: [
      { label: 'Mechanical', href: 'mechanical.html', page: 'mechanical' },
      { label: 'Electrical', href: 'electrical.html', page: 'electrical' },
      { label: 'Software', href: 'software.html', page: 'software' },
    ],
  },
  { label: 'Budget', href: 'budget.html', page: 'budget' },
  { label: 'Team', href: 'team.html', page: 'team' },
];

const REPO = 'https://github.com/aditilagisetty/PIE-wall-street';
const CAD = 'https://cad.onshape.com/documents/d01300b0be400caf5ba0e453/w/da5e24c2c47a5487e094c22f/e/ead0103faedd3d43228e036a?renderMode=0&uiState=6b1f003d8779f6ed2338437c';

// Team logo (drawn by Aditi). The footer is dark, so it uses the light version.
const MARK = '<img class="brand-mark" src="media/logo.png" alt="">';
const MARK_LIGHT = '<img class="brand-mark" src="media/logo-light.png" alt="">';

(function buildChrome() {
  const page = document.body.dataset.page || '';
  if (!document.querySelector('link[rel="icon"]')) {
    const icon = document.createElement('link');
    icon.rel = 'icon'; icon.type = 'image/png'; icon.href = 'media/logo.png';
    document.head.appendChild(icon);
  }
  const head = document.getElementById('site-head');
  const foot = document.getElementById('site-foot');

  if (head) {
    const links = NAV.map((n) => {
      if (!n.items) return `<a href="${n.href}"${n.page === page ? ' class="active" aria-current="page"' : ''}>${n.label}</a>`;
      const active = n.items.some((i) => i.page === page);
      const items = n.items.map((i) =>
        `<a href="${i.href}"${i.page === page ? ' class="active" aria-current="page"' : ''}>${i.label}</a>`).join('');
      return `<div class="dd${active ? ' active' : ''}"><button type="button" aria-expanded="false">${n.label}</button><div class="dd-menu">${items}</div></div>`;
    }).join('');
    head.innerHTML = `<div class="head-row">
      <a class="brand" href="index.html">${MARK}Wall Street</a>
      <button class="nav-toggle" type="button" aria-label="Menu" aria-expanded="false"><span></span><span></span><span></span></button>
      <nav class="nav" aria-label="Site">${links}</nav>
    </div>`;

    // dropdowns: click to open (touch), close on outside click / Escape
    head.querySelectorAll('.dd > button').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const dd = btn.parentElement;
        const open = !dd.classList.contains('open');
        head.querySelectorAll('.dd.open').forEach((d) => { d.classList.remove('open'); d.firstElementChild.setAttribute('aria-expanded', 'false'); });
        dd.classList.toggle('open', open);
        btn.setAttribute('aria-expanded', String(open));
      });
    });
    document.addEventListener('click', () => head.querySelectorAll('.dd.open').forEach((d) => d.classList.remove('open')));
    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape') {
        head.querySelectorAll('.dd.open').forEach((d) => d.classList.remove('open'));
        head.classList.remove('menu-open');
      }
    });

    const toggle = head.querySelector('.nav-toggle');
    toggle.addEventListener('click', () => {
      const open = head.classList.toggle('menu-open');
      toggle.setAttribute('aria-expanded', String(open));
    });
    head.querySelectorAll('.nav a').forEach((a) => a.addEventListener('click', () => head.classList.remove('menu-open')));

    // on the home page the header floats over the hero until you scroll
    if (head.classList.contains('over-hero')) {
      const onScroll = () => head.classList.toggle('scrolled', window.scrollY > 24);
      window.addEventListener('scroll', onScroll, { passive: true });
      onScroll();
    }
  }

  if (foot) {
    const flat = NAV.flatMap((n) => n.items || [n]).filter((n) => !n.href.includes('#'));
    foot.innerHTML = `<div class="wrap">
      <div class="foot-row">
        <div>
          <a class="brand" href="index.html">${MARK_LIGHT}Wall Street</a>
          <p style="margin: 10px 0 0; max-width: 360px;">A four-wheeled car with two rotating propellers that vector thrust, allowing the car to stick to and drive on steep or vertical surfaces.</p>
        </div>
        <div class="foot-links">
          ${flat.map((n) => `<a href="${n.href}">${n.label}</a>`).join('')}
          <a href="${REPO}">GitHub</a>
          <a href="${CAD}">Onshape CAD</a>
        </div>
      </div>
      <div class="foot-note">Wall Street · Principles of Integrated Engineering, Fall 2026 · Olin College of Engineering</div>
    </div>`;
  }

  // hoverable diagrams: wrap each box with its labels so hovering spotlights it
  document.querySelectorAll('.diagram.hoverable svg').forEach((svg) => {
    [...svg.querySelectorAll('rect.dg-box')].forEach((rect) => {
      const g = document.createElementNS('http://www.w3.org/2000/svg', 'g');
      g.setAttribute('class', 'dg-node');
      rect.before(g);
      let next = rect.nextElementSibling;
      g.appendChild(rect);
      while (next && next.tagName === 'text' && /dg-[ts]\b/.test(next.getAttribute('class') || '')) {
        const after = next.nextElementSibling;
        g.appendChild(next);
        next = after;
      }
    });
  });

  // gallery slideshow: one big picture, arrows / thumbnails / arrow keys / swipe
  document.querySelectorAll('.slideshow').forEach((show) => {
    const slides = [...show.querySelectorAll('.slide-list figure')];
    if (!slides.length) return;
    const img = show.querySelector('.slide-stage img');
    const cap = show.querySelector('.slide-cap .text');
    const count = show.querySelector('.slide-cap .count');
    const thumbs = show.querySelector('.slide-thumbs');
    let i = 0;
    slides.forEach((f, k) => {
      const b = document.createElement('button');
      b.type = 'button';
      const capText = (x) => (x.querySelector('figcaption') ? x.querySelector('figcaption').textContent : '');
      b.setAttribute('aria-label', capText(f) || f.querySelector('img').alt);
      b.innerHTML = `<img src="${f.querySelector('img').getAttribute('src')}" alt="" loading="lazy">`;
      b.addEventListener('click', () => go(k));
      thumbs.appendChild(b);
    });
    const go = (k) => {
      i = (k + slides.length) % slides.length;
      const src = slides[i].querySelector('img');
      img.src = src.getAttribute('src');
      img.alt = src.alt;
      const fc = slides[i].querySelector('figcaption');
      cap.textContent = fc ? fc.textContent : '';
      count.textContent = `${i + 1} / ${slides.length}`;
      [...thumbs.children].forEach((t, n) => t.classList.toggle('on', n === i));
      thumbs.children[i].scrollIntoView({ block: 'nearest', inline: 'nearest' });
    };
    show.querySelector('.slide-btn.prev').addEventListener('click', () => go(i - 1));
    show.querySelector('.slide-btn.next').addEventListener('click', () => go(i + 1));
    document.addEventListener('keydown', (e) => {
      if (e.key === 'ArrowLeft') go(i - 1);
      if (e.key === 'ArrowRight') go(i + 1);
    });
    let x0 = null;
    const stage = show.querySelector('.slide-stage');
    stage.addEventListener('touchstart', (e) => { x0 = e.touches[0].clientX; }, { passive: true });
    stage.addEventListener('touchend', (e) => {
      if (x0 === null) return;
      const dx = e.changedTouches[0].clientX - x0;
      if (Math.abs(dx) > 40) go(dx < 0 ? i + 1 : i - 1);
      x0 = null;
    });
    go(0);
  });
})();
