// Shared header, nav and footer for every page.
// Edit NAV below to add or rename pages; every page picks it up.
// Each page sets <body data-page="..."> to highlight its nav item.

const NAV = [
  { label: 'Home', href: 'index.html', page: 'home' },
  {
    label: 'Project',
    items: [
      { label: 'Overview', href: 'project.html', page: 'project', note: 'Goal, features, final system' },
      { label: 'Design Process', href: 'design.html', page: 'design', note: 'Sprints, challenges, trade-offs' },
      { label: 'Gallery', href: 'project.html#gallery', page: 'gallery', note: 'Photos from the semester' },
    ],
  },
  {
    label: 'Subsystems',
    items: [
      { label: 'Mechanical', href: 'mechanical.html', page: 'mechanical', note: 'Chassis, gimbals, thrust analysis' },
      { label: 'Electrical', href: 'electrical.html', page: 'electrical', note: 'Power, schematic, wiring' },
      { label: 'Software', href: 'software.html', page: 'software', note: 'Firmware, controller, Wi-Fi bridge' },
    ],
  },
  { label: 'Budget', href: 'budget.html', page: 'budget' },
  { label: 'Team', href: 'team.html', page: 'team' },
];

const REPO = 'https://github.com/aditilagisetty/PIE-wall-street';
const CAD = 'https://cad.onshape.com/documents/d01300b0be400caf5ba0e453/w/da5e24c2c47a5487e094c22f/e/36a114b08eb672235acaaba4';

const MARK = `<svg class="brand-mark" viewBox="0 0 24 24" aria-hidden="true">
  <path d="M4 2.5V20h17.5" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"/>
  <rect x="7.5" y="5" width="6" height="10" rx="1.6" fill="#D97757"/>
</svg>`;

(function buildChrome() {
  const page = document.body.dataset.page || '';
  const head = document.getElementById('site-head');
  const foot = document.getElementById('site-foot');

  if (head) {
    const links = NAV.map((n) => {
      if (!n.items) return `<a href="${n.href}"${n.page === page ? ' class="active" aria-current="page"' : ''}>${n.label}</a>`;
      const active = n.items.some((i) => i.page === page);
      const items = n.items.map((i) =>
        `<a href="${i.href}"${i.page === page ? ' class="active" aria-current="page"' : ''}>${i.label}<span>${i.note}</span></a>`).join('');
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
          <a class="brand" href="index.html">${MARK}Wall Street</a>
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

  // gallery strips: drag with the mouse, buttons to step
  document.querySelectorAll('.gallery').forEach((g) => {
    let down = false, startX = 0, startScroll = 0, moved = false;
    g.addEventListener('pointerdown', (e) => {
      if (e.pointerType !== 'mouse') return;
      down = true; moved = false; startX = e.clientX; startScroll = g.scrollLeft;
      g.classList.add('dragging');
    });
    window.addEventListener('pointermove', (e) => {
      if (!down) return;
      const dx = e.clientX - startX;
      if (Math.abs(dx) > 4) moved = true;
      g.scrollLeft = startScroll - dx;
    });
    window.addEventListener('pointerup', () => { if (down) { down = false; g.classList.remove('dragging'); } });
    g.addEventListener('click', (e) => { if (moved) e.preventDefault(); }, true);
    const ctl = document.querySelector(`.gallery-ctl[data-for="${g.id}"]`);
    if (ctl) {
      const step = () => (g.firstElementChild ? g.firstElementChild.getBoundingClientRect().width + 16 : 300);
      ctl.querySelector('[data-dir="-1"]').addEventListener('click', () => g.scrollBy({ left: -step(), behavior: 'smooth' }));
      ctl.querySelector('[data-dir="1"]').addEventListener('click', () => g.scrollBy({ left: step(), behavior: 'smooth' }));
    }
  });
})();
