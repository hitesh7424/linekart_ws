import { createIcons, createElement, Sun, Moon, Radio, Plug, CircleStop, House, ShieldAlert, Map as MapIcon, Navigation, Anchor, Minus, Plus, Scan, LocateFixed, Navigation2, Gamepad2, MoveUp, RotateCw, MoveDown, Keyboard, ArrowUpRight, Layers, ChevronLeft, ChevronRight, Rotate3d, RotateCcw, Maximize, Minimize, Mouse, MousePointer2, Box, Boxes, FileCode, Download, Activity, Route, X, Copy, Check } from 'lucide';
import { createDashboard } from './dashboard.js';
import { createRemoteAccess, usesRemoteAccess } from './remote-access.js';
const $ = selector => document.querySelector(selector);
const $$ = selector => [...document.querySelectorAll(selector)];
const pressed = (element, value) => element.setAttribute('aria-pressed', String(value));
const icons = {
  Sun,
  Moon,
  Radio,
  Plug,
  CircleStop,
  House,
  ShieldAlert,
  Map: MapIcon,
  Navigation,
  Anchor,
  Minus,
  Plus,
  Scan,
  LocateFixed,
  Navigation2,
  Gamepad2,
  MoveUp,
  RotateCw,
  MoveDown,
  Keyboard,
  ArrowUpRight,
  Layers,
  ChevronLeft,
  ChevronRight,
  Rotate3d,
  RotateCcw,
  Maximize,
  Minimize,
  Mouse,
  MousePointer2,
  Box,
  Boxes,
  FileCode,
  Download,
  Activity,
  Route,
  X,
  Copy,
  Check
};
createIcons({
  icons
});
const main = $('#explorer'),
  dialog = $('dialog'),
  list = $('#parts');
let parts = [],
  selected = 0,
  viewer,
  loadingModel,
  physics,
  loadingPhysics,
  dashboard,
  remoteAccess;
let route = 'home',
  routeVersion = 0;
const reduced = matchMedia('(prefers-reduced-motion: reduce)');
const partButtons = () => $$('#parts button');

function groupFor(id) {
  if (id === 'top_plate_link') return 'Actuators';
  if (id === 'imu_link') return 'Localization';
  if (/lidar|camera|ir_/.test(id)) return 'Perception';
  return 'Mechanical assembly';
}

function formatMass(kg) {
  if (!Number.isFinite(kg)) return 'Unspecified';
  return kg >= 1 ? `${kg.toFixed(3)} kg` : `${Number((kg * 1000).toFixed(2))} g`;
}

function hexColour(rgba) {
  if (!rgba) return null;
  return '#' + (rgba[3] < 1 ? rgba : rgba.slice(0, 3)).map(n => Math.round(n * 255).toString(16).padStart(2, '0')).join('').toUpperCase();
}

function select(index, direct = false) {
  if (!parts.length) return;
  selected = (index + parts.length) % parts.length;
  const part = parts[selected];
  partButtons().forEach(button => pressed(button, Number(button.dataset.index) === selected));
  $('#details h2').textContent = part.name;
  $('#details p').textContent = part.description;
  $('#link-name').textContent = part.id;
  $('#dimensions').textContent = part.dimensions;
  $('#joint').textContent = part.joint[0].toUpperCase() + part.joint.slice(1);
  $('#mass').textContent = formatMass(part.mass);
  $('#material').textContent = [...new Set(part.visuals.map(v => v.materialName || 'Unspecified'))].join(' / ');
  $('#colour').replaceChildren(...[...new Set(part.visuals.map(v => hexColour(v.rgba)))].map(hex => {
    const sample = document.createElement('span');
    sample.textContent = hex || 'Unspecified';
    if (hex) sample.style.setProperty('--swatch', hex);
    return sample;
  }));
  viewer?.select(selected, direct);
  syncPartControls();
}

function syncPartControls() {
  const state = viewer?.partState(selected);
  if (!state) return;
  $('#hide-part').textContent = state.visible ? 'Hide part' : 'Show part';
  pressed($('#transparent-part'), state.transparent);
  for (const button of partButtons()) button.dataset.hidden = String(!viewer.partState(Number(button.dataset.index)).visible);
}
async function initializeModel() {
  if (viewer) return viewer;
  loadingModel ??= (async () => {
    const [model, engine] = await Promise.all([import('./model.js'), import('./viewer.js')]);
    parts = model.parts;
    $('#source').href = URL.createObjectURL(new Blob([model.source], {
      type: 'application/xml'
    }));
    $('#total').textContent = String(parts.length).padStart(2, '0');
    const groups = new Map();
    for (const [index, part] of parts.entries()) {
      const name = groupFor(part.id);
      if (!groups.has(name)) {
        const group = document.createElement('details');
        group.className = 'part-section';
        group.open = true;
        const heading = document.createElement('summary');
        heading.className = 'part-group';
        heading.textContent = name;
        group.append(heading);
        groups.set(name, group);
        list.append(group);
      }
      const button = document.createElement('button');
      button.dataset.index = index;
      button.innerHTML = '<img alt=""><span></span>';
      button.lastElementChild.textContent = part.name;
      button.onclick = () => select(index);
      groups.get(name).append(button);
    }
    select(0);
    viewer = engine.createViewer(select);
    $('#viewport').classList.add('model-ready');
    $('#model-status').hidden = true;
    return viewer;
  })().catch(error => {
    console.error(error);
    $('#model-status').textContent = 'Interactive model unavailable · showing CAD preview';
    throw error;
  });
  return loadingModel;
}
$('#part-search').oninput = event => {
  const key = event.target.value.trim().toLowerCase();
  for (const button of partButtons()) {
    const part = parts[Number(button.dataset.index)];
    button.hidden = !`${part.name} ${part.id} ${groupFor(part.id)}`.toLowerCase().includes(key);
  }
  $$('#parts .part-section').forEach(group => {
    group.hidden = !group.querySelector('button:not([hidden])');
    if (key) group.open = true;
  });
};
$('#previous').onclick = () => select(selected - 1);
$('#next').onclick = () => select(selected + 1);
$('#workspace').onclick = () => dialog.showModal();
$('#close').onclick = () => dialog.close();
dialog.onclick = event => {
  if (event.target.closest('a')) dialog.close();
};
try {
  document.documentElement.classList.toggle('light', localStorage.getItem('robo.theme') === 'light');
} catch {}

function themeIcon() {
  $('#theme').replaceChildren(createElement(document.documentElement.classList.contains('light') ? Moon : Sun));
}
themeIcon();
$('#theme').onclick = () => {
  const light = document.documentElement.classList.toggle('light');
  try {
    localStorage.setItem('robo.theme', light ? 'light' : 'dark');
  } catch {}
  themeIcon();
  viewer?.refresh();
  dashboard?.refresh();
};
for (const block of $$('pre')) {
  const code = block.textContent;
  const copy = document.createElement('button');
  copy.setAttribute('aria-label', 'Copy command');
  copy.append(createElement(Copy));
  copy.onclick = async () => {
    try {
      await navigator.clipboard.writeText(code);
      copy.replaceChildren(createElement(Check));
      setTimeout(() => copy.replaceChildren(createElement(Copy)), 1700);
    } catch {
      window.getSelection().selectAllChildren(block);
    }
  };
  block.append(copy);
}

function explode(value) {
  pressed($('#assembled'), value === 0);
  pressed($('#exploded'), value > 0);
  $('#explosion').value = value;
  $('#explosion-value').textContent = `${Math.round(value * 100)}%`;
  viewer?.explode(value);
}
$('#assembled').onclick = () => explode(0);
$('#exploded').onclick = () => explode(1);
$('#explosion').oninput = event => explode(Number(event.target.value));
$('#orientation').onchange = event => viewer?.orient(event.target.value);
$('#isolate').onclick = () => {
  viewer?.isolate(selected);
  syncPartControls();
};
$('#hide-part').onclick = () => {
  viewer?.toggleVisibility(selected);
  syncPartControls();
};
$('#transparent-part').onclick = () => {
  viewer?.toggleTransparency(selected);
  syncPartControls();
};
$('#restore-parts').onclick = () => {
  viewer?.restoreParts();
  syncPartControls();
};
$$('[data-overlay]').forEach(input => input.onchange = () => viewer?.overlay(input.dataset.overlay, input.checked));

function spin(value) {
  pressed($('#spin'), value);
  viewer?.spin(value);
}
$('#spin').onclick = () => spin($('#spin').getAttribute('aria-pressed') !== 'true');
$('#reset').onclick = () => {
  spin(false);
  viewer?.reset();
};

function fullIcon() {
  const full = main.classList.contains('full') || document.fullscreenElement;
  $('#expand').replaceChildren(createElement(full ? Minimize : Maximize));
  $('#expand').title = full ? 'Exit full screen' : 'Full screen';
  $('#expand').setAttribute('aria-label', $('#expand').title);
}
$('#expand').onclick = async () => {
  if (document.fullscreenElement) return document.exitFullscreen();
  if (!main.classList.contains('full') && main.requestFullscreen) {
    try {
      await main.requestFullscreen();
      return;
    } catch {}
  }
  main.classList.toggle('full');
  fullIcon();
};
document.addEventListener('fullscreenchange', fullIcon);
document.addEventListener('keydown', event => {
  if (event.key === 'Escape') {
    main.classList.remove('full');
    fullIcon();
  }
});
for (const [buttonId, panel] of [['toggle-parts', 'parts'], ['toggle-details', 'details'], ['toggle-sim', 'sim']]) {
  const button = $(`#${buttonId}`);
  button.onclick = () => {
    if (innerWidth <= 800) {
      const active = !main.classList.contains(`mobile-${panel}`);
      for (const name of ['parts', 'details', 'sim']) main.classList.remove(`mobile-${name}`);
      main.classList.toggle(`mobile-${panel}`, active);
      button.setAttribute('aria-expanded', String(active));
    } else {
      const collapsed = main.classList.toggle(`${panel}-collapsed`);
      button.setAttribute('aria-expanded', String(!collapsed));
    }
  };
}
$$('[data-mobile-panel]').forEach(button => button.onclick = () => {
  const panel = button.dataset.mobilePanel;
  if (panel === 'view') {
    for (const name of ['parts', 'details', 'sim']) main.classList.remove(`mobile-${name}`);
  } else $(`#toggle-${panel}`).click();
});
$('#menu-toggle').onclick = () => $('#menu-toggle').setAttribute('aria-expanded', String($('header').classList.toggle('menu-open')));
const docs = $('#documentation');
const docHeadings = [...docs.querySelectorAll('h2')];
for (const [index, heading] of docHeadings.entries()) {
  if (!heading.id) heading.id = heading.closest('[data-doc-section]')?.id ? `${heading.closest('[data-doc-section]').id}-heading` : `setup-${index}`;
  const key = heading.closest('[data-doc-section]')?.id || heading.id;
  for (const nav of [$('#docs-links'), $('#docs-toc-links')]) {
    const link = document.createElement('a');
    link.href = `#documentation/${key}`;
    link.textContent = heading.textContent;
    nav.append(link);
  }
}
$('#docs-search').oninput = event => {
  const query = event.target.value.trim().toLowerCase();
  $$('#docs-links a').forEach((link, index) => {
    const heading = docHeadings[index];
    const body = heading.closest('[data-doc-section]')?.textContent || `${heading.textContent} ${heading.nextElementSibling?.textContent || ''}`;
    link.hidden = !body.toLowerCase().includes(query);
  });
};
let storyChapter = 'assembly';
const heroViewportParent = main;
const storyPreview = $('.story-preview');

function placeProductViewer() {
  const viewport = $('#viewport');
  const useStory = route === 'home' && viewer && innerWidth > 800 && !reduced.matches && $('#product-story').getBoundingClientRect().top < 90 && storyPreview.getBoundingClientRect().bottom > 0;
  const parent = useStory ? storyPreview : heroViewportParent;
  if (viewport.parentElement !== parent) {
    parent.append(viewport);
    storyPreview.classList.toggle('live-model', Boolean(useStory));
    viewer?.productChapter(useStory ? storyChapter : 'assembly');
    viewer?.refresh();
  }
}
window.addEventListener('scroll', placeProductViewer, {
  passive: true
});
window.addEventListener('resize', placeProductViewer);
const chapterImages = {
  assembly: 'poster',
  mechanical: 'drive',
  exploded: 'exploded',
  drive: 'drive',
  perception: 'perception',
  localization: 'perception',
  navigation: 'poster',
  lift: 'lift',
  architecture: 'poster'
};
const chapters = $$('[data-chapter]');
const chapterObserver = new IntersectionObserver(entries => {
  if (route !== 'home') return;
  const visible = entries.filter(entry => entry.isIntersecting).sort((a, b) => b.intersectionRatio - a.intersectionRatio)[0];
  if (!visible) return;
  storyChapter = visible.target.dataset.chapter;
  $('#story-poster').dataset.view = chapterImages[storyChapter];
  if (storyPreview.classList.contains('live-model')) viewer?.productChapter(storyChapter);
  $('#story-preview-caption').textContent = visible.target.querySelector('h2').textContent;
}, {
  rootMargin: '-25% 0px -35% 0px',
  threshold: [0, .25, .5]
});
chapters.forEach(chapter => chapterObserver.observe(chapter));
async function navigate() {
  const version = ++routeVersion;
  const [requested, subroute] = location.hash.slice(1).split('/');
  const next = ['explorer', 'documentation', 'about', 'simulation', 'dashboard'].includes(requested) ? requested : 'home';
  const changed = route !== next;
  route = next;
  if (route !== 'home' && $('#viewport').parentElement !== main) {
    main.append($('#viewport'));
    storyPreview.classList.remove('live-model');
  }
  const sim = route === 'simulation',
    reading = ['documentation', 'about', 'dashboard'].includes(route);
  const dash = route === 'dashboard';
  document.body.classList.toggle('overview', route === 'home');
  document.body.classList.toggle('sim', sim);
  document.body.classList.toggle('reading', reading);
  $('#product-story').hidden = route !== 'home';
  $('#dashboard').hidden = !dash;
  $('#docs-shell').hidden = route !== 'documentation';
  $('#about').hidden = route !== 'about';
  $('#workspace-label').textContent = {
    home: 'Overview',
    explorer: '3D Explorer',
    simulation: 'MuJoCo',
    dashboard: 'Live ROS 2',
    documentation: 'Documentation',
    about: 'About'
  }[route];
  $('header').classList.remove('menu-open');
  $('#menu-toggle').setAttribute('aria-expanded', 'false');
  $$('header nav a').forEach(a => a.hash === '#' + route ? a.setAttribute('aria-current', 'page') : a.removeAttribute('aria-current'));
  if (changed || !subroute) window.scrollTo(0, 0);
  if (route === 'documentation' && subroute) requestAnimationFrame(() => document.getElementById(subroute)?.scrollIntoView({
    block: 'start'
  }));
  if (dash) {
    if (usesRemoteAccess()) {
      if (!remoteAccess) {
        $('#account-bar').hidden = false;
        remoteAccess = createRemoteAccess(enabled => {
          if (enabled) {
            dashboard ??= createDashboard();
            dashboard.setSection(location.hash.split('/')[1] || 'overview');
          }
          dashboard?.setVisible(enabled);
        });
      }
      if (changed || !dashboard) remoteAccess.setVisible(true);
    } else {
      dashboard ??= createDashboard();
      dashboard.setVisible(true);
    }
    dashboard?.setSection(subroute || 'overview');
  } else if (changed) {
    remoteAccess?.setVisible(false);
    dashboard?.setVisible(false);
  }
  if (!sim || changed) physics?.pause();
  if (reading) return;
  try {
    await initializeModel();
  } catch {
    return;
  }
  if (version !== routeVersion) return;
  spin(false);
  explode(0);
  viewer.setMode(sim, physics, route === 'home');
  if (route === 'home') placeProductViewer();
  if (route === 'explorer' && subroute === 'exploded') explode(1);
  if (sim && !physics) {
    try {
      loadingPhysics ??= import('./simulation.js').then(module => module.createSimulation(() => viewer.refresh()));
      physics = await loadingPhysics;
      if (route === 'simulation') viewer.setMode(true, physics, false);
    } catch (error) {
      console.error(error);
      $('#state').textContent = 'Failed to load';
      loadingPhysics = null;
    }
  }
}
window.addEventListener('hashchange', navigate);
navigate();
