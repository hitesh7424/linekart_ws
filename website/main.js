import {
  createIcons,
  createElement,
  Sun,
  Radio, Plug, CircleStop, House, ShieldAlert, Map, Minus, Plus, Scan, LocateFixed, Navigation2, Gamepad2, MoveUp, RotateCw, MoveDown, Keyboard,
  Moon,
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
  Check,
} from 'lucide'
import { createDashboard } from './dashboard.js'
import { createRemoteAccess, usesRemoteAccess } from './remote-access.js'
import { parts, source } from './model.js'
import { createViewer } from './viewer.js'

const $ = (selector) => document.querySelector(selector)
const dialog = $('dialog')
const list = $('#parts')
const pressed = (el, value) => el.setAttribute('aria-pressed', value)
$('#source').href = URL.createObjectURL(new Blob([source], { type: 'application/xml' }))
$('#total').textContent = String(parts.length).padStart(2, '0')
for (const [index, part] of parts.entries()) {
  const button = document.createElement('button')
  button.innerHTML = '<img alt=""><i data-lucide="chevron-right"></i>'
  button.lastElementChild.before(part.name)
  button.onclick = () => select(index)
  list.append(button)
}
createIcons({
  icons: {
    Sun,
    Radio, Plug, CircleStop, House, ShieldAlert, Map, Minus, Plus, Scan, LocateFixed, Navigation2, Gamepad2, MoveUp, RotateCw, MoveDown, Keyboard,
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
  },
})
let selected = 0,
  viewer

function formatMass(kg) {
  if (!Number.isFinite(kg)) return 'Unspecified'
  return kg >= 1 ? `${kg} kg` : `${Number((kg * 1000).toPrecision(10))} g`
}

function hexColour(rgba) {
  if (!rgba) return null
  const channels = rgba[3] < 1 ? rgba : rgba.slice(0, 3)
  return (
    '#' +
    channels
      .map((n) =>
        Math.round(n * 255)
          .toString(16)
          .padStart(2, '0'),
      )
      .join('')
      .toUpperCase()
  )
}

function showAppearance(visuals) {
  const names = new Set(visuals.map((v) => v.materialName || 'Unspecified'))
  $('#material').textContent = [...names].join(' / ')
  const colours = new Set(visuals.map((v) => hexColour(v.rgba)))
  const field = $('#colour')
  field.replaceChildren()
  for (const hex of colours) {
    const sample = document.createElement('span')
    sample.textContent = hex || 'Unspecified'
    if (hex) sample.style.setProperty('--swatch', hex)
    field.append(sample)
  }
}

function select(index, direct = false) {
  selected = (index + parts.length) % parts.length
  const part = parts[selected]
  Array.from(list.children).forEach((button, i) => pressed(button, i === selected))
  $('#details h2').textContent = part.name
  $('#details p').textContent = part.description
  $('#link-name').textContent = part.id
  $('#dimensions').textContent = part.dimensions
  $('#joint').textContent = part.joint[0].toUpperCase() + part.joint.slice(1)
  $('#mass').textContent = formatMass(part.mass)
  showAppearance(part.visuals)
  viewer?.select(selected, direct)
}
select(0)
$('#previous').onclick = () => select(selected - 1)
$('#next').onclick = () => select(selected + 1)
$('#workspace').onclick = () => dialog.showModal()
$('#close').onclick = () => dialog.close()
dialog.onclick = (e) => {
  if (e.target.closest('a')) dialog.close()
}
$('#theme').onclick = () => {
  const light = document.documentElement.classList.toggle('light')
  $('#theme').replaceChildren(createElement(light ? Moon : Sun))
  viewer?.refresh()
}
for (const block of document.querySelectorAll('pre')) {
  const code = block.textContent
  const copy = document.createElement('button')
  copy.setAttribute('aria-label', 'Copy command')
  copy.append(createElement(Copy))
  copy.onclick = async () => {
    try {
      await navigator.clipboard.writeText(code)
      copy.replaceChildren(createElement(Check))
      setTimeout(() => copy.replaceChildren(createElement(Copy)), 1700)
    } catch {
      window.getSelection().selectAllChildren(block)
    }
  }
  block.append(copy)
}
function explode(value) {
  pressed($('#assembled'), !value)
  pressed($('#exploded'), value)
  viewer?.explode(value)
}
$('#assembled').onclick = () => explode(false)
$('#exploded').onclick = () => explode(true)
function spin(value) {
  pressed($('#spin'), value)
  viewer?.spin(value)
}
$('#spin').onclick = () => spin($('#spin').getAttribute('aria-pressed') !== 'true')
$('#reset').onclick = () => {
  spin(false)
  viewer?.reset()
}
const main = $('main')
function fullIcon() {
  const full = main.classList.contains('full') || document.fullscreenElement
  $('#expand').replaceChildren(createElement(full ? Minimize : Maximize))
  $('#expand').title = full ? 'Exit full screen' : 'Full screen'
  $('#expand').setAttribute('aria-label', $('#expand').title)
}
$('#expand').onclick = async () => {
  if (document.fullscreenElement) return document.exitFullscreen()
  if (!main.classList.contains('full') && main.requestFullscreen) {
    try {
      await main.requestFullscreen()
      return
    } catch {
      /* use viewport mode */
    }
  }
  main.classList.toggle('full')
  fullIcon()
}
document.addEventListener('fullscreenchange', fullIcon)
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape') {
    main.classList.remove('full')
    fullIcon()
  }
})

let physics, loading, dashboard, remoteAccess
async function navigate() {
  const route = ['documentation', 'about', 'simulation', 'dashboard'].includes(location.hash.slice(1))
    ? location.hash.slice(1)
    : 'home'
  const sim = route === 'simulation'
  const reading = ['documentation', 'about'].includes(route)
  const dashboardRoute = route === 'dashboard'
  $('#dashboard').hidden = !dashboardRoute
  $('.system span').hidden = dashboardRoute
  if (usesRemoteAccess()) {
    if (dashboardRoute && !remoteAccess) {
      $('#account-bar').hidden = false
      remoteAccess = createRemoteAccess(enabled => {
        if (enabled) dashboard ??= createDashboard()
        dashboard?.setVisible(enabled)
      })
    }
    remoteAccess?.setVisible(dashboardRoute)
  } else {
    if (dashboardRoute) dashboard ??= createDashboard()
    dashboard?.setVisible(dashboardRoute)
  }
  document.body.classList.toggle('sim', sim)
  document.body.classList.toggle('reading', reading || dashboardRoute)
  for (const a of document.querySelectorAll('nav a')) {
    if (a.hash === '#' + route) a.setAttribute('aria-current', 'page')
    else a.removeAttribute('aria-current')
  }
  for (const article of document.querySelectorAll('article')) article.hidden = article.id !== route
  window.scrollTo(0, 0)
  physics?.pause()
  if (reading || dashboardRoute) return
  if (!viewer) {
    try {
      viewer = createViewer(select)
    } catch (error) {
      console.error(error)
      $('#tag').textContent = 'Unable to display model. ' + error.message
      $('#tag').style.cssText = 'left:10%;top:50%;white-space:normal'
      return
    }
  }
  spin(false)
  explode(false)
  viewer.setMode(sim, physics)
  if (sim && !physics) {
    try {
      loading ??= import('./simulation.js').then((m) => m.createSimulation(() => viewer.refresh()))
      physics = await loading
      if (document.body.classList.contains('sim')) viewer.setMode(true, physics)
    } catch (error) {
      console.error(error)
      $('#state').textContent = 'Failed to load'
      loading = null
    }
  }
}
window.addEventListener('hashchange', navigate)
navigate()
