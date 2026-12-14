import { Euler } from 'three'
import factory from 'virtual:factory'
import { mapShapes } from './worlds.js'
import { project, units } from './map-camera.js'

const stations = {
  raw: ['raw_material', 'Materials'], asm: ['assembly', 'Assembly'],
  qc: ['quality_check', 'Quality'], dock: ['loading_dock', 'Dock'],
  pkg: ['packaging', 'Pack'], maint: ['maintenance', 'Maint.'],
  chg: ['charging', 'Charge'], fin: ['finished_goods', 'Finished goods'],
}

// Construct only known SVG elements. SDF markup is never inserted into the page.
function add(parent, tag, attrs) {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag)
  for (const [key, value] of Object.entries(attrs)) el.setAttribute(key, value)
  parent.append(el)
  return el
}

function footprint({ name, model, type, position, rotation, size }) {
  const [x, y] = project([position.x, position.y])
  const { x: roll, y: pitch, z: yaw } = new Euler().setFromQuaternion(rotation, 'ZYX')
  // Include the projected height of tilted boxes (e.g. the ramps).
  const [w, d, h] = size.map(n => n * units)
  const width = Math.abs(w * Math.cos(pitch)) +
    Math.abs(Math.sin(pitch)) * (Math.abs(d * Math.sin(roll)) + Math.abs(h * Math.cos(roll)))
  const height = Math.abs(d * Math.cos(roll)) + Math.abs(h * Math.sin(roll))
  const cos = Math.cos(yaw), sin = Math.sin(yaw)
  const dx = (width * Math.abs(cos) + height * Math.abs(sin)) / 2
  const dy = (width * Math.abs(sin) + height * Math.abs(cos)) / 2
  return {
    x, y, width, height, dx, dy, cos, sin, name, model, type,
    angle: -yaw * 180 / Math.PI,
    transform: `translate(${x} ${y}) rotate(${-yaw * 180 / Math.PI})`,
  }
}

function bounds(shapes) {
  if (!shapes.length) return { left: 0, top: 0, width: 720, height: 458 }
  let left = Infinity, top = Infinity, right = -Infinity, bottom = -Infinity
  for (const { x, y, dx, dy } of shapes) {
    left = Math.min(left, x - dx)
    right = Math.max(right, x + dx)
    top = Math.min(top, y - dy)
    bottom = Math.max(bottom, y + dy)
  }
  return { left: left - 12, top: top - 12, width: right - left + 24, height: bottom - top + 24 }
}

function onStrip([x, y], strip) {
  const dx = x - strip.x, dy = y - strip.y
  return Math.abs(dx * strip.cos - dy * strip.sin) <= strip.width / 2 &&
    Math.abs(dx * strip.sin + dy * strip.cos) <= strip.height / 2
}

// Each direct hop must lie along a guide strip, including both ends. A name
// match alone would accept old versions of the factory with different lanes.
function drawGraph(layer, strips) {
  const { nodes, nextHop } = factory
  const edges = []
  for (const [id, hops] of Object.entries(nextHop)) {
    const from = project(nodes[id])
    for (const next of new Set(Object.values(hops))) {
      const to = project(nodes[next])
      if (!strips.some(strip => onStrip(from, strip) && onStrip(to, strip))) return false
      if (nextHop[next][id] !== id) edges.push([from, to])
    }
  }
  for (const [[x, y], [u, v]] of edges) {
    if (Math.hypot(u - x, v - y) < 55) continue
    const angle = Math.atan2(v - y, u - x) * 180 / Math.PI
    add(layer, 'use', { href: '#arrow', transform: `translate(${(x + u) / 2} ${(y + v) / 2}) rotate(${angle})` })
  }
  return true
}

function drawZone(zones, labels, key, sides, routable) {
  const [station, label] = stations[key]
  const { n, s, e, w } = sides
  if (!n || !s || !e || !w) return
  const width = e.x - w.x, height = s.y - n.y
  if (width <= 0 || height <= 0) return
  const zone = add(zones, 'rect', { x: w.x, y: n.y, width, height, rx: 4 })
  if (routable) zone.dataset.station = station
  const vertical = height > width
  const x = vertical ? e.x - 10 : (w.x + e.x) / 2
  const y = vertical ? (n.y + s.y) / 2 : s.y - 7
  add(labels, 'text', { x, y, transform: vertical ? `rotate(-90 ${x} ${y})` : '' }).textContent = label.toUpperCase()
}

export function drawWorld(svg, xml) {
  const shapes = xml ? mapShapes(xml).map(footprint) : []
  const view = bounds(shapes)
  const layout = svg.querySelector('#world-layout')
  layout.replaceChildren()
  const zones = add(layout, 'g', { id: 'station-zones' })
  const items = add(layout, 'g', { 'pointer-events': 'none' })
  const labels = add(layout, 'g', { class: 'labels', 'pointer-events': 'none' })
  const borders = {}, strips = []
  for (const shape of shapes) {
    const { name, model, type, x, y, width, height, transform, angle } = shape
    const zone = /^z_(\w+)_([nsew])_vis$/.exec(name)
    if (zone && Object.hasOwn(stations, zone[1]) && angle === 0) {
      borders[zone[1]] ??= {}
      borders[zone[1]][zone[2]] = shape
      continue
    }
    if (/^chg_pad_/.test(name)) {
      add(items, 'use', { href: '#dock', x, y })
      continue
    }
    const group = add(items, 'g', { transform, 'data-shape': name })
    const rect = { x: -width / 2, y: -height / 2, width, height }
    if (type !== 'box') {
      add(group, 'ellipse', { rx: width / 2, ry: height / 2, class: 'pillar' })
    } else if (/track|agv_line/.test(model) && !/^chg_ped_/.test(name)) {
      const edge = /_s[LR]_|^safe[LR]_/.test(name)
      if (!edge) {
        strips.push(shape)
        add(group, 'rect', { ...rect, class: 'lane-bed', rx: 1 })
      }
      add(group, 'rect', { ...rect, class: edge ? 'lane-edge' : 'lane' })
    } else if (/rack/.test(name)) {
      add(group, 'use', { href: '#rack', transform: `translate(${rect.x} ${rect.y}) scale(${width / 44} ${height / 28})` })
    } else {
      const kind = model.includes('walls') ? 'wall' : name.includes('forklift') ? 'forklift' : 'equipment'
      add(group, 'rect', { ...rect, class: kind, rx: 1 })
    }
  }
  const routable = drawGraph(items, strips)
  for (const [key, sides] of Object.entries(borders)) drawZone(zones, labels, key, sides, routable)
  const grid = svg.querySelector('.grid')
  grid.setAttribute('x', view.left - 4 * view.width)
  grid.setAttribute('y', view.top - 4 * view.height)
  grid.setAttribute('width', view.width * 9)
  grid.setAttribute('height', view.height * 9)
  return { view, routable }
}
