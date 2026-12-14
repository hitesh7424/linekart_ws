import { createCamera, project } from './map-camera.js'
import { plannedPath } from './navigation.js'
import { drawWorld } from './world-layout.js'
import { drawOccupancy } from './occupancy.js'
import floor from './floor.svg?raw'
import { robots } from './fleet.js'

// One perspective illustration, with a matching fleet color on the chassis.
const cart = `<svg class="cart" viewBox="0 0 104 80" aria-hidden="true">
  <path d="M4 51L37 70L101 37L68 20Z" fill="#000" opacity=".35"/>
  <ellipse cx="33" cy="32" rx="11" ry="15" transform="rotate(-18 33 32)" fill="#252c34" stroke="#59626b"/>
  <path d="M6 41V53L38 70V57Z" fill="currentColor"/>
  <path d="M38 57V70L96 40V28Z" fill="currentColor"/>
  <path d="M38 57V70L96 40V28Z" opacity=".45"/>
  <path d="M6 41L38 57L96 28L64 12Z" fill="currentColor" stroke="currentColor" stroke-linejoin="round"/>
  <path d="M6 41L38 57L96 28L64 12Z" fill="#fff" opacity=".2"/>
  <path d="M19 45L66 21L79 28L32 52Z" fill="#151921" opacity=".19"/>
  <path d="M50 29L62 23L73 28L61 35Z" fill="#323942"/>
  <path d="M50 29V32L61 38L73 31V28L61 34Z" fill="#141820"/>
  <path d="M8 36L18 31L30 37L20 43Z" fill="#8b949d"/>
  <path d="M8 36V46L20 52L30 47V37L20 42Z" fill="#333b46"/>
  <path d="M8 36V46L20 52V42Z" fill="#131820"/>
  <circle cx="14" cy="44" r="3" fill="#70cef8"/>
  <path d="M13 54L31 63" stroke="#171c25" stroke-width="3"/>
  <g transform="translate(71 54) rotate(-20)">
    <rect x="-15" y="-18" width="22" height="32" rx="10" fill="#20242b" stroke="#525b65"/>
    <ellipse cx="0" cy="0" rx="12" ry="16" fill="#14171c" stroke="#49515a" stroke-width="2"/>
    <ellipse rx="9" ry="13" stroke="#3d4752" stroke-width="3" stroke-dasharray="2 3"/>
    <ellipse rx="5" ry="7" fill="#68727c"/><ellipse rx="3" ry="5" fill="#222831"/>
  </g>
</svg>`

export function createMap(select, pick) {
  const map = document.querySelector('#floor')
  map.innerHTML = floor
  const svg = map.firstElementChild
  const markers = svg.querySelector('#markers')
  const route = svg.querySelector('#goal-route')
  const pin = svg.querySelector('#goal-pin')
  const trails = svg.querySelector('#trails')
  const otherRoutes = svg.querySelector('#other-routes')
  const occupancy = svg.querySelector('#occupancy')
  let selected, goal, middle, routable
  for (const robot of robots) {
    const label = robot.id.toUpperCase()
    const button = document.createElement('button')
    button.id = robot.id
    button.style.setProperty('--bot', robot.color)
    button.innerHTML = cart + `<span><b>${label}</b><span class="bot-status"></span></span>
      <span class="charge"><i></i><span></span></span>`
    button.onclick = () => select(robot)
    document.querySelector('#robot-list').append(button)
    const marker = document.createElementNS(svg.namespaceURI, 'g')
    marker.setAttribute('role', 'button')
    marker.setAttribute('tabindex', '0')
    marker.setAttribute('aria-label', 'Select ' + label)
    marker.style.color = robot.color
    marker.innerHTML = `<circle class="halo" r="30" fill="currentColor" opacity=".1"/>
      <circle class="focus-ring" r="23" fill="none" stroke="currentColor" stroke-dasharray="5 4"/>
      <circle r="15" fill="#101820" stroke="currentColor" stroke-width="2.5"/>
      <path d="M10 0L-6 -7L-3 0L-6 7Z" fill="currentColor"/>
      <g class="map-label"><rect x="-23" y="-44" width="46" height="21" rx="5" fill="#0e1219" stroke="currentColor"/>
      <text y="-29" fill="currentColor" text-anchor="middle" font-family="Plex,monospace" font-size="14">${label}</text></g>`
    const trail = document.createElementNS(svg.namespaceURI, 'polyline')
    trail.setAttribute('stroke', robot.color)
    trails.append(trail)
    const plan = trail.cloneNode()
    otherRoutes.append(plan)
    marker.onclick = e => { if (!e.detail) select(robot) }
    marker.onkeydown = e => {
      if (e.key === 'Enter' || e.key === ' ') {
        e.preventDefault()
        select(robot)
      }
    }
    markers.append(marker)
    Object.assign(robot, { button, marker, trail, plan })
  }

  function renderMarkers(scale) {
    // Keep the exact pose at the centre of the symbol at every magnification.
    const size = Math.min(1.35, Math.max(0.85, scale)) / scale
    if (goal) pin.setAttribute('transform', `translate(${project(goal)}) scale(${size})`)
    for (const { marker, pose, id } of robots) {
      marker.style.display = pose ? '' : 'none'
      if (!pose) continue
      const [x, y] = project([pose.x, pose.y])
      marker.setAttribute('aria-pressed', id === selected.id)
      marker.setAttribute('transform', `translate(${x} ${y}) scale(${size})`)
      marker.querySelector('path').setAttribute('transform', `rotate(${-pose.yaw * 180 / Math.PI})`)
      marker.querySelector('.map-label').setAttribute('transform', y > middle ? 'translate(0 67)' : '')
    }
  }

  const camera = createCamera(svg, pick, marker => select(robots.find(r => r.marker === marker)), renderMarkers)
  return {
    setGrid(msg, fit) {
      const view = drawOccupancy(occupancy, msg)
      if (!view) return false
      if (fit) {
        middle = view.top + view.height / 2
        camera.setBounds(view)
      }
      return true
    },
    setWorld(xml) {
      occupancy.removeAttribute('href')
      const layout = drawWorld(svg, xml)
      middle = layout.view.top + layout.view.height / 2
      routable = layout.routable
      for (const r of robots) r.trail.points.clear()
      camera.setBounds(layout.view)
      return routable
    },
    render(robot, navigation) {
      selected = robot
      svg.style.setProperty('--bot', selected.color)
      route.setAttribute('points', navigation.path.map(project).join(' '))
      route.setAttribute('stroke-dasharray', navigation.preview ? '7 6' : 'none')
      goal = navigation.pin
      pin.style.display = goal ? '' : 'none'
      for (const r of robots) {
        const path = !routable || r === selected || !r.pose ? [] : plannedPath(r)
        r.plan.setAttribute('points', path.map(project).join(' '))
        const points = r.trail.points
        if (!r.pose) {
          points.clear()
          continue
        }
        const [x, y] = project([r.pose.x, r.pose.y])
        if (points.length) {
          const last = points.getItem(points.length - 1)
          const distance = Math.hypot(x - last.x, y - last.y)
          if (distance < 1) continue
          // A jump of more than a metre between samples starts a new trail.
          if (distance > 40) points.clear()
        }
        const point = svg.createSVGPoint()
        Object.assign(point, { x, y })
        points.appendItem(point)
        if (points.length > 120) points.removeItem(0)
      }
      camera.update(robot)
    },
  }
}
