// The factory drawing uses 40 SVG units per metre, with ROS +Y pointing up.
export const units = 40
const origin = [340, 160]
export const project = ([x, y]) => [origin[0] + units * x, origin[1] - units * y]
const unproject = ({ x, y }) => [(x - origin[0]) / units, (origin[1] - y) / units]
const clamp = (v, min, max) => Math.max(min, Math.min(max, v))
const $ = selector => document.querySelector(selector)

export function createCamera(svg, pick, selectMarker, renderMarkers) {
  const follow = $('#follow')
  const cursor = $('#cursor-xy')
  const tip = matchMedia('(pointer: coarse)').matches ? 'Drag to pan · Pinch to zoom' : 'Drag to pan · Scroll to zoom'
  const pointers = new Map()
  let bounds = { left: 0, top: 0, width: 720, height: 458 }
  let zoom = 1, cx = 360, cy = 229, tracking = false, selected, gesture, hover, scale

  function local({ clientX, clientY }) {
    return new DOMPoint(clientX, clientY).matrixTransform(svg.getScreenCTM().inverse())
  }

  function coordinates() {
    if (!hover) {
      cursor.textContent = tracking ? 'Following ' + selected.id.toUpperCase() : tip
      return
    }
    const [x, y] = unproject(local(hover))
    cursor.textContent = 'X ' + x.toFixed(2) + '   Y ' + y.toFixed(2) + ' m'
  }

  function draw() {
    if (tracking && selected.pose) [cx, cy] = project([selected.pose.x, selected.pose.y])
    const width = bounds.width / zoom, height = bounds.height / zoom
    const box = [cx - width / 2, cy - height / 2, width, height].join(' ')
    if (box !== svg.getAttribute('viewBox')) svg.setAttribute('viewBox', box)
    scale = svg.getScreenCTM()?.a
    if (!scale) return
    const minLength = 32 / (units * scale)
    const step = 10 ** Math.floor(Math.log10(minLength))
    const length = Number(([1, 2, 5, 10].find(m => m * step >= minLength) * step).toPrecision(3))
    $('#scale').textContent = length + ' m'
    $('#scale').style.width = length * units * scale + 'px'
    $('#zoom-level').textContent = Number(zoom.toFixed(1)) + '×'
    $('#zoom-in').disabled = zoom >= 8
    $('#zoom-out').disabled = zoom <= 1
    follow.setAttribute('aria-pressed', tracking)
    follow.title = (tracking ? 'Stop following ' : 'Follow ') + selected.id.toUpperCase()
    follow.querySelector('span').textContent = tracking ? 'Following' : 'Follow'
    follow.setAttribute('aria-label', follow.title)
    coordinates()
    renderMarkers(scale)
  }

  function move(x, y, level) {
    tracking = false
    zoom = level
    cx = clamp(x, bounds.left, bounds.left + bounds.width)
    cy = clamp(y, bounds.top, bounds.top + bounds.height)
    draw()
  }

  function fit() {
    move(bounds.left + bounds.width / 2, bounds.top + bounds.height / 2, 1)
  }

  function zoomBy(factor) {
    zoom = clamp(zoom * factor, 1, 8)
    if (zoom === 1) fit()
    else draw()
  }
  $('#zoom-in').onclick = () => zoomBy(1.5)
  $('#zoom-out').onclick = () => zoomBy(1 / 1.5)
  $('#zoom-reset').onclick = fit
  follow.onclick = () => {
    tracking = !tracking
    if (tracking) zoom = Math.max(zoom, 2)
    draw()
  }

  svg.addEventListener('wheel', event => {
    event.preventDefault()
    const delta = event.deltaY * (event.deltaMode ? 16 : 1)
    const level = clamp(zoom * Math.exp(-delta * 0.002), 1, 8)
    if (level === zoom) return
    if (level === 1) return fit()
    const { x, y } = local(event)
    move(x + (cx - x) * zoom / level, y + (cy - y) * zoom / level, level)
  }, { passive: false })

  // Anchor the world point under the gesture's midpoint, including during pinch.
  function midpoint() {
    const [a, b = a] = pointers.values()
    return {
      clientX: (a.clientX + b.clientX) / 2,
      clientY: (a.clientY + b.clientY) / 2,
      span: Math.max(1, Math.hypot(a.clientX - b.clientX, a.clientY - b.clientY)),
    }
  }

  function begin(tap) {
    const point = midpoint()
    gesture = { point, anchor: local(point), zoom, tap }
  }

  svg.onpointerdown = event => {
    if (event.button !== 0 || pointers.size >= 2) return
    pointers.set(event.pointerId, event)
    svg.setPointerCapture(event.pointerId)
    begin(pointers.size === 1 ? event.target : null)
  }
  svg.onpointermove = event => {
    hover = event.pointerType === 'mouse' ? event : null
    if (!pointers.has(event.pointerId)) return coordinates()
    pointers.set(event.pointerId, event)
    const point = midpoint(), start = gesture.point
    if (gesture.tap && Math.hypot(point.clientX - start.clientX, point.clientY - start.clientY) < 5) return
    gesture.tap = null
    svg.classList.add('dragging')
    const level = clamp(gesture.zoom * point.span / start.span, 1, 8)
    const current = local(point)
    move(gesture.anchor.x - (current.x - cx) * zoom / level,
      gesture.anchor.y - (current.y - cy) * zoom / level, level)
  }
  svg.onpointerleave = () => { hover = null; coordinates() }
  svg.onpointerup = svg.onpointercancel = svg.onlostpointercapture = event => {
    if (!pointers.delete(event.pointerId)) return
    if (pointers.size) return begin(null)
    svg.classList.remove('dragging')
    if (event.type !== 'pointerup' || !gesture.tap ||
      Math.hypot(event.clientX - gesture.point.clientX, event.clientY - gesture.point.clientY) >= 5) return
    const marker = gesture.tap.closest('#markers > g')
    if (marker) return selectMarker(marker)
    const point = local(event)
    if (point.x < bounds.left + 12 || point.x > bounds.left + bounds.width - 12 ||
        point.y < bounds.top + 12 || point.y > bounds.top + bounds.height - 12) return
    pick(...unproject(point), gesture.tap.dataset.station)
  }

  for (const input of document.querySelectorAll('[data-layer]')) {
    input.onchange = () => svg.classList.toggle('hide-' + input.dataset.layer, !input.checked)
  }
  new ResizeObserver(draw).observe(svg)
  return {
    setBounds(next) {
      bounds = next
      pointers.clear()
      svg.classList.remove('dragging')
      if (selected) fit()
      else {
        cx = bounds.left + bounds.width / 2
        cy = bounds.top + bounds.height / 2
      }
    },
    update(robot) {
      const changed = selected !== robot
      selected = robot
      const lost = tracking && !selected.pose
      if (!selected.pose) tracking = false
      follow.disabled = !selected.pose
      if (changed && zoom > 1 && robot.pose) [cx, cy] = project([robot.pose.x, robot.pose.y])
      if (tracking || lost || changed || !scale) draw()
      else renderMarkers(scale)
    },
  }
}
