const svgNS = 'http://www.w3.org/2000/svg'

function element(tag, attrs, label) {
  const node = document.createElementNS(svgNS, tag)
  for (const [name, value] of Object.entries(attrs)) node.setAttribute(name, value)
  if (label) node.textContent = label
  return node
}

export function validRanges(message) {
  if (!Array.isArray(message?.ranges)) return []
  return message.ranges.filter(r => Number.isFinite(r) && r >= message.range_min && r <= message.range_max)
}

export function createScanMap(svg) {
  for (let r = 1; r <= 4; r++) {
    svg.append(element('circle', { r, class: 'scan-ring' }))
    svg.append(element('text', { x: .06, y: -r + .17, class: 'scan-label' }, r + ' m'))
  }
  svg.append(element('path', { d: 'M-4 0H4 M0 -4V4', class: 'scan-axis' }))
  const returns = element('g', { class: 'scan-points' })
  svg.append(returns)
  // +X (forward) points up, +Y (robot left) points left.
  svg.append(element('path', { d: 'M-.121 .125 V-.125 H-.042 L0 -.156 .042 -.125 H.121 V.125 Z', class: 'map-robot' }))
  return message => {
    returns.replaceChildren()
    if (!message || !Array.isArray(message.ranges) || !Number.isFinite(message.angle_min) ||
        !Number.isFinite(message.angle_increment)) return
    const points = []
    for (const [i, range] of message.ranges.entries()) {
      if (!Number.isFinite(range) || range < message.range_min || range > message.range_max || range > 4) continue
      const angle = message.angle_min + i * message.angle_increment
      points.push(element('circle', { cx: -range * Math.sin(angle), cy: -range * Math.cos(angle), r: .024 }))
    }
    returns.append(...points)
  }
}
