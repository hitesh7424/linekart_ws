import { project, units } from './map-camera.js'

// OccupancyGrid rows start at the lower left, in metres relative to the origin pose.
export function drawOccupancy(image, msg) {
  const { width, height, resolution, origin } = msg?.info || {}
  const p = origin?.position, q = origin?.orientation
  if (msg?.header?.frame_id !== 'map' || ![width, height].every(Number.isSafeInteger) ||
      width < 1 || height < 1 || width > 8192 || height > 8192 || width * height > 4_194_304 ||
      ![resolution, p?.x, p?.y, q?.z, q?.w].every(Number.isFinite) || resolution <= 0 ||
      Math.abs(Math.hypot(q.z, q.w) - 1) > 0.01) return
  // rosbridge may encode signed 8-bit arrays as base64.
  let cells = msg.data
  if (typeof cells === 'string') {
    try { cells = Int8Array.from(atob(cells), c => c.charCodeAt(0)) } catch { return }
  }
  if (cells?.length !== width * height) return
  const canvas = document.createElement('canvas')
  canvas.width = width
  canvas.height = height
  const ctx = canvas.getContext('2d')
  const raster = ctx.createImageData(width, height)
  const pixels = new Uint32Array(raster.data.buffer)
  for (let i = 0; i < cells.length; i++) {
    if (cells[i] >= 0) pixels[i] = cells[i] >= 50 ? 0xed69bcff : 0x266bb496
  }
  ctx.putImageData(raster, 0, 0)
  const [x, y] = project([p.x, p.y])
  const yaw = 2 * Math.atan2(q.z, q.w)
  const scale = resolution * units
  image.setAttribute('width', width)
  image.setAttribute('height', height)
  image.setAttribute('transform', `translate(${x} ${y}) rotate(${-yaw * 180 / Math.PI}) scale(${scale} ${-scale})`)
  image.setAttribute('href', canvas.toDataURL())
  const w = width * scale, h = height * scale
  const c = Math.cos(yaw), s = Math.sin(yaw)
  const dx = Math.abs(w * c) + Math.abs(h * s), dy = Math.abs(w * s) + Math.abs(h * c)
  return {
    left: x + (w * c - h * s - dx) / 2 - 12, top: y - (w * s + h * c + dy) / 2 - 12,
    width: dx + 24, height: dy + 24,
  }
}
