import * as T from 'three'
import { cameraSettings } from './model.js'
import { createController, createDetector } from './line-follower.js'

// Only SDF geometry goes into the sensor image. The orbit grid, map and UI are viewer aids.
export function createCamera(cv, refresh) {
  const { frame, width, height, horizontalFov, near, far, frequency } = cameraSettings()
  const verticalFov = 2 * Math.atan((Math.tan(horizontalFov / 2) * height) / width)
  const camera = new T.PerspectiveCamera(T.MathUtils.radToDeg(verticalFov), width / height, near, far)
  // Three cameras look along -Z with +Y up. Gazebo camera links look along +X with +Z up.
  const basis = new T.Quaternion().setFromRotationMatrix(
    new T.Matrix4().makeBasis(new T.Vector3(0, -1, 0), new T.Vector3(0, 0, 1), new T.Vector3(-1, 0, 0)),
  )
  const mount = frame.rotation.clone().multiply(basis)
  const orientation = new T.Quaternion()
  const scene = new T.Scene()
  scene.background = new T.Color(0x92b1cc)
  const sun = new T.DirectionalLight(0xffffff, 1.7)
  sun.position.set(0.5, -0.1, 0.9)
  const world = new T.Group()
  scene.add(world, sun, new T.AmbientLight(0xffffff, 1.55))
  const renderer = new T.WebGLRenderer({ preserveDrawingBuffer: true })
  renderer.setSize(width, height, false)
  const canvas = document.querySelector('#camera')
  document.querySelector('#camera-meta').textContent = `Front · ${width} × ${height}`
  canvas.width = width
  canvas.height = height
  const ctx = canvas.getContext('2d', { willReadFrequently: true })
  const detector = createDetector(cv, width, height)
  const status = document.querySelector('#drive-info')
  let controller,
    center,
    command,
    debug = false

  function overlay() {
    const { top, bottom } = detector
    ctx.lineWidth = 3
    ctx.strokeStyle = '#00c8ff'
    ctx.strokeRect(1.5, top, width - 3, bottom - top)
    ctx.fillStyle = '#c8c8c8'
    ctx.fillRect(Math.floor(width / 2), top, 1, bottom - top)
    ctx.fillStyle = center ? '#00ff00' : '#ff4444'
    if (center) {
      ctx.beginPath()
      ctx.arc(Math.trunc(center.x), Math.trunc(center.y), 8, 0, Math.PI * 2)
      ctx.fill()
    }
    const label = center
      ? `v=${command.linear.toFixed(2)}  w=${command.angular.toFixed(2)}`
      : 'LINE LOST'
    ctx.font = 'bold 23px monospace'
    ctx.strokeStyle = '#111a'
    ctx.strokeText(label, 12, 32)
    ctx.fillText(label, 12, 32)
  }

  const buttons = document.querySelectorAll('#views button')
  for (const button of buttons)
    button.onclick = () => {
      for (const other of buttons) other.setAttribute('aria-pressed', other === button)
      debug = button.dataset.view === 'debug'
      canvas.hidden = button.dataset.view === 'orbit'
      document.querySelector('#viewport').classList.toggle('onboard', !canvas.hidden)
      if (command) {
        ctx.drawImage(renderer.domElement, 0, 0)
        if (debug) overlay()
      }
      refresh()
    }

  return {
    period: 1 / frequency,
    reset(visuals) {
      world.clear()
      // Clones share geometry and materials but stay in absolute world coordinates.
      for (const visual of visuals) world.add(visual.clone())
      controller = createController(width)
      command = null
      ctx.clearRect(0, 0, width, height)
    },
    capture(q, time, maxSpeed) {
      orientation.set(q[4], q[5], q[6], q[3])
      camera.quaternion.copy(orientation).multiply(mount)
      camera.position.set(q[0] * 1000, q[1] * 1000, q[2] * 1000)
      camera.position.add(frame.position.clone().applyQuaternion(orientation))
      renderer.render(scene, camera)
      ctx.drawImage(renderer.domElement, 0, 0)
      center = detector.detect(ctx)
      command = controller(center, time, maxSpeed)
      if (debug) overlay()
      const message = center
        ? 'Tracking line'
        : command.angular
          ? 'Line lost · Searching'
          : 'Line lost · Stopped'
      if (status.textContent !== message) status.textContent = message
      return command
    },
  }
}
