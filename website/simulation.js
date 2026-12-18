import * as T from 'three'
import loadMujoco from '@mujoco/mujoco'
import { parts, driveGeometry, cameraSettings } from './model.js'
import emptyWorld from '../src/common/robo_gazebo/worlds/empty.sdf?raw'

const $ = selector => document.querySelector(selector)
const wheels = ['left_wheel_link', 'right_wheel_link'].map(id => parts.find(p => p.id === id))
const plate = parts.find(p => p.id === 'top_plate_link')
const { radius, separation } = driveGeometry
const metres = pos => pos.toArray().map(n => n / 1000).join(' ')
const world = new DOMParser().parseFromString(emptyWorld, 'application/xml')
const timestep = Number(world.querySelector('max_step_size').textContent)

// Primitive collision proxies use the real axle, wheel and caster locations.
// The visible assembly uses the full CAD meshes from the URDF.
const fixedMass = parts.filter(p => !wheels.includes(p) && p !== plate).reduce((sum, p) => sum + p.mass, 0)
const modelXML = `<mujoco model="robo">
  <option timestep="${timestep}" integrator="implicitfast"/>
  <default><geom condim="3" solref="0.006 1"/></default>
  <worldbody>
    <geom type="plane" size="50 50 0.1" friction="1 0.001 0.001"/>
    <body name="robo" pos="0 0 0.002">
      <freejoint/>
      <geom type="box" size=".125 .085 .045" pos="0 0 .075" mass="${fixedMass}" />
      <geom type="sphere" size=".011" pos=".1035 0 .012" mass=".007" friction=".01 .001 .001"/>
      <geom type="sphere" size=".011" pos="-.1035 0 .012" mass=".007" friction=".01 .001 .001"/>
      ${wheels.map(p => `<body pos="${metres(p.position)}">
        <joint name="${p.id}" type="hinge" axis="0 1 0" armature=".00015"/>
        <geom type="cylinder" zaxis="0 1 0" size="${radius} .0125" mass="${p.mass}" friction="1 .001 .001"/>
      </body>`).join('')}
      <body pos="0 0 .105">
        <joint name="lift" type="slide" axis="0 0 1" range="0 .045" damping="1"/>
        <geom type="cylinder" size=".1 .0075" mass="${plate.mass}" contype="0" conaffinity="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    ${wheels.map(p => `<velocity joint="${p.id}" kv=".18" forcerange="-1 1"/>`).join('')}
    <position joint="lift" kp="100" ctrlrange="0 .045"/>
  </actuator>
</mujoco>`

const directions = {
  KeyW: 'forward', ArrowUp: 'forward', KeyS: 'back', ArrowDown: 'back',
  KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right',
}

export async function createSimulation(refresh) {
  const mj = await loadMujoco()
  const model = mj.MjModel.from_xml_string(modelXML)
  const data = new mj.MjData(model)
  const worldOffset = new T.Vector3()
  const play = $('#play'), reset = $('#restart'), speed = $('#throttle'), lift = $('#sim-lift')
  const buttons = [...document.querySelectorAll('[data-sim-drive]')]
  let running = false, held, elapsed = 0, distance = 0
  let eye = 'orbit', sensorRenderer, sensorCamera, sensorScene, mount, frame
  const canvas = $('#camera')

  function command() {
    const direction = held?.direction
    const linear = direction === 'forward' ? +speed.value : direction === 'back' ? -speed.value : 0
    const angular = direction === 'left' ? 1 : direction === 'right' ? -1 : 0
    data.ctrl[0] = (linear - angular * separation / 2) / radius
    data.ctrl[1] = (linear + angular * separation / 2) / radius
    data.ctrl[2] = +lift.value / 1000
  }

  function release() {
    held = undefined
    for (const button of buttons) button.classList.remove('active')
    command()
  }

  function press(direction, input) {
    if (!running || held) return
    held = { direction, input }
    buttons.find(button => button.dataset.simDrive === direction).classList.add('active')
    command()
  }

  function pause() {
    running = false
    release()
    play.textContent = data.time ? 'Resume simulation' : 'Start simulation'
    $('#state').textContent = data.time ? 'Paused' : 'Ready'
    buttons.forEach(button => button.disabled = true)
    refresh()
  }

  function restart() {
    mj.mj_resetData(model, data)
    mj.mj_forward(model, data)
    distance = elapsed = 0
    lift.value = 0
    lift.oninput()
    pause()
  }

  speed.oninput = () => {
    $('#target').textContent = (+speed.value).toFixed(2) + ' m/s'
    command()
  }
  lift.oninput = () => {
    $('#sim-lift-value').textContent = lift.value + ' mm'
    command()
  }
  for (const button of buttons) {
    button.onpointerdown = event => {
      event.preventDefault()
      button.setPointerCapture(event.pointerId)
      press(button.dataset.simDrive, event.pointerId)
    }
    button.onpointerup = button.onpointercancel = button.onlostpointercapture = event => {
      if (held?.input === event.pointerId) release()
    }
  }
  window.addEventListener('keydown', event => {
    if (!document.body.classList.contains('sim') || event.target.closest('input, select, textarea')) return
    if (event.code === 'Escape') { pause(); return }
    if (!directions[event.code]) return
    event.preventDefault()
    if (!event.repeat) press(directions[event.code], event.code)
  })
  window.addEventListener('keyup', event => { if (held?.input === event.code) release() })
  window.addEventListener('blur', pause)
  document.addEventListener('visibilitychange', () => { if (document.hidden) pause() })

  function showEye(next) {
    eye = next
    canvas.hidden = eye === 'orbit'
    $('#viewport').classList.toggle('onboard', !canvas.hidden)
    for (const button of document.querySelectorAll('#views button')) {
      button.setAttribute('aria-pressed', button.dataset.view === eye)
    }
    if (eye !== 'orbit') {
      if (!sensorRenderer) {
        sensorRenderer = new T.WebGLRenderer({ preserveDrawingBuffer: true })
        sensorScene = new T.Scene()
        sensorScene.background = new T.Color(0x9eb4c6)
        const ground = new T.Mesh(new T.PlaneGeometry(100000, 100000), new T.MeshBasicMaterial({ color: 0xc5c8c9 }))
        sensorScene.add(ground)
        const grid = new T.GridHelper(10000, 50, 0x6a777c, 0x9aa6aa)
        grid.rotation.x = Math.PI / 2
        grid.position.z = .1
        sensorScene.add(grid)
      }
      const config = cameraSettings(eye)
      frame = config.frame
      const verticalFov = 2 * Math.atan(Math.tan(config.horizontalFov / 2) * config.height / config.width)
      sensorCamera = new T.PerspectiveCamera(T.MathUtils.radToDeg(verticalFov), config.width / config.height, config.near, config.far)
      mount = frame.rotation.clone().multiply(new T.Quaternion().setFromRotationMatrix(
        new T.Matrix4().makeBasis(new T.Vector3(0, -1, 0), new T.Vector3(0, 0, 1), new T.Vector3(-1, 0, 0)),
      ))
      canvas.width = config.width
      canvas.height = config.height
      sensorRenderer.setSize(config.width, config.height, false)
      $('#camera-meta').textContent = `${eye === 'left' ? 'Left' : 'Right'} · ${config.width} × ${config.height}`
    }
    refresh()
  }

  for (const button of document.querySelectorAll('#views button')) {
    button.onclick = () => showEye(button.dataset.view)
  }

  play.onclick = () => {
    if (running) return pause()
    running = true
    play.textContent = 'Pause simulation'
    $('#state').textContent = 'Running'
    buttons.forEach(button => button.disabled = false)
    refresh()
  }
  reset.onclick = restart
  play.disabled = reset.disabled = speed.disabled = lift.disabled = false
  speed.oninput()
  restart()

  return {
    worldOffset, pause,
    floorZ: 0,
    get running() { return running },
    update(dt, robot, links) {
      if (running) {
        elapsed += dt
        while (elapsed >= timestep) {
          mj.mj_step(model, data)
          distance += Math.hypot(data.qvel[0], data.qvel[1]) * timestep
          elapsed -= timestep
        }
      }
      const q = data.qpos
      worldOffset.set(-q[0] * 1000, -q[1] * 1000, 0)
      robot.position.set(0, 0, q[2] * 1000)
      robot.quaternion.set(q[4], q[5], q[6], q[3])
      wheels.forEach((part, i) => {
        const wheel = links[parts.indexOf(part)]
        wheel.quaternion.copy(part.rotation)
        wheel.rotateOnAxis(part.axis, q[7 + i])
      })
      links[parts.indexOf(plate)].position.copy(plate.position).addScaledVector(plate.axis, q[9] * 1000)
      if (eye !== 'orbit' && sensorCamera) {
        sensorCamera.quaternion.copy(robot.quaternion).multiply(mount)
        sensorCamera.position.set(q[0] * 1000, q[1] * 1000, q[2] * 1000)
        sensorCamera.position.add(frame.position.clone().applyQuaternion(robot.quaternion))
        sensorRenderer.render(sensorScene, sensorCamera)
        canvas.getContext('2d').drawImage(sensorRenderer.domElement, 0, 0)
      }
      $('#sim-lift-actual').textContent = (data.qpos[9] * 1000).toFixed(1) + ' mm'
      $('#time').textContent = data.time.toFixed(2) + ' s'
      $('#distance').textContent = distance.toFixed(2) + ' m'
      $('#speed').textContent = Math.hypot(data.qvel[0], data.qvel[1]).toFixed(2) + ' m/s'
    },
  }
}
