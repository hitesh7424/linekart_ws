import * as T from 'three'
import cvReady from '@techstark/opencv-js'
import { parameters } from 'virtual:linecart'
import { createCamera } from './camera.js'
import loadMujoco from '@mujoco/mujoco'
import { loadWorld, worlds } from './worlds.js'
import { parts } from './model.js'

const $ = (selector) => document.querySelector(selector)
const byId = (id) => parts.find((part) => part.id === id)
const wheels = [byId('left_wheel'), byId('right_wheel')]
const base = byId('base_link'),
  ball = byId('caster_ball'),
  shaft = byId('caster_shaft')
const metres = (pos) =>
  pos
    .toArray()
    .map((x) => x * 0.001)
    .join(' ')
const radius = wheels[0].visuals[0].r * 0.001
const axle = wheels[0].position.x * 0.001
const offset = wheels[0].position.y * 0.001
const z0 = radius - wheels[0].position.z * 0.001

// All part positions are relative to the URDF root, including base_link.
// MuJoCo combines the uniform solid inertias of the fixed geoms on the root body.
function modelXML({ timestep, collisions }) {
  return `<mujoco model="LineCart">
    <option timestep="${timestep}" integrator="implicitfast" cone="elliptic"/>
    <default><geom solref="0.006 1" condim="3"/></default>
    <worldbody>
      ${collisions.join('\n')}
      <body name="linecart" pos="${-axle} 0 ${z0 + 0.008}">
        <freejoint/>
        <geom type="box" pos="${metres(base.position)}" size="${base.visuals[0].size.map((x) => x / 2000).join(' ')}" mass="${base.mass}"/>
        <geom type="cylinder" pos="${metres(shaft.position)}" size="${shaft.visuals[0].r / 1000} ${shaft.visuals[0].h / 2000}" mass="${shaft.mass}"/>
        <geom type="sphere" pos="${metres(ball.position)}" size="${ball.visuals[0].r / 1000}" mass="${ball.mass}" priority="1" friction=".018 .001 .001"/>
        ${wheels
          .map(
            (p) => `<body name="${p.id}" pos="${metres(p.position)}">
          <joint name="${p.id}" type="hinge" axis="${p.axis.toArray().join(' ')}" armature=".00015"/>
          <geom type="cylinder" zaxis="0 1 0" size="${p.visuals[0].r / 1000} ${p.visuals[0].h / 2000}" mass="${p.mass}" friction="1 .001 .001"/>
        </body>`,
          )
          .join('')}
      </body>
    </worldbody>
    <actuator>${wheels.map((p) => `<velocity joint="${p.id}" kv=".18" forcerange="-.35 .35"/>`).join('')}</actuator>
  </mujoco>`
}

function showCourse(path) {
  const map = $('#course')
  const follows = path.length >= 3
  $('#drive-mode').textContent = 'Camera PID'
  map.toggleAttribute('hidden', !follows)
  if (!follows) return
  const bounds = new T.Box2().setFromPoints(path).expandByScalar(0.3)
  const size = bounds.getSize(new T.Vector2())
  map.setAttribute('viewBox', [bounds.min.x, -bounds.max.y, size.x, size.y].join(' '))
  map.querySelector('polygon').setAttribute('points', path.map((p) => [p.x, -p.y].join(',')).join(' '))
  map.querySelector('circle').setAttribute('r', 0.2)
}

export async function createSimulation(refresh) {
  const [mj, cv] = await Promise.all([loadMujoco(), cvReady])
  const camera = createCamera(cv, refresh)
  const track = new T.Group()
  const picker = $('#world'),
    marker = $('#course circle')
  let model, data, timestep, nextFrame
  const play = $('#play'),
    reset = $('#restart'),
    slider = $('#throttle')
  let running = false,
    distance = 0,
    elapsed = 0
  slider.min = parameters.min_linear_vel
  slider.max = Math.max(Number(slider.max), parameters.max_linear_vel)
  slider.value = parameters.max_linear_vel
  slider.disabled = false
  slider.oninput = () => {
    $('#target').textContent = Number(slider.value).toFixed(2) + ' m/s'
  }
  slider.oninput()

  function drive() {
    const { linear, angular } = camera.capture(data.qpos, data.time, Number(slider.value))
    data.ctrl[0] = (linear - angular * offset) / radius
    data.ctrl[1] = (linear + angular * offset) / radius
  }

  function restart() {
    mj.mj_resetData(model, data)
    distance = elapsed = 0
    nextFrame = camera.period
    camera.reset(track.children)
    drive()
    pause()
    refresh()
  }

  function pause() {
    running = false
    if (!data) return
    play.textContent = data.time ? 'Resume simulation' : 'Start simulation'
    $('#state').textContent = data.time ? 'Paused' : 'Ready'
  }
  function load() {
    running = false
    play.disabled = reset.disabled = true
    play.textContent = 'Start simulation'
    data?.delete()
    model?.delete()
    data = model = null
    for (const mesh of track.children) {
      mesh.geometry.dispose()
      mesh.material.dispose()
    }
    track.clear()
    track.position.set(0, 0, 0)
    distance = elapsed = 0
    try {
      const world = loadWorld(picker.value)
      timestep = world.timestep
      model = mj.MjModel.from_xml_string(modelXML(world))
      data = new mj.MjData(model)
      track.add(...world.visuals)
      showCourse(world.path)
      restart()
      play.disabled = reset.disabled = false
    } catch (error) {
      console.error(error)
      camera.reset([])
      $('#state').textContent = 'Unavailable'
      $('#course').setAttribute('hidden', '')
      $('#drive-mode').textContent = 'World unavailable'
      $('#drive-info').textContent = error.message
      $('#time').textContent = $('#distance').textContent = $('#speed').textContent = '—'
    }
    refresh()
  }
  picker.replaceChildren()
  for (const name of worlds.keys()) {
    const label = name.replace(/\.[^.]+$/, '').replace(/[_-]+/g, ' ')
    picker.add(new Option(label[0].toUpperCase() + label.slice(1), name))
  }
  if (worlds.has('line_follower.sdf')) picker.value = 'line_follower.sdf'
  picker.disabled = false
  picker.onchange = load
  load()
  play.onclick = () => {
    if (running) return pause()
    running = true
    play.textContent = 'Pause simulation'
    $('#state').textContent = 'Running'
    refresh()
  }
  reset.onclick = restart

  function step() {
    if (data.time + 1e-9 >= nextFrame) {
      drive()
      nextFrame += camera.period
    }
    mj.mj_step(model, data)
    distance += Math.hypot(data.qvel[0], data.qvel[1]) * timestep
  }
  return {
    track,
    pause,
    floorZ: -z0 * 1000,
    get running() {
      return running
    },
    update(dt, robot, links) {
      if (!data) {
        robot.position.set(0, 0, 0)
        robot.quaternion.identity()
        return
      }
      if (running) {
        elapsed += dt
        while (elapsed >= timestep) {
          step()
          elapsed -= timestep
        }
      }
      const q = data.qpos
      // Keep the orbit target and the shadow camera centred on the moving robot.
      track.position.set(-1000 * q[0], -1000 * q[1], 0)
      robot.position.set(0, 0, 1000 * (q[2] - z0))
      marker.setAttribute('cx', q[0])
      marker.setAttribute('cy', -q[1])
      robot.quaternion.set(q[4], q[5], q[6], q[3])
      wheels.forEach((p, i) => {
        const wheel = links[parts.indexOf(p)]
        wheel.quaternion.copy(p.rotation)
        wheel.rotateOnAxis(p.axis, q[7 + i])
      })
      $('#time').textContent = data.time.toFixed(2) + ' s'
      $('#distance').textContent = distance.toFixed(2) + ' m'
      $('#speed').textContent = Math.hypot(data.qvel[0], data.qvel[1]).toFixed(2) + ' m/s'
    },
  }
}
