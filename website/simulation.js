import * as T from 'three'
import loadMujoco from '@mujoco/mujoco'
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
function modelXML() {
  return `<mujoco model="LineCart">
    <option timestep="0.002" integrator="implicitfast" cone="elliptic"/>
    <default><geom solref="0.006 1" condim="3"/></default>
    <worldbody>
      <geom type="plane" size="0 0 .1" friction="0.01 .001 .001"/>
      <body name="linecart" pos="${-axle} -0.42 ${z0 + 0.008}">
        <freejoint/>
        <geom type="box" pos="${metres(base.position)}" size="${base.visuals[0].size.map((x) => x / 2000).join(' ')}" mass="${base.mass}"/>
        <geom type="cylinder" pos="${metres(shaft.position)}" size="${shaft.visuals[0].r / 1000} ${shaft.visuals[0].h / 2000}" mass="${shaft.mass}"/>
        <geom type="sphere" pos="${metres(ball.position)}" size="${ball.visuals[0].r / 1000}" mass="${ball.mass}" friction=".018 .001 .001"/>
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
    <actuator>${wheels.map((p) => `<velocity joint="${p.id}" kv=".055" forcerange="-.16 .16"/>`).join('')}</actuator>
  </mujoco>`
}

// Track the nearest point on an ellipse and aim a short distance ahead.
const a = 0.57,
  b = 0.42
function trackGeometry() {
  const track = new T.Group()
  const path = new T.EllipseCurve(0, 0, a * 1000, b * 1000)
  const pts = path.getPoints(240).map((p) => new T.Vector3(p.x, p.y, 0))
  const curve = new T.CatmullRomCurve3(pts.slice(0, -1), true)
  for (const [size, color] of [
    [13, 0x14191d],
    [6, 0xbaff49],
  ]) {
    const mesh = new T.Mesh(
      new T.TubeGeometry(curve, 240, size, 10, true),
      new T.MeshBasicMaterial({ color }),
    )
    mesh.scale.z = 0.05
    mesh.position.z = size === 13 ? 0.4 : 1
    track.add(mesh)
  }
  return track
}
export async function createSimulation(refresh) {
  const mj = await loadMujoco()
  const model = mj.MjModel.from_xml_string(modelXML())
  const data = new mj.MjData(model)
  const play = $('#play'),
    reset = $('#restart'),
    slider = $('#throttle')
  let running = false,
    distance = 0,
    elapsed = 0
  function pause() {
    running = false
    play.textContent = data.time ? 'Resume simulation' : 'Start simulation'
    $('#state').textContent = data.time ? 'Paused' : 'Ready'
  }
  play.disabled = reset.disabled = false
  play.onclick = () => {
    if (running) return pause()
    running = true
    play.textContent = 'Pause simulation'
    $('#state').textContent = 'Running'
    refresh()
  }
  reset.onclick = () => {
    mj.mj_resetData(model, data)
    distance = elapsed = 0
    pause()
    refresh()
  }
  slider.oninput = () => {
    $('#target').textContent = Number(slider.value).toFixed(2) + ' m/s'
  }
  pause()

  function step() {
    const q = data.qpos
    const yaw = Math.atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2))
    const x = q[0] + axle * Math.cos(yaw),
      y = q[1] + axle * Math.sin(yaw)
    const t = Math.atan2(y / b, x / a) + 0.28
    const error = Math.atan2(b * Math.sin(t) - y, a * Math.cos(t) - x) - yaw
    const speed = Number(slider.value)
    const turn =
      (2 * speed * Math.sin(error) * offset) / Math.hypot(a * Math.cos(t) - x, b * Math.sin(t) - y)
    data.ctrl[0] = (speed - turn) / radius
    data.ctrl[1] = (speed + turn) / radius
    mj.mj_step(model, data)
    distance += Math.hypot(data.qvel[0], data.qvel[1]) * 0.002
  }
  return {
    track: trackGeometry(),
    pause,
    floorZ: -z0 * 1000,
    get running() {
      return running
    },
    update(dt, robot, links) {
      if (running) {
        elapsed += dt
        while (elapsed >= 0.002) {
          step()
          elapsed -= 0.002
        }
      }
      const q = data.qpos
      robot.position.set(q[0], q[1], q[2] - z0).multiplyScalar(1000)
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
