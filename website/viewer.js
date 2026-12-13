import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { parts, buildPart } from './model.js'

const $ = (selector) => document.querySelector(selector)
const canvas = $('#scene'),
  viewport = $('#viewport')
const tag = $('#tag'),
  pointer = $('#pointer'),
  axes = $('#axes')
const v = (...n) => new T.Vector3(...n)
const tau = 2 * Math.PI

function floor() {
  const ground = new T.Group()
  // Screen-space antialiasing keeps the perspective grid fine at all zoom levels.
  const grid = new T.Mesh(
    new T.PlaneGeometry(12000, 12000),
    new T.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      uniforms: { light: { value: false } },
      vertexShader: `
      varying vec2 pos;
      void main(){
        pos=position.xy;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
      }`,
      fragmentShader: `
      varying vec2 pos;
      uniform bool light;
      void main(){
        vec2 p=pos/38.;
        vec2 d=abs(fract(p-.5)-.5)/fwidth(p);
        float line=1.-smoothstep(0.,.95,min(d.x,d.y));
        float dotPoint=1.-smoothstep(.5,1.8,length(d));
        float fade=1.-smoothstep(160.,700.,length(pos));
        gl_FragColor=vec4(light ? vec3(.19,.24,.30) : vec3(.58,.67,.78),fade*(line*.145+dotPoint*.25));
      }`,
    }),
  )
  ground.add(grid)
  const shadow = new T.Mesh(
    new T.PlaneGeometry(1600, 1600),
    new T.ShadowMaterial({ opacity: 0.58, depthWrite: false }),
  )
  shadow.position.z = 0.15
  ground.add(shadow)
  // Soft contact shading underneath the body and wheels.
  const texture = document.createElement('canvas')
  texture.width = texture.height = 128
  const ctx = texture.getContext('2d')
  const falloff = ctx.createRadialGradient(64, 64, 0, 64, 64, 64)
  falloff.addColorStop(0, '#000')
  falloff.addColorStop(0.5, '#000a')
  falloff.addColorStop(1, '#0000')
  ctx.fillStyle = falloff
  ctx.fillRect(0, 0, 128, 128)
  const map = new T.CanvasTexture(texture)
  const shade = new T.Group()
  for (const part of parts) {
    const { x, y } = part.position
    const { size, r, h } = part.visuals[0]
    const w = r ? 2.6 * r : 1.4 * size[0]
    const depth = r ? Math.max(2 * h, 1.4 * r) : 1.8 * size[1]
    const patch = new T.Mesh(
      new T.PlaneGeometry(w, depth),
      new T.MeshBasicMaterial({ map, transparent: true, depthWrite: false }),
    )
    patch.renderOrder = 1
    patch.position.set(x, y, 0.2)
    shade.add(patch)
  }
  ground.add(shade)
  const dial = new T.Group()
  ground.add(dial)
  const polar = (r, a) => v(r * Math.cos(a), r * Math.sin(a), 0.3)
  function lines(points, color, opacity) {
    const line = new T.LineSegments(
      new T.BufferGeometry().setFromPoints(points),
      new T.LineBasicMaterial({ color, transparent: true, opacity, depthWrite: false }),
    )
    dial.add(line)
  }
  const ticks = [],
    marks = [],
    arcs = []
  for (let i = 0; i < 180; i++) {
    const a = (tau * i) / 180
    ticks.push(polar(203, a), polar(i % 5 ? 206 : 210, a))
    if (i % 45 === 0) marks.push(polar(196, a), polar(214, a))
    if (i % 2 === 0) arcs.push(polar(198, a), polar(198, a + 0.036))
  }
  lines(ticks, 0x97abb9, 0.5)
  lines(marks, 0xc4ff55, 1)
  lines(arcs, 0xc4ff55, 0.48)
  return { ground, grid, dial, shadow, shade }
}

export function createViewer(select) {
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true })
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = T.PCFSoftShadowMap
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  const camera = new T.PerspectiveCamera(28, 1, 5, 20000)
  camera.up.set(0, 0, 1)
  const scene = new T.Scene()
  const pmrem = new T.PMREMGenerator(renderer)
  const studio = new RoomEnvironment()
  scene.environment = pmrem.fromScene(studio, 0.04).texture
  scene.environmentIntensity = 0.62
  studio.dispose()
  pmrem.dispose()
  const key = new T.DirectionalLight(0xecf6ff, 1.7)
  key.position.set(-240, -360, 820)
  key.castShadow = true
  Object.assign(key.shadow.camera, {
    left: -350,
    right: 350,
    top: 350,
    bottom: -350,
    near: 250,
    far: 1600,
  })
  key.shadow.mapSize.set(1024, 1024)
  key.shadow.bias = -0.00045
  key.shadow.normalBias = 0.45
  key.shadow.radius = 5
  const rim = new T.DirectionalLight(0xd4efff, 1.45)
  rim.position.set(100, 380, 220)
  const fill = new T.DirectionalLight(0xffffff, 0.84)
  fill.position.set(320, -50, 120)
  scene.add(key, rim, fill)

  const robot = new T.Group()
  scene.add(robot)
  const ray = new T.Raycaster()
  const links = parts.map(buildPart)
  // Render the same meshes into the component list.
  renderer.setSize(168, 132, false)
  for (const [i, link] of links.entries()) {
    const thumbnail = link.clone()
    thumbnail.position.set(0, 0, 0)
    scene.add(thumbnail)
    const box = new T.Box3().setFromObject(thumbnail)
    thumbnail.position.sub(box.getCenter(v()))
    const extent = box.getSize(v()).length()
    camera.position.set(0.65, -1, 0.56).setLength(extent * (i === 0 ? 1.87 : 1.59))
    if (parts[i].id === 'left_wheel') camera.position.x *= -1
    camera.lookAt(0, 0, 0)
    renderer.render(scene, camera)
    $('#parts').children[i].querySelector('img').src = canvas.toDataURL()
    scene.remove(thumbnail)
  }
  robot.add(...links)
  const { ground, grid, dial, shadow, shade } = floor()
  const bounds = new T.Box3().setFromObject(robot)
  // Centre the explorer on the chassis even when a footprint frame sits below it.
  const chassisZ = parts.find((part) => part.id === 'base_link')?.position.z ?? 0
  const floorZ = bounds.min.z - chassisZ
  const fit = Math.max(1, bounds.getSize(v()).length() / 390)
  ground.position.z = floorZ
  scene.add(ground)
  const guides = parts.map(({ visibleParent }) => {
    if (!visibleParent) return null
    const line = new T.Line(
      new T.BufferGeometry().setFromPoints([v(), v()]),
      new T.LineDashedMaterial({
        color: 0xb8c8d1,
        transparent: true,
        opacity: 0.6,
        dashSize: 4,
        gapSize: 4,
      }),
    )
    line.frustumCulled = false
    scene.add(line)
    return line
  })
  const controls = new OrbitControls(camera, canvas)
  controls.enablePan = false
  controls.enableDamping = true
  controls.dampingFactor = 0.12
  controls.autoRotateSpeed = 1.3
  controls.maxPolarAngle = Math.PI * 0.88
  controls.minDistance = 180
  controls.maxDistance = 6000
  let selected = 0,
    explosion = 0,
    goal = 0,
    simulation = null,
    simMode = false
  let width,
    height,
    dirty = true,
    lastTime = 0,
    mobile = false
  const refresh = () => {
    dirty = true
  }
  controls.addEventListener('change', refresh)
  // Reveal obscured parts when selected from the list. Direct picks and
  // manual orbit keep the user's viewpoint.
  let targetDirection = null
  controls.addEventListener('start', () => {
    targetDirection = null
  })
  function focus(index) {
    const id = parts[index].id
    if (goal || controls.autoRotate) return
    if (id.startsWith('caster_')) targetDirection = v(-0.92, -1, -0.25)
    else if (id === 'left_wheel' && camera.position.y < 0.2 * camera.position.length())
      targetDirection = v(0.78, 1, 0.69)
    else if (id === 'right_wheel' && camera.position.y > -0.2 * camera.position.length())
      targetDirection = v(0.78, -1, 0.69)
    else if (id === 'base_link' && camera.position.z < 0) targetDirection = v(0.78, -1, 0.69)
  }
  function reset() {
    targetDirection = null
    controls.target.set(0, 0, 0)
    camera.position
      .set(...(simMode ? [-1.15, -0.85, 0.82] : [0.78, -1, 0.69]))
      .setLength(simMode ? 2520 : 1080)
    controls.update()
    refresh()
  }
  function resize() {
    width = viewport.clientWidth
    height = viewport.clientHeight
    if (!width || !height) return
    mobile = width <= 700
    const full = document.fullscreenElement || $('main').classList.contains('full')
    const usableWidth = simMode ? 1540 : mobile ? 440 : Math.max(484, Math.min(600, width * 0.58))
    const usableHeight = simMode ? 1470 : 460
    const scale =
      Math.min(width / usableWidth, height / usableHeight) / (simMode ? 1 : fit + explosion * 0.34)
    const centerY = full ? 0.5 : mobile ? 0.555 : simMode ? 0.56 : 0.49 + explosion * 0.035
    const fullWidth = $('main').clientWidth
    if (canvas.clientWidth !== fullWidth || canvas.clientHeight !== height)
      renderer.setSize(fullWidth, height)
    camera.setViewOffset(
      fullWidth,
      height,
      (fullWidth - width) / 2,
      (0.5 - centerY) * height,
      fullWidth,
      height,
    )
    camera.fov = T.MathUtils.radToDeg(2 * Math.atan(height / (2 * scale * (simMode ? 2520 : 1080))))
    camera.updateProjectionMatrix()
    refresh()
  }
  new ResizeObserver(resize).observe(viewport)
  reset()
  resize()
  const axisColors = ['#ff686a', '#91d667', '#64a6ff']
  axes.innerHTML =
    axisColors
      .map(
        (color, i) =>
          `<g fill="${color}"><line x1="50" y1="50" stroke="${color}" stroke-width="1.8"/><text text-anchor="middle" dominant-baseline="central">${'XYZ'[i]}</text></g>`,
      )
      .join('') + '<circle cx="50" cy="50" r="3" fill="#d9dbe2"/>'
  function overlays() {
    const inverse = camera.quaternion.clone().invert()
    for (let i = 0; i < 3; i++) {
      const a = v().setComponent(i, 1).applyQuaternion(inverse)
      const [line, text] = axes.children[i].children
      line.setAttribute('x2', 50 + a.x * 32)
      line.setAttribute('y2', 50 - a.y * 32)
      text.setAttribute('x', 50 + a.x * 43)
      text.setAttribute('y', 50 - a.y * 43)
    }
    if (simMode) return
    const visual = parts[selected].visuals[0]
    const anchor = v()
    if (visual.kind === 'box') {
      const [w, d, h] = visual.size
      anchor.set(w * 0.17, d * 0.26, (Math.sign(camera.position.z) * h) / 2)
    }
    links[selected].children[0].localToWorld(anchor)
    const projected = anchor.project(camera)
    const x = ((projected.x + 1) * canvas.clientWidth) / 2,
      y = ((1 - projected.y) * height) / 2
    const hide = x < 0 || y < 0 || x > width || y > height
    tag.hidden = hide
    pointer.style.display = hide ? 'none' : ''
    if (hide) return
    tag.textContent = parts[selected].name
    const left = x > width * 0.73 || (x > 155 && x < width * 0.47 && selected !== 0)
    const sign = left ? -1 : 1
    const len = mobile ? 38 : Math.min(90, height * 0.108)
    const tx = T.MathUtils.clamp(
      x + sign * len - (left ? tag.offsetWidth : 0),
      6,
      width - tag.offsetWidth - 6,
    )
    const ty = Math.max(24, y - len)
    tag.style.left = tx + 'px'
    tag.style.top = ty - tag.offsetHeight / 2 + 'px'
    pointer.firstElementChild.setAttribute(
      'd',
      `M ${x} ${y} L ${x + sign * len * 0.65} ${ty} H ${tx + (left ? tag.offsetWidth : 0)}`,
    )
    for (const dot of pointer.querySelectorAll('circle')) {
      dot.setAttribute('cx', x)
      dot.setAttribute('cy', y)
    }
  }
  function pick(event) {
    const box = canvas.getBoundingClientRect()
    ray.setFromCamera(
      new T.Vector2(
        (2 * (event.clientX - box.left)) / box.width - 1,
        1 - (2 * (event.clientY - box.top)) / box.height,
      ),
      camera,
    )
    return parts.indexOf(ray.intersectObjects(links, true)[0]?.object.userData.part)
  }
  let down
  canvas.addEventListener('pointerdown', (e) => {
    down = [e.clientX, e.clientY]
  })
  canvas.addEventListener('pointermove', (e) => {
    if (!simMode) canvas.style.cursor = e.buttons ? 'grabbing' : pick(e) >= 0 ? 'pointer' : 'grab'
  })
  canvas.addEventListener('pointerup', (e) => {
    if (!simMode && down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 5) {
      const index = pick(e)
      if (index >= 0) select(index, true)
    }
    down = null
  })
  function animate(time) {
    const dt = Math.min((time - lastTime) / 1000, 0.08)
    lastTime = time
    if (document.body.classList.contains('reading')) return
    if (explosion !== goal) {
      explosion = T.MathUtils.damp(explosion, goal, 7, dt)
      if (Math.abs(explosion - goal) < 0.001) explosion = goal
      resize()
    }
    if (targetDirection) {
      const dist = camera.position.length()
      const dir = camera.position.clone().normalize()
      const turn = new T.Quaternion().setFromUnitVectors(dir, targetDirection.normalize())
      dir.applyQuaternion(new T.Quaternion().slerp(turn, 1 - Math.exp(-7 * dt)))
      camera.position.copy(dir).setLength(dist)
      if (dir.distanceTo(targetDirection) < 0.001) targetDirection = null
      refresh()
    }
    if (simMode && simulation && (dirty || simulation.running)) {
      simulation.update(dt, robot, links)
      if (simulation.running) refresh()
    }
    controls.update(dt)
    if (!dirty) return
    dirty = false
    grid.material.uniforms.light.value = simMode || document.documentElement.classList.contains('light')
    if (simMode && simulation) {
      // Keep the grid registered to the world while the camera follows the robot.
      grid.position.set(simulation.track.position.x % 152, simulation.track.position.y % 152, 0.3)
    } else {
      grid.position.set(0, 0, 0)
    }
    dial.visible = !simMode && explosion < 0.98
    dial.scale.setScalar(fit + explosion * 0.4)
    ground.position.z = simMode ? (simulation?.floorZ ?? floorZ) : floorZ - explosion * 76
    ground.visible = camera.position.z > ground.position.z
    shadow.material.opacity = 0.58 - explosion * 0.28
    shade.position.set(robot.position.x, robot.position.y, 0)
    shade.rotation.z = new T.Euler().setFromQuaternion(robot.quaternion, 'ZYX').z
    shade.children.forEach((patch, i) => {
      patch.material.opacity = (i ? 0.88 : 0.75) * (1 - explosion * 0.85)
    })
    if (!simMode) {
      links.forEach((link, i) => {
        link.position.copy(parts[i].position).addScaledVector(parts[i].offset, explosion)
        link.position.z -= chassisZ
        const line = guides[i]
        if (!line) return
        line.visible = explosion > 0.05
        if (!line.visible) return
        const { visibleParent: parent, position, joint } = parts[i]
        const start = parent.position.clone().addScaledVector(parent.offset, explosion)
        start.z -= chassisZ
        start.x += position.x - parent.position.x
        if (joint !== 'continuous') start.y += position.y - parent.position.y
        line.geometry.setFromPoints([start, link.position])
        line.computeLineDistances()
      })
    }
    if (simMode && viewport.classList.contains('onboard')) return
    renderer.render(scene, camera)
    overlays()
  }
  renderer.setAnimationLoop(animate)
  return {
    refresh,
    reset,
    select(i, direct) {
      selected = i
      targetDirection = null
      if (!direct) focus(i)
      refresh()
    },
    spin(value) {
      controls.autoRotate = value
    },
    explode(value) {
      goal = Number(value)
      if (value && camera.position.z < 0) targetDirection = v(0.78, -1, 0.69)
      if (!value) focus(selected)
      refresh()
    },
    setMode(sim, physics) {
      simMode = sim
      simulation = physics
      if (physics && !physics.track.parent) ground.add(physics.track)
      if (physics) physics.track.visible = sim
      explosion = goal = 0
      for (const guide of guides) if (guide) guide.visible = false
      robot.position.set(0, 0, 0)
      robot.quaternion.identity()
      for (const [i, link] of links.entries()) {
        link.quaternion.copy(parts[i].rotation)
        link.position.copy(parts[i].position)
      }
      tag.hidden = sim
      pointer.style.display = sim ? 'none' : ''
      // Preserve depth precision for the tape and grid just above the SDF plane.
      camera.near = sim ? 30 : 5
      grid.scale.setScalar(sim ? 4 : 1)
      shadow.visible = !sim
      controls.maxPolarAngle = Math.PI * (sim ? 0.46 : 0.88)
      key.shadow.camera.zoom = sim ? 0.43 : 1
      key.shadow.camera.updateProjectionMatrix()
      resize()
      reset()
      if (!sim) focus(selected)
    },
  }
}
