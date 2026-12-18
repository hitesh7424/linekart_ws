import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { parts, buildPart, cameraSettings } from './model.js'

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
    const box = new T.Box3().setFromObject(buildPart(part))
    const center = box.getCenter(v())
    const size = box.getSize(v())
    const patch = new T.Mesh(
      new T.PlaneGeometry(size.x * 1.4, size.y * 1.4),
      new T.MeshBasicMaterial({ map, transparent: true, depthWrite: false }),
    )
    patch.renderOrder = 1
    patch.position.set(center.x, center.y, 0.2)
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
  const links = parts.map(part => buildPart(part))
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
    if (parts[i].id === 'left_wheel_link') camera.position.x *= -1
    camera.lookAt(0, 0, 0)
    renderer.render(scene, camera)
    $(`#parts button[data-index="${i}"] img`).src = canvas.toDataURL()
    scene.remove(thumbnail)
  }
  robot.add(...links)
  const { ground, grid, dial, shadow, shade } = floor()
  const bounds = new T.Box3().setFromObject(robot)
  // Centre the explorer on the chassis even when a footprint frame sits below it.
  const chassisZ = 0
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
  controls.enablePan = true
  controls.enableDamping = true
  controls.dampingFactor = 0.12
  controls.autoRotateSpeed = 1.3
  controls.maxPolarAngle = Math.PI * 0.88
  controls.minDistance = 180
  controls.maxDistance = 6000
  let productMode = false, chapter = 'assembly', liftDemo = 0
  const reduced = matchMedia('(prefers-reduced-motion: reduce)')
  const partVisibility = links.map(() => true), transparent = links.map(() => false)
  const overlayState = { measure: false, collision: false, joint: false, sensor: false }
  const engineering = new T.Group(); scene.add(engineering)
  const collisionLinks = parts.map(part => buildPart(part, true))
  const measurement = new T.Box3Helper(new T.Box3(), 0xc1f950)
  const measureLabel = document.createElement('div'); measureLabel.id = 'measurement-label'; measureLabel.hidden = true; viewport.append(measureLabel)
  const joints = new T.Group(), sensors = new T.Group()
  for (const part of parts) {
    if (part.joint !== 'fixed' && part.joint !== 'Root') {
      const axis = part.axis.clone().applyQuaternion(part.rotation).normalize()
      joints.add(new T.ArrowHelper(axis, part.position, 65, 0x55b8ff, 13, 7))
    }
  }
  for (const eye of ['left','right','center']) {
    const config = cameraSettings(eye), length = 220
    const halfWidth = Math.tan(config.horizontalFov / 2) * length
    const halfHeight = halfWidth * config.height / config.width
    const points = [[length,-halfWidth,-halfHeight],[length,halfWidth,-halfHeight],[length,halfWidth,halfHeight],[length,-halfWidth,halfHeight]].map(p => new T.Vector3(...p).applyQuaternion(config.frame.rotation).add(config.frame.position))
    const lines = []; for (let i=0;i<4;i++) lines.push(config.frame.position, points[i], points[i], points[(i+1)%4])
    sensors.add(new T.LineSegments(new T.BufferGeometry().setFromPoints(lines),new T.LineBasicMaterial({color:0x55b8ff,transparent:true,opacity:.65})))
  }
  const lidar = parts.find(part => part.id === 'lidar_link')
  if (lidar) { const points = Array.from({length:97},(_,i)=>lidar.position.clone().add(new T.Vector3(220*Math.cos(i*tau/96),220*Math.sin(i*tau/96),0))); sensors.add(new T.Line(new T.BufferGeometry().setFromPoints(points),new T.LineBasicMaterial({color:0x55b8ff}))) }
  engineering.add(measurement,joints,sensors,...collisionLinks)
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
    if (id.includes('_caster_')) targetDirection = v(-0.92, -1, -0.25)
    else if (id === 'left_wheel_link' && camera.position.y < 0.2 * camera.position.length())
      targetDirection = v(0.78, 1, 0.69)
    else if (id === 'right_wheel_link' && camera.position.y > -0.2 * camera.position.length())
      targetDirection = v(0.78, -1, 0.69)
    else if (id === 'chassis_link' && camera.position.z < 0) targetDirection = v(0.78, -1, 0.69)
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
    const usableWidth = simMode ? 1050 : productMode ? 440 : 500
    const usableHeight = simMode ? 1000 : productMode ? 420 : 460
    const scale =
      Math.min(width / usableWidth, height / usableHeight) / (simMode ? 1 : fit + explosion * 0.34)
    const centerY = 0.5
    const fullWidth = width
    const size = renderer.getSize(new T.Vector2())
    if (size.x !== fullWidth || size.y !== height) renderer.setSize(fullWidth, height, false)
    camera.setViewOffset(
      fullWidth,
      height,
      0,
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
    if (simMode || productMode) return
    const visual = parts[selected].visuals[0]
    const anchor = v()
    if (visual.kind === 'box') {
      const [w, d, h] = visual.size
      anchor.set(w * 0.17, d * 0.26, (Math.sign(camera.position.z) * h) / 2)
    }
    const mesh = links[selected].children[0]
    if (visual.kind === 'mesh') mesh.geometry.boundingBox.getCenter(anchor)
    mesh.localToWorld(anchor)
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
    return parts.indexOf(ray.intersectObjects(links.filter(link => link.visible), true)[0]?.object.userData.part)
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
    if (productMode && Math.abs(liftDemo - (chapter === 'lift' ? 45 : 0)) > .01) { liftDemo = reduced.matches ? (chapter === 'lift' ? 45 : 0) : T.MathUtils.damp(liftDemo, chapter === 'lift' ? 45 : 0, 7, dt); refresh() }
    if (explosion !== goal) {
      explosion = reduced.matches ? goal : T.MathUtils.damp(explosion, goal, 7, dt)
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
      if (simMode && dt > 0 && time % 500 < dt * 1000) $('#sim-fps').textContent = Math.round(1 / dt) + ' fps'
      if (simulation.running) refresh()
    }
    controls.update(dt)
    if (!dirty) return
    dirty = false
    grid.material.uniforms.light.value = simMode || document.documentElement.classList.contains('light')
    if (simMode && simulation) {
      // Keep the grid registered to the world while the camera follows the robot.
      grid.position.set(simulation.worldOffset.x % 152, simulation.worldOffset.y % 152, 0.3)
    } else {
      grid.position.set(0, 0, 0)
    }
    dial.visible = !simMode && !productMode && explosion < 0.98
    grid.visible = !productMode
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
        if (productMode && parts[i].id === 'top_plate_link') link.position.z += liftDemo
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
    engineering.visible = !simMode && (!productMode || chapter === 'perception')
    measurement.visible = !productMode && overlayState.measure && engineering.visible && links[selected].visible
    measureLabel.hidden = !measurement.visible
    if (measurement.visible) { measurement.box.setFromObject(links[selected]); measureLabel.textContent = parts[selected].dimensions }
    joints.visible = !productMode && overlayState.joint
    sensors.visible = productMode ? chapter === 'perception' : overlayState.sensor
    collisionLinks.forEach((link, i) => {
      link.visible = !productMode && overlayState.collision && links[i].visible; link.position.copy(links[i].position); link.quaternion.copy(links[i].quaternion)
    })
    links.forEach((link,i) => {
      link.visible = simMode || productMode || partVisibility[i]
      link.traverse(mesh => { if (!mesh.isMesh) return; const translucent = !simMode && !productMode && transparent[i]; mesh.material.opacity = translucent ? .22 : mesh.userData.originalOpacity; mesh.material.transparent = mesh.material.opacity < 1; mesh.material.depthWrite = !translucent; mesh.material.emissive.set(!simMode && !productMode && i === selected ? 0x31500e : 0x000000); mesh.material.emissiveIntensity = .35 })
    })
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
      if (!direct && !reduced.matches && !productMode) focus(i)
      refresh()
    },
    spin(value) {
      controls.autoRotate = value && !reduced.matches
    },
    explode(value) {
      goal = Number(value)
      if (value && camera.position.z < 0) targetDirection = v(0.78, -1, 0.69)
      if (!value && !productMode && !reduced.matches) focus(selected)
      refresh()
    },
    productChapter(next) {
      if (!productMode) return
      chapter = next; goal = next === 'exploded' ? 1 : 0
      const directions = { assembly:[.78,-1,.69], mechanical:[.15,-1,.15], exploded:[.78,-1,.69], drive:[.05,-1,.12], perception:[1,-.65,.9], localization:[-.8,-1,.6], navigation:[.8,-1,.7], lift:[.8,-1,.55], architecture:[.78,-1,.69] }
      targetDirection = new T.Vector3(...(directions[next] || directions.assembly)).normalize()
      controls.autoRotate = false; refresh()
    },
    orient(name) {
      const directions = { iso:[.78,-1,.69], front:[1,0,0], rear:[-1,0,0], left:[0,1,0],right:[0,-1,0],top:[0,.001,1],bottom:[0,.001,-1] }
      const direction = directions[name]; if (!direction) return
      targetDirection = null; controls.target.set(0,0,0); camera.position.set(...direction).setLength(camera.position.length()); controls.update(); refresh()
    },
    partState(i) { return { visible:partVisibility[i],transparent:transparent[i] } },
    isolate(i) { partVisibility.fill(false); partVisibility[i]=true; refresh() },
    toggleVisibility(i) { partVisibility[i]=!partVisibility[i]; refresh() },
    toggleTransparency(i) { transparent[i]=!transparent[i];refresh() },
    restoreParts() { partVisibility.fill(true); transparent.fill(false); refresh() },
    overlay(name, enabled) { overlayState[name]=enabled;refresh() },
    setMode(sim, physics, product = false) {
      productMode = product
      chapter = 'assembly'; liftDemo = 0
      simMode = sim
      simulation = physics
      explosion = goal = 0
      for (const guide of guides) if (guide) guide.visible = false
      robot.position.set(0, 0, 0)
      robot.quaternion.identity()
      for (const [i, link] of links.entries()) {
        link.quaternion.copy(parts[i].rotation)
        link.position.copy(parts[i].position)
      }
      tag.hidden = sim || product
      pointer.style.display = sim || product ? 'none' : ''
      // Preserve depth precision for the floor and grid just above the SDF plane.
      camera.near = sim ? 30 : 5
      grid.scale.setScalar(sim ? 4 : 1)
      shadow.visible = !sim
      controls.maxPolarAngle = Math.PI * (sim ? 0.46 : 0.88)
      key.shadow.camera.zoom = sim ? 0.43 : 1
      key.shadow.camera.updateProjectionMatrix()
      resize()
      reset()
      if (!sim && !product && !reduced.matches) focus(selected)
    },
  }
}
