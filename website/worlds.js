import * as T from 'three'

// Vite embeds the same workspace files in the server, static and portable builds.
const sources = import.meta.glob('../src/linekart/worlds/*.{sdf,world}', {
  query: '?raw',
  import: 'default',
  eager: true,
})
export const worlds = new Map(Object.entries(sources).map(([path, xml]) => [path.split('/').pop(), xml]))

function numbers(text, count) {
  const values = text.trim().split(/\s+/).map(Number)
  if (values.length !== count || !values.every(Number.isFinite)) throw Error('Invalid SDF coordinates')
  return values
}

function transform(node, parent) {
  const pose = node.querySelector(':scope > pose')
  if (!pose) return parent
  if (pose.hasAttribute('relative_to')) throw Error('Named SDF frames are unsupported')
  const [x, y, z, roll, pitch, yaw] = numbers(pose.textContent, 6)
  const scale = pose.getAttribute('degrees') === 'true' ? Math.PI / 180 : 1
  const matrix = new T.Matrix4().makeRotationFromEuler(
    new T.Euler(roll * scale, pitch * scale, yaw * scale, 'ZYX'),
  )
  return parent.clone().multiply(matrix.setPosition(x, y, z))
}

function readShape(node, parent, dashboard = false) {
  const shape = node.querySelector(':scope > geometry')?.firstElementChild
  const type = shape?.tagName
  let size
  if (dashboard && (type === 'cylinder' || type === 'sphere')) {
    const diameter = numbers(shape.querySelector('radius').textContent, 1)[0] * 2
    const height = type === 'sphere' ? diameter : numbers(shape.querySelector('length').textContent, 1)[0]
    size = [diameter, diameter, height]
  } else {
    if (type !== 'plane' && type !== 'box') throw Error('Unsupported SDF geometry')
    size = numbers(shape.querySelector('size').textContent, type === 'plane' ? 2 : 3)
  }
  if (size.some((n) => n <= 0)) throw Error('Invalid SDF size')
  const matrix = transform(node, parent)
  const position = new T.Vector3().setFromMatrixPosition(matrix)
  const rotation = new T.Quaternion().setFromRotationMatrix(matrix)
  const normal = shape.querySelector('normal')
  if (normal) {
    const up = new T.Vector3(...numbers(normal.textContent, 3)).normalize()
    rotation.multiply(new T.Quaternion().setFromUnitVectors(new T.Vector3(0, 0, 1), up))
  }
  return { type, size, position, rotation }
}

// Reuse the simulation's pose composition without allocating any WebGL resources.
export function mapShapes(xml) {
  const doc = new DOMParser().parseFromString(xml, 'application/xml')
  const world = doc.querySelector('sdf > world')
  if (!world || doc.querySelector('parsererror, include') || doc.doctype) {
    throw Error('Expected a self-contained SDF world')
  }
  const shapes = []
  function visit(parent, base) {
    for (const model of parent.querySelectorAll(':scope > model')) {
      const modelFrame = transform(model, base)
      visit(model, modelFrame)
      for (const link of model.querySelectorAll(':scope > link')) {
        const frame = transform(link, modelFrame)
        const visuals = link.querySelectorAll(':scope > visual')
        for (const node of visuals.length ? visuals : link.querySelectorAll(':scope > collision')) {
          const shape = readShape(node, frame, true)
          if (shape.type !== 'plane') shapes.push({
            ...shape, model: model.getAttribute('name') || '', name: node.getAttribute('name') || '',
          })
        }
      }
    }
  }
  visit(world, new T.Matrix4())
  return shapes
}

function collisionXML(node, shape) {
  const { type, size, position, rotation: q } = shape
  const half = size.map((n) => n / 2)
  if (type === 'plane') half.push(0.1)
  const friction = Number(node.querySelector('friction ode mu')?.textContent ?? 1)
  if (!Number.isFinite(friction) || friction < 0) throw Error('Invalid SDF friction')
  return `<geom type="${type}" pos="${position.toArray().join(' ')}" quat="${q.w} ${q.x} ${q.y} ${q.z}" size="${half.join(' ')}" friction="${friction} .001 .001"/>`
}

function mesh({ type, size, position, rotation, color }) {
  const [w, d, h] = size.map((n) => 1000 * n)
  // Subdivide large ground triangles to keep the millimetre-thick tape visible
  // at grazing angles from the onboard camera.
  const divisions = (length) => Math.min(100, Math.ceil(length / 2000))
  const geometry = type === 'plane'
    ? new T.PlaneGeometry(w, d, divisions(w), divisions(d))
    : new T.BoxGeometry(w, d, h)
  const [r, g, b, opacity] = color
  const material = new T.MeshLambertMaterial({
    color: new T.Color().setRGB(r, g, b, T.SRGBColorSpace),
    opacity,
    transparent: opacity < 1,
  })
  const visual = new T.Mesh(geometry, material)
  visual.position.copy(position).multiplyScalar(1000)
  visual.quaternion.copy(rotation)
  visual.receiveShadow = true
  return visual
}

// Tape strips are ordered around the course. A box's local X axis can point either way.
function tapePath(strips) {
  const path = []
  for (const { position, rotation, size } of strips) {
    const half = new T.Vector3(size[0] / 2, 0, 0).applyQuaternion(rotation)
    const center = new T.Vector2(position.x, position.y)
    const start = center.clone().sub(half)
    const end = center.clone().add(half)
    const last = path.at(-1)
    if (last && last.distanceTo(end) < last.distanceTo(start)) {
      path.push(start)
    } else {
      path.push(end)
    }
  }
  return path
}

export function loadWorld(name) {
  if (!worlds.has(name)) throw Error('No world files found in src/linekart/worlds')
  const doc = new DOMParser().parseFromString(worlds.get(name), 'application/xml')
  const world = doc.querySelector('sdf > world')
  if (!world || world.querySelector('include')) throw Error('Expected a self-contained SDF world')
  const timestep = Number(world.querySelector('physics > max_step_size')?.textContent ?? 0.001)
  if (!(timestep >= 0.00001 && timestep <= 0.1)) throw Error('Unsupported physics timestep')
  const visuals = [],
    collisions = [],
    tape = []
  for (const model of world.querySelectorAll(':scope > model')) {
    const modelFrame = transform(model, new T.Matrix4())
    for (const link of model.querySelectorAll(':scope > link')) {
      const frame = transform(link, modelFrame)
      for (const node of link.querySelectorAll(':scope > visual, :scope > collision')) {
        const shape = readShape(node, frame)
        if (node.tagName === 'collision') {
          collisions.push(collisionXML(node, shape))
        } else {
          const color =
            node.querySelector('material > diffuse') ?? node.querySelector('material > ambient')
          shape.color = numbers(color?.textContent ?? '0.8 0.8 0.8 1', 4)
          visuals.push(shape)
          if (model.getAttribute('name') === 'line_track' && shape.type === 'box') tape.push(shape)
        }
      }
    }
  }
  if (!collisions.length) throw Error('World needs a collision surface')
  return { timestep, collisions, visuals: visuals.map(mesh), path: tapePath(tape) }
}
