import * as T from 'three'
import { urdf, source } from 'virtual:linecart'

export { source }
const descriptions = {
  base_link: [
    'Chassis',
    'The main structural frame supports the drive wheels and front caster assembly.',
    [0, 0, 68],
  ],
  right_wheel: [
    'Right wheel',
    'Drives the right side of the robot. Turning it faster than the left wheel steers LineCart left.',
    [40, -115, 10],
  ],
  left_wheel: [
    'Left wheel',
    'Drives the left side of the robot. Turning it faster than the right wheel steers LineCart right.',
    [110, 132, 73],
  ],
  caster_shaft: [
    'Caster shaft',
    'A fixed support that connects the front of the chassis to the caster ball.',
    [30, 0, -8],
  ],
  caster_ball: [
    'Caster ball',
    'Supports the front of the robot as it turns. The Xacro represents the ball with a fixed joint.',
    [30, 0, -69],
  ],
}

// URDF uses metres and fixed-axis roll, pitch, yaw. The viewer uses mm and Z up.
const xml = new DOMParser().parseFromString(urdf, 'application/xml')
const robot = xml.querySelector('robot')
if (!robot || xml.querySelector('parsererror')) throw new Error('Invalid LineCart URDF')
const vector = (node, attr, fallback = '0 0 0') =>
  (node?.getAttribute(attr) || fallback).trim().split(/\s+/).map(Number)
const xyz = (node) => new T.Vector3(...vector(node, 'xyz')).multiplyScalar(1000)
const rotation = (node) => new T.Quaternion().setFromEuler(new T.Euler(...vector(node, 'rpy'), 'ZYX'))
const colors = new Map()
for (const material of robot.querySelectorAll('material[name]')) {
  const color = material.querySelector('color')
  if (color) colors.set(material.getAttribute('name'), vector(color, 'rgba'))
}

function readVisual(node) {
  const geom = node.querySelector('geometry').firstElementChild
  const material = node.querySelector('material')
  const materialName = material?.getAttribute('name')
  const color = material?.querySelector('color')
  const rgba = color ? vector(color, 'rgba') : colors.get(materialName)
  const origin = node.querySelector('origin')
  const size = vector(geom, 'size').map((n) => n * 1000)
  const r = Number(geom.getAttribute('radius')) * 1000
  const h = Number(geom.getAttribute('length')) * 1000
  const dimensions = (r ? 'Ø' + r * 2 + (h ? ' × ' + h : '') : size.join(' × ')) + ' mm'
  return {
    kind: geom.tagName,
    size,
    r,
    h,
    dimensions,
    materialName,
    rgba,
    position: xyz(origin),
    rotation: rotation(origin),
  }
}

const joints = new Map(
  [...robot.querySelectorAll(':scope > joint')].map((joint) => [
    joint.querySelector('child').getAttribute('link'),
    joint,
  ]),
)
const frames = new Map()
for (const link of robot.querySelectorAll(':scope > link')) {
  const id = link.getAttribute('name')
  const joint = joints.get(id)
  const origin = joint?.querySelector('origin')
  const parent = joint?.querySelector('parent').getAttribute('link')
  const visuals = [...link.querySelectorAll(':scope > visual')].map(readVisual)
  const [name, description, offset] = Object.hasOwn(descriptions, id)
    ? descriptions[id]
    : [
        id.replaceAll('_', ' ').replace(/^./, (s) => s.toUpperCase()),
        parent
          ? `Attached to ${parent} by the ${joint.getAttribute('name')} joint.`
          : 'Root link of the robot.',
        null,
      ]
  frames.set(id, {
    id,
    name,
    description,
    parent,
    visuals,
    mass: Number(link.querySelector('inertial > mass')?.getAttribute('value')),
    dimensions: visuals.map((item) => item.dimensions).join(' / '),
    joint: joint?.getAttribute('type') || 'Root',
    axis: new T.Vector3(...vector(joint?.querySelector('axis'), 'xyz', '1 0 0')).normalize(),
    position: xyz(origin),
    rotation: rotation(origin),
    offset: offset && new T.Vector3(...offset),
  })
}

// Keep frames without a visual in the transform tree, even though they have no mesh to pick.
function locate(part) {
  if (part.resolved) return
  if (part.visiting) throw new Error('Joint cycle at ' + part.id)
  part.visiting = true
  if (part.parent) {
    const parent = frames.get(part.parent)
    if (!parent) throw new Error('Missing parent link ' + part.parent)
    locate(parent)
    part.position.applyQuaternion(parent.rotation).add(parent.position)
    part.rotation.premultiply(parent.rotation)
    part.visibleParent = parent.visuals.length ? parent : parent.visibleParent
  }
  part.resolved = true
  part.visiting = false
}
frames.forEach(locate)

export function cameraSettings() {
  const sensor = robot.querySelector('gazebo[reference="camera_link"] > sensor')
  const frame = frames.get(sensor.parentElement.getAttribute('reference'))
  const read = (selector) => Number(sensor.querySelector(selector).textContent)
  return {
    frame,
    width: read('image > width'),
    height: read('image > height'),
    horizontalFov: read('horizontal_fov'),
    near: read('clip > near') * 1000,
    far: read('clip > far') * 1000,
    frequency: read('update_rate'),
  }
}

export const parts = [...frames.values()].filter((part) => part.visuals.length)
if (!parts.length) throw new Error('No visual links in LineCart URDF')
for (const [i, part] of parts.entries()) {
  if (!part.offset) {
    const dir = part.position.clone().sub(part.visibleParent?.position ?? new T.Vector3())
    if (dir.lengthSq() === 0) dir.set(Math.cos(i * 2.4), Math.sin(i * 2.4), 1)
    part.offset = dir.setLength(115)
  }
}

export function buildPart(part) {
  const link = new T.Group()
  link.quaternion.copy(part.rotation)
  link.position.copy(part.position)
  for (const { kind, size, r, h, rgba, position, rotation } of part.visuals) {
    let geometry
    if (kind === 'box') geometry = new T.BoxGeometry(...size)
    else if (kind === 'cylinder') geometry = new T.CylinderGeometry(r, r, h, 80).rotateX(Math.PI / 2)
    else if (kind === 'sphere') geometry = new T.SphereGeometry(r, 64, 40)
    else throw new Error(`Unsupported geometry in ${part.id}: ${kind}`)
    const [red, green, blue, opacity = 1] = rgba ?? [0.7, 0.7, 0.7, 1]
    const material = new T.MeshStandardMaterial({
      color: new T.Color().setRGB(red, green, blue, T.SRGBColorSpace),
      roughness: 0.65,
      opacity,
      transparent: opacity < 1,
    })
    const mesh = new T.Mesh(geometry, material)
    mesh.position.copy(position)
    mesh.quaternion.copy(rotation)
    mesh.userData.part = part
    mesh.castShadow = mesh.receiveShadow = true
    link.add(mesh)
  }
  return link
}
