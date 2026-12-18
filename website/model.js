import * as T from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { urdf } from 'virtual:robo'

export const source = urdf
const meshUrls = import.meta.glob('../src/robots/robo_diff/robo_diff_description/meshes/*.stl', {
  query: '?url', import: 'default', eager: true,
})
const meshes = new Map()
const manager = new T.LoadingManager()
manager.onProgress = (_url, loaded, total) => {
  const status = document.querySelector('#model-status')
  if (status && !status.hidden) status.textContent = `Loading CAD geometry · ${loaded}/${total}`
}
const loader = new STLLoader(manager)

const descriptions = {
  chassis_link: ['Chassis', 'The structural body houses the robot electronics and drive system.', [0, 0, 0]],
  left_wheel_link: ['Left wheel', 'Independently driven wheel for differential steering.', [0, 100, 0]],
  right_wheel_link: ['Right wheel', 'Independently driven wheel for differential steering.', [0, -100, 0]],
  front_caster_link: ['Front caster', 'Passive ball caster supporting the front of the chassis.', [85, 0, -65]],
  rear_caster_link: ['Rear caster', 'Passive ball caster supporting the rear of the chassis.', [-85, 0, -65]],
  top_plate_link: ['Top plate', 'Prismatic lift platform with 45 mm of vertical travel.', [0, 0, 125]],
  lidar_link: ['YDLIDAR X2', '360° laser scanner with 360 samples, 0.1–8 m range and 7 Hz update rate.', [-105, 0, 85]],
  camera_link: ['Stereo camera', 'Waveshare AR0144 stereo pair, 1280 × 800 per eye with a 52 mm baseline.', [105, 0, 90]],
  ir_mount_link: ['IR mount', 'Front mounting bracket for the downward-facing infrared module.', [120, 0, 0]],
  ir_sensor_link: ['IR sensor', 'Downward-facing optical IR line sensor for floor reflectivity.', [130, 65, -45]],
  ir_light_link: ['IR light', 'Downward-facing illumination module.', [130, -65, -45]],
}
// URDF uses metres and fixed-axis roll, pitch, yaw. The viewer uses mm and Z up.
const xml = new DOMParser().parseFromString(urdf, 'application/xml')
const robot = xml.querySelector('robot')
if (!robot || xml.querySelector('parsererror')) throw new Error('Invalid Robo URDF')
const vector = (node, attr, fallback = '0 0 0') =>
  (node?.getAttribute(attr) || fallback).trim().split(/\s+/).map(Number)
const xyz = (node) => new T.Vector3(...vector(node, 'xyz')).multiplyScalar(1000)
const rotation = (node) => new T.Quaternion().setFromEuler(new T.Euler(...vector(node, 'rpy'), 'ZYX'))
const colors = new Map()
for (const material of robot.querySelectorAll('material[name]')) {
  const color = material.querySelector('color')
  if (color) colors.set(material.getAttribute('name'), vector(color, 'rgba'))
}

async function readVisual(node) {
  const geom = node.querySelector('geometry').firstElementChild
  const material = node.querySelector('material')
  const materialName = material?.getAttribute('name')
  const color = material?.querySelector('color')
  const rgba = color ? vector(color, 'rgba') : colors.get(materialName)
  const origin = node.querySelector('origin')
  let size = vector(geom, 'size').map((n) => n * 1000)
  let geometry
  if (geom.tagName === 'mesh') {
    const name = geom.getAttribute('filename').split('/').pop()
    const url = meshUrls['../src/robots/robo_diff/robo_diff_description/meshes/' + name]
    if (!url) throw new Error('Missing robot mesh: ' + name)
    const scale = vector(geom, 'scale', '1 1 1').map(n => n * 1000)
    const key = `${url}:${scale.join(',')}`
    // Mesh geometry is immutable once scaled. Reuse it across visual and collision links.
    if (!meshes.has(key)) meshes.set(key, loader.loadAsync(url).then(loaded => {
      loaded.scale(...scale)
      loaded.computeBoundingBox()
      return loaded
    }))
    geometry = await meshes.get(key)
    size = geometry.boundingBox.getSize(new T.Vector3()).toArray()
  }
  const r = Number(geom.getAttribute('radius')) * 1000
  const h = Number(geom.getAttribute('length')) * 1000
  const dimensions = (r ? 'Ø' + r * 2 + (h ? ' × ' + h : '') : size.map(n => Number(n.toFixed(2))).join(' × ')) + ' mm'
  return {
    kind: geom.tagName,
    geometry,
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
const frameEntries = await Promise.all([...robot.querySelectorAll(':scope > link')].map(async link => {
  const id = link.getAttribute('name')
  const joint = joints.get(id)
  const origin = joint?.querySelector('origin')
  const parent = joint?.querySelector('parent').getAttribute('link')
  const [visuals, collisions] = await Promise.all([
    Promise.all([...link.querySelectorAll(':scope > visual')].map(readVisual)),
    Promise.all([...link.querySelectorAll(':scope > collision')].map(readVisual)),
  ])
  const [name, description, offset] = Object.hasOwn(descriptions, id)
    ? descriptions[id]
    : [
        id.replaceAll('_', ' ').replace(/^./, (s) => s.toUpperCase()),
        parent
          ? `Attached to ${parent} by the ${joint.getAttribute('name')} joint.`
          : 'Root link of the robot.',
        null,
      ]
  return [id, {
    id,
    name,
    description,
    parent,
    visuals,
    collisions,
    mass: Number(link.querySelector('inertial > mass')?.getAttribute('value')),
    dimensions: visuals.map((item) => item.dimensions).join(' / '),
    joint: joint?.getAttribute('type') || 'Root',
    axis: new T.Vector3(...vector(joint?.querySelector('axis'), 'xyz', '1 0 0')).normalize(),
    position: xyz(origin),
    rotation: rotation(origin),
    offset: offset && new T.Vector3(...offset),
  }]
}))
const frames = new Map(frameEntries)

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

export function cameraSettings(eye) {
  const sensor = robot.querySelector(`gazebo[reference="camera_${eye}_link"] > sensor`)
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

const drive = robot.querySelector('plugin[name="gz::sim::systems::DiffDrive"]')
export const driveGeometry = {
  radius: Number(drive.querySelector('wheel_radius').textContent),
  separation: Number(drive.querySelector('wheel_separation').textContent),
}

export const parts = [...frames.values()].filter((part) => part.visuals.length)
if (!parts.length) throw new Error('No visual links in Robo URDF')
for (const [i, part] of parts.entries()) {
  if (!part.offset) {
    const dir = part.position.clone().sub(part.visibleParent?.position ?? new T.Vector3())
    if (dir.lengthSq() === 0) dir.set(Math.cos(i * 2.4), Math.sin(i * 2.4), 1)
    part.offset = dir.setLength(115)
  }
}

export function buildPart(part, collision = false) {
  const link = new T.Group()
  link.quaternion.copy(part.rotation)
  link.position.copy(part.position)
  for (const { kind, size, r, h, rgba, position, rotation, geometry: meshGeometry } of (collision ? part.collisions : part.visuals)) {
    let geometry
    if (kind === 'mesh') geometry = meshGeometry
    else if (kind === 'box') geometry = new T.BoxGeometry(...size)
    else if (kind === 'cylinder') geometry = new T.CylinderGeometry(r, r, h, 80).rotateX(Math.PI / 2)
    else if (kind === 'sphere') geometry = new T.SphereGeometry(r, 64, 40)
    else throw new Error(`Unsupported geometry in ${part.id}: ${kind}`)
    const [red, green, blue, opacity = 1] = rgba ?? [0.7, 0.7, 0.7, 1]
    const material = new T.MeshStandardMaterial({
      color: new T.Color().setRGB(red, green, blue, T.SRGBColorSpace),
      roughness: 0.65,
      wireframe: collision,
      depthWrite: !collision,
      opacity,
      transparent: opacity < 1 || collision,
    })
    const mesh = new T.Mesh(geometry, material)
    mesh.position.copy(position)
    mesh.quaternion.copy(rotation)
    if (collision) { material.color.set(0x55b8ff); material.opacity = 0.55 }
    mesh.userData.part = part
    mesh.userData.originalOpacity = opacity
    mesh.castShadow = mesh.receiveShadow = true
    link.add(mesh)
  }
  return link
}
