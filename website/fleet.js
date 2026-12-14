// Only legacy local odometry needs the dock transform [x, y, quarter turns].
export const robots = [
  { id: 'lk01', color: '#bdff49', spawn: [-1, -1.25, 1], demo: [-3, 0, 0, 92] },
  { id: 'lk02', color: '#50d6ff', spawn: [1, -1.25, 1], demo: [6, -2.2, 90, 78] },
  { id: 'lk03', color: '#b196ff', spawn: [-1, -3.15, -1], demo: [-2.6, -4.4, 180, 65] },
  { id: 'lk04', color: '#ffad5b', spawn: [1, -3.15, -1], demo: [1, -3.15, 270, 48] },
]

export function resetRobot(robot, demo) {
  const [x, y, degrees, battery] = robot.demo
  robot.pose = demo ? { x, y, yaw: degrees * Math.PI / 180, linear: 0, angular: 0 } : null
  robot.battery = demo ? battery : null
  robot.state = null
  robot.demoFault = ''
  robot.faultNotice = ''
  robot.path = []
  robot.pending = null
  robot.goalNotice = ''
  robot.odomAt = robot.batteryAt = robot.stateAt = -Infinity
}

export function telemetry(topic, msg, now) {
  const [, id, name, sub] = topic.split('/')
  const robot = robots.find(r => r.id === id)
  if (!robot || !msg) return
  if (name === 'odom') {
    const p = msg.pose?.pose?.position, q = msg.pose?.pose?.orientation
    const linear = msg.twist?.twist?.linear?.x, angular = msg.twist?.twist?.angular?.z
    if (![p?.x, p?.y, q?.w, q?.x, q?.y, q?.z, linear, angular].every(Number.isFinite)) return
    if (Math.abs(Math.hypot(q.x, q.y, q.z, q.w) - 1) > 0.01) return
    const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    const frame = msg.header?.frame_id
    if (frame === 'map') {
      // Gazebo OdometryPublisher already reports the pose used by the controller.
      robot.pose = { x: p.x, y: p.y, yaw, linear, angular }
    } else if (frame === 'odom' || frame === id + '/odom') {
      const [x, y, sign] = robot.spawn
      robot.pose = { x: x - sign * p.y, y: y + sign * p.x, yaw: yaw + sign * Math.PI / 2, linear, angular }
    } else {
      return
    }
    robot.odomAt = now
  } else if (name === 'battery_state') {
    if (!Number.isFinite(msg.percentage) || msg.percentage < 0 || msg.percentage > 1) return
    robot.battery = Math.round(msg.percentage * 100)
    robot.batteryAt = now
  } else if (name === 'line_follower' && sub === 'planned_path') {
    if (!Array.isArray(msg.poses) || msg.header?.frame_id !== 'map') return
    const path = msg.poses.map(p => [p.pose?.position?.x, p.pose?.position?.y])
    if (path.every(point => point.every(Number.isFinite))) robot.path = path
  } else if (name === 'pendant' && sub === 'state') {
    const state = JSON.parse(msg.data)
    if (!Number.isSafeInteger(state?.tick) || typeof state.owner !== 'string') return
    if (!state.goal) robot.path = []
    if (state.goal && state.goal !== robot.state?.goal) robot.goalNotice = ''
    robot.state = state
    robot.stateAt = now
  }
}

// Match the RViz inputs in line_follower.launch.py for coordinate goals.
function pointTopic(id) {
  if (id === 'lk02') return ['/clicked_point', 'geometry_msgs/msg/PointStamped']
  return [id === 'lk01' ? '/goal_pose' : '/' + id + '/goal_pose', 'geometry_msgs/msg/PoseStamped']
}

export function sendGoal(socket, robot, goal) {
  if (socket?.readyState !== WebSocket.OPEN || socket.bufferedAmount > 4096) return false
  let topic = '/' + robot.id + '/line_follower/goal'
  let msg = { data: goal.returnHome ? 'return_home' : goal.name }
  if (goal.point) {
    const [input, type] = pointTopic(robot.id)
    topic = input
    msg = { header: { frame_id: 'map' } }
    if (type === 'geometry_msgs/msg/PointStamped') msg.point = goal.point
    else msg.pose = { position: goal.point, orientation: { w: 1 } }
  }
  socket.send(JSON.stringify({ op: 'publish', topic, msg }))
  return true
}

export const worldTopic = '/linekart/world'

export function subscribe(socket) {
  const qos = { history: 'keep_last', depth: 1, durability: 'volatile' }
  for (const [topic, type] of [[worldTopic, 'std_msgs/msg/String'], ['/map', 'nav_msgs/msg/OccupancyGrid']]) {
    socket.send(JSON.stringify({
      op: 'subscribe', topic, type, queue_length: 1, throttle_rate: topic === '/map' ? 1000 : 0,
      qos: { ...qos, durability: 'transient_local', reliability: 'reliable' },
    }))
  }
  for (const { id } of robots) {
    for (const [name, type] of [
      ['odom', 'nav_msgs/msg/Odometry'],
      ['battery_state', 'sensor_msgs/msg/BatteryState'],
      ['pendant/state', 'std_msgs/msg/String'],
      ['line_follower/planned_path', 'nav_msgs/msg/Path'],
    ]) {
      socket.send(JSON.stringify({
        op: 'subscribe', topic: '/' + id + '/' + name, type,
        throttle_rate: name === 'odom' ? 90 : 0, queue_length: 1,
        qos: { ...qos, reliability: 'best_effort' },
      }))
    }
    for (const [topic, type] of [
      ['/' + id + '/pendant/command', 'std_msgs/msg/String'],
      ['/' + id + '/line_follower/goal', 'std_msgs/msg/String'],
      ['/' + id + '/safety_failsafe', 'std_msgs/msg/String'],
      pointTopic(id),
    ]) {
      socket.send(JSON.stringify({
        op: 'advertise', topic, type, qos: { ...qos, reliability: 'reliable' },
      }))
    }
  }
}

export function sendFailsafe(socket, robot, command) {
  if (socket?.readyState !== WebSocket.OPEN) return false
  socket.send(JSON.stringify({
    op: 'publish', topic: '/' + robot.id + '/safety_failsafe', msg: { data: command },
  }))
  return true
}

export function sendCommand(socket, robot, action, owner, linear = 0, angular = 0) {
  if (socket?.readyState !== WebSocket.OPEN) return
  socket.send(JSON.stringify({
    op: 'publish', topic: '/' + robot.id + '/pendant/command',
    msg: { data: JSON.stringify({ action, owner, tick: robot.state?.tick, linear, angular }) },
  }))
}
