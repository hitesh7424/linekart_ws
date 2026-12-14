// Local wheel odometry is expressed relative to each Gazebo spawn pose.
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
    const [x, y, sign] = robot.spawn
    const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    robot.pose = { x: x - sign * p.y, y: y + sign * p.x, yaw: yaw + sign * Math.PI / 2, linear, angular }
    robot.odomAt = now
  } else if (name === 'battery_state') {
    if (!Number.isFinite(msg.percentage) || msg.percentage < 0 || msg.percentage > 1) return
    robot.battery = Math.round(msg.percentage * 100)
    robot.batteryAt = now
  } else if (name === 'pendant' && sub === 'state') {
    const state = JSON.parse(msg.data)
    if (!Number.isSafeInteger(state?.tick) || typeof state.owner !== 'string') return
    robot.state = state
    robot.stateAt = now
  }
}

export function subscribe(socket) {
  const qos = { history: 'keep_last', depth: 1, durability: 'volatile' }
  for (const { id } of robots) {
    for (const [name, type] of [
      ['odom', 'nav_msgs/msg/Odometry'],
      ['battery_state', 'sensor_msgs/msg/BatteryState'],
      ['pendant/state', 'std_msgs/msg/String'],
    ]) {
      socket.send(JSON.stringify({
        op: 'subscribe', topic: '/' + id + '/' + name, type,
        throttle_rate: name === 'odom' ? 90 : 0, queue_length: 1,
        qos: { ...qos, reliability: 'best_effort' },
      }))
    }
    socket.send(JSON.stringify({
      op: 'advertise', topic: '/' + id + '/pendant/command', type: 'std_msgs/msg/String',
      qos: { ...qos, reliability: 'reliable' },
    }))
  }
}

export function sendCommand(socket, robot, action, owner, linear = 0, angular = 0) {
  if (socket?.readyState !== WebSocket.OPEN) return
  socket.send(JSON.stringify({
    op: 'publish', topic: '/' + robot.id + '/pendant/command',
    msg: { data: JSON.stringify({ action, owner, tick: robot.state?.tick, linear, angular }) },
  }))
}
