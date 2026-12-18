import { createBridge } from './bridge.js'
import { createNavMap, quatFromYaw, yawFromQuat } from './nav-map.js'
import { createScanMap, validRanges } from './scan-map.js'

const $ = selector => document.querySelector(selector)
const keys = {
  KeyW: 'forward', ArrowUp: 'forward',
  KeyS: 'back', ArrowDown: 'back',
  KeyA: 'left', ArrowLeft: 'left',
  KeyD: 'right', ArrowRight: 'right',
}

export function createDashboard() {
  const dashboard = $('#dashboard')
  const manual = $('#manual')
  const stop = $('#stop')
  const pad = [...dashboard.querySelectorAll('[data-drive]')]
  const raise = $('#raise-plate'), lower = $('#lower-plate')
  const speed = $('#velocity'), turn = $('#rotation')
  const draw = createScanMap($('#scan-map'))
  const namespace = $('#robot-namespace')
  let mode, visible, held, armed = false, watchdog, prefix = ''
  let odomAt, filtAt, liftAt, scanAt, irAt, relayAt, mapAt, moving
  let controlState = { mode: 'DISCONNECTED', active_source: 'none', estop: false, faults: [], sensor_health: {} }
  let navState = 'Disconnected'
  let activeGoalId = null

  const navMap = createNavMap($('#nav-map'), goal => {
    $('#nav-goal-readout').textContent = `Goal: x=${goal.x.toFixed(2)}m y=${goal.y.toFixed(2)}m yaw=${Math.round(goal.yaw * 180 / Math.PI)}°`
    render()
  })

  const topic = name => prefix + name
  const fresh = at => performance.now() - at < 1500
  const ready = () => mode === 'live' && fresh(odomAt) && fresh(relayAt)
  const liftReady = () => ready() && fresh(liftAt) && !moving && !held

  function subscribe(socket) {
    prefix = namespace.value.trim().replace(/^\/+|\/+$/g, '')
    prefix = prefix ? '/' + prefix : ''
    const qos = { depth: 1, history: 'keep_last', durability: 'volatile' }
    for (const [name, type] of [
      ['/web/drive', 'geometry_msgs/msg/Twist'],
      ['/web/lift', 'std_msgs/msg/Float64'],
      ['/control/estop', 'std_msgs/msg/Bool'],
      ['/control/mode_request', 'std_msgs/msg/String'],
    ]) socket.send(JSON.stringify({ op: 'advertise', topic: topic(name), type, qos }))
    for (const [name, type] of [
      ['/web/ready', 'std_msgs/msg/Bool'],
      ['/control/status', 'std_msgs/msg/String'],
      ['/odom', 'nav_msgs/msg/Odometry'],
      ['/odometry/filtered', 'nav_msgs/msg/Odometry'],
      ['/joint_states', 'sensor_msgs/msg/JointState'],
      ['/scan', 'sensor_msgs/msg/LaserScan'],
      ['/ir_sensor/image_raw', 'sensor_msgs/msg/Image'],
      ['/map', 'nav_msgs/msg/OccupancyGrid'],
      ['/plan', 'nav_msgs/msg/Path'],
      ['/local_plan', 'nav_msgs/msg/Path'],
      ['/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray'],
    ]) socket.send(JSON.stringify({
      op: 'subscribe', topic: topic(name), type, queue_length: 1, throttle_rate: 100,
      qos: { ...qos, reliability: 'best_effort' },
    }))
  }

  function publish(topic, msg, stopCommand = false) {
    const socket = bridge.socket
    if (socket?.readyState !== WebSocket.OPEN || (!stopCommand && socket.bufferedAmount > 4096)) return false
    socket.send(JSON.stringify({ op: 'publish', topic, msg }))
    return true
  }

  function velocity(linear = 0, angular = 0) {
    return publish(topic('/web/drive'), {
      linear: { x: linear, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: angular },
    }, !linear && !angular)
  }

  function release() {
    if (!held) return
    held.button.classList.remove('active')
    held = undefined
    velocity()
    render()
  }

  function disarm(requestStop = false) {
    if (held) release()
    else if (requestStop) velocity()
    armed = false
    render()
  }

  function render() {
    const active = ready()
    manual.disabled = !active
    manual.setAttribute('aria-checked', String(armed))
    manual.textContent = armed ? 'Drive enabled' : 'Enable drive'
    stop.disabled = mode !== 'live'
    for (const button of pad) button.disabled = !(armed && active)
    raise.disabled = lower.disabled = !liftReady()
    $('#map-feed').textContent = fresh(scanAt) ? 'LiDAR live' : 'Waiting for scan'
    if (!fresh(scanAt)) {
      draw()
      $('#lidar-distance').textContent = '—'
    }
    if (!fresh(irAt)) $('#ir-distance').textContent = '—'
    if (!fresh(odomAt)) {
      $('#linear').textContent = $('#angular').textContent = $('#pose').textContent = '—'
    }
    if (!fresh(filtAt)) $('#pose-filtered').textContent = '—'
    if (!fresh(liftAt)) $('#lift-height').textContent = '—'
    const connected = mode === 'live'
    $('#control-mode').textContent = connected ? controlState.mode : 'DISCONNECTED'
    $('#active-source').textContent = connected ? controlState.active_source : 'none'
    $('#control-faults').textContent = connected && controlState.faults?.length ? controlState.faults.join(', ') : 'none'
    const sh = controlState.sensor_health || {}
    $('#sensor-health').textContent = connected
      ? ['odom', 'joints', 'scan', 'imu'].map(k => `${k}:${sh[k] ? 'ok' : '—'}`).join(' ')
      : '—'
    $('#estop-btn').disabled = !connected
    $('#estop-reset-btn').disabled = !connected || !controlState.estop
    $('#nav-state').textContent = connected ? (controlState.estop ? 'Emergency stopped' : navState) : 'Disconnected'
    $('#nav-map-status').textContent = mapAt ? 'Map live' : 'Waiting for /map'
    $('#nav-start').disabled = !connected || !mapAt || !navMap.getGoal() || controlState.estop
    $('#nav-cancel').disabled = !connected || !activeGoalId
  }

  function setMode(next, status) {
    disarm()
    mode = dashboard.dataset.mode = next
    odomAt = filtAt = liftAt = scanAt = irAt = relayAt = mapAt = undefined
    activeGoalId = null
    navState = next === 'live' ? 'Idle' : 'Disconnected'
    controlState = { mode: next === 'live' ? 'IDLE' : 'DISCONNECTED', active_source: 'none', estop: false, faults: [], sensor_health: {} }
    if (next !== 'live') navMap.clear()
    namespace.disabled = next !== 'offline'
    $('#bridge-status').textContent = status
    $('#connect').textContent = next === 'offline' ? 'Connect' : 'Disconnect'
    $('#lift-status').textContent = 'Stop driving before moving the plate.'
    render()
  }

  function receive(name, message) {
    const now = performance.now()
    if (name === topic('/web/ready')) {
      relayAt = message.data === true ? now : undefined
    } else if (name === topic('/control/status')) {
      try { controlState = JSON.parse(message.data) } catch {}
    } else if (name === topic('/odom')) {
      const linear = message.twist?.twist?.linear?.x
      const angular = message.twist?.twist?.angular?.z
      const p = message.pose?.pose?.position
      if (![linear, angular, p?.x, p?.y].every(Number.isFinite)) return
      odomAt = now
      moving = Math.abs(linear) > 0.04 || Math.abs(angular) > 0.08
      $('#linear').textContent = linear.toFixed(2) + ' m/s'
      $('#angular').textContent = angular.toFixed(2) + ' rad/s'
      $('#pose').textContent = p.x.toFixed(2) + ' / ' + p.y.toFixed(2) + ' m'
      if (!fresh(filtAt)) {
        navMap.setPose({ x: p.x, y: p.y, yaw: yawFromQuat(message.pose?.pose?.orientation) })
      }
    } else if (name === topic('/odometry/filtered')) {
      const p = message.pose?.pose?.position
      if (![p?.x, p?.y].every(Number.isFinite)) return
      filtAt = now
      $('#pose-filtered').textContent = p.x.toFixed(2) + ' / ' + p.y.toFixed(2) + ' m'
      navMap.setPose({ x: p.x, y: p.y, yaw: yawFromQuat(message.pose?.pose?.orientation) })
    } else if (name === topic('/map')) {
      mapAt = now
      navMap.setMap(message)
    } else if (name === topic('/plan')) {
      navMap.setGlobalPath(message)
    } else if (name === topic('/local_plan')) {
      navMap.setLocalPath(message)
    } else if (name === topic('/navigate_to_pose/_action/status')) {
      const list = message.status_list || []
      const last = list[list.length - 1]
      if (!last) navState = 'Idle'
      else if (last.status === 1) navState = 'Planning'
      else if (last.status === 2) navState = 'Navigating'
      else if (last.status === 4) { navState = 'Goal reached'; activeGoalId = null }
      else if (last.status === 5) { navState = 'Goal cancelled'; activeGoalId = null }
      else if (last.status === 6) { navState = 'Failed'; activeGoalId = null }
    } else if (name === topic('/joint_states')) {
      const height = message.position?.[message.name?.indexOf('top_plate_joint')]
      if (!Number.isFinite(height)) return
      liftAt = now
      $('#lift-height').textContent = Math.round(Math.max(0, height) * 1000) + ' mm'
    } else if (name === topic('/scan')) {
      const ranges = validRanges(message)
      const minimum = ranges.length ? Math.min(...ranges) : null
      scanAt = now
      draw(message)
      $('#lidar-distance').textContent = minimum === null ? 'No return' : minimum.toFixed(2) + ' m'
    } else if (name === topic('/ir_sensor/image_raw')) {
      let avg = null
      if (typeof message.data === 'string' && message.data.length > 0) {
        const raw = atob(message.data)
        let sum = 0
        for (let i = 0; i < raw.length; ++i) sum += raw.charCodeAt(i)
        avg = raw.length ? sum / raw.length : null
      } else if (Array.isArray(message.data) && message.data.length > 0) {
        let sum = 0
        for (let i = 0; i < message.data.length; ++i) sum += message.data[i]
        avg = sum / message.data.length
      }
      irAt = now
      $('#ir-distance').textContent = avg === null ? 'No return' : Math.round(avg) + '/255'
    }
    if (!ready() && armed) disarm()
    render()
  }

  const bridge = createBridge(setMode, receive, subscribe)

  function drive() {
    if (armed && !ready()) disarm()
    if (!held) return
    const direction = held.button.dataset.drive
    const linear = direction === 'forward' ? +speed.value : direction === 'back' ? -speed.value : 0
    const angular = direction === 'left' ? +turn.value : direction === 'right' ? -turn.value : 0
    if (!velocity(linear, angular)) disarm()
  }

  function press(button, input) {
    if (!armed || !ready() || held || !button) return
    held = { button, input }
    button.classList.add('active')
    drive()
    render()
  }

  for (const button of pad) {
    button.oncontextmenu = event => event.preventDefault()
    button.onpointerdown = event => {
      if (event.button !== 0 || held) return
      event.preventDefault()
      button.setPointerCapture(event.pointerId)
      press(button, event.pointerId)
    }
    button.onpointerup = button.onpointercancel = button.onlostpointercapture = event => {
      if (held?.input === event.pointerId) release()
    }
    button.onpointermove = event => {
      if (held?.input === event.pointerId &&
          !button.contains(document.elementFromPoint(event.clientX, event.clientY))) release()
    }
  }

  manual.onclick = () => {
    if (armed) disarm()
    else if (ready()) { armed = true; render() }
  }
  stop.onclick = () => disarm(true)
  $('#estop-btn').onclick = () => {
    disarm(true)
    publish(topic('/control/estop'), { data: true }, true)
  }
  $('#estop-reset-btn').onclick = () => {
    publish(topic('/control/estop'), { data: false }, true)
  }
  $('#nav-start').onclick = () => {
    const goal = navMap.getGoal()
    const socket = bridge.socket
    if (!goal || socket?.readyState !== WebSocket.OPEN) return
    disarm()
    activeGoalId = `nav_${Date.now()}`
    navState = 'Planning'
    socket.send(JSON.stringify({
      op: 'send_action_goal',
      id: activeGoalId,
      action: topic('/navigate_to_pose'),
      action_type: 'nav2_msgs/action/NavigateToPose',
      args: {
        pose: {
          header: { frame_id: prefix ? `${prefix.slice(1)}/map` : 'map' },
          pose: {
            position: { x: goal.x, y: goal.y, z: 0 },
            orientation: quatFromYaw(goal.yaw),
          },
        },
      },
    }))
    render()
  }
  $('#nav-cancel').onclick = () => {
    const socket = bridge.socket
    if (!activeGoalId || socket?.readyState !== WebSocket.OPEN) return
    socket.send(JSON.stringify({
      op: 'cancel_action_goal',
      id: activeGoalId,
      action: topic('/navigate_to_pose'),
    }))
    navState = 'Goal cancelled'
    activeGoalId = null
    render()
  }
  for (const [input, unit] of [[speed, 'm/s'], [turn, 'rad/s']]) {
    input.oninput = () => { $(`#${input.id}-value`).textContent = (+input.value).toFixed(2) + ' ' + unit }
  }
  for (const [button, target] of [[raise, 0.045], [lower, 0.0]]) {
    button.onclick = () => {
      if (!liftReady()) return
      disarm()
      $('#lift-status').textContent = publish(topic('/web/lift'), { data: target })
        ? `Lift target sent · ${Math.round(target * 1000)} mm` : 'Lift target could not be sent.'
    }
  }
  window.addEventListener('keydown', event => {
    if (!visible || event.altKey || event.ctrlKey || event.metaKey) return
    if (event.code === 'Escape' && armed) {
      event.preventDefault()
      disarm(true)
      return
    }
    if (event.target.closest('input, textarea, select, [contenteditable]')) return
    if (event.code === 'Space' && armed && !event.target.closest('button')) {
      event.preventDefault()
      disarm(true)
      return
    }
    const direction = keys[event.code] || (event.code === 'Enter' && event.target.dataset.drive)
    if (!armed || !direction) return
    event.preventDefault()
    if (!event.repeat) press(pad.find(button => button.dataset.drive === direction), event.code)
  })
  window.addEventListener('keyup', event => {
    if (held?.input === event.code) release()
  })
  window.addEventListener('blur', () => disarm())
  window.addEventListener('pagehide', () => disarm())
  document.addEventListener('visibilitychange', () => { if (document.hidden) disarm() })

  setMode('offline', 'Connect to the local Robo bridge.')
  return {
    setVisible(active) {
      visible = active
      clearInterval(watchdog)
      if (active) watchdog = setInterval(() => { drive(); render() }, 100)
      else disarm()
      bridge.setVisible(active)
    },
  }
}
