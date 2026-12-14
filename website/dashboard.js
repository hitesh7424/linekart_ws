import { robots, resetRobot, subscribe, telemetry, sendCommand } from './fleet.js'
import { createMap } from './fleet-map.js'

const $ = selector => document.querySelector(selector)
const directions = {
  forward: [1, 0], back: [-1, 0], left: [0, 1], right: [0, -1],
}
const keys = {
  KeyW: 'forward', ArrowUp: 'forward', KeyS: 'back', ArrowDown: 'back',
  KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right',
}

export function createDashboard() {
  const endpoint = $('#bridge-url')
  const manual = $('#manual')
  const pad = Array.from(document.querySelectorAll('[data-drive]'))
  const velocity = $('#velocity'), rotation = $('#rotation')
  const renderMap = createMap(select)
  let selected = robots[0], socket, connectionTimer, updateTimer
  let mode = 'demo', owner = '', armed = false, requestedAt, held, lastUpdate
  let notice = ''
  endpoint.value = (location.protocol === 'https:' ? 'wss://' : 'ws://') +
    (location.hostname || 'localhost') + ':9090'

  function ready() {
    return mode === 'demo' || (mode === 'live' && selected.pose && selected.state)
  }

  function drive() {
    if (!armed) return
    const [v, w] = held ? directions[held.direction] : [0, 0]
    const linear = v * Number(velocity.value), angular = w * Number(rotation.value)
    if (mode === 'demo') Object.assign(selected.pose, { linear, angular })
    else sendCommand(socket, selected, 'drive', owner, linear, angular)
  }

  function release() {
    held = null
    drive()
    for (const b of pad) b.classList.remove('active')
  }

  function disarm() {
    release()
    if (owner) sendCommand(socket, selected, 'release', owner)
    owner = ''
    armed = false
  }

  function stop(all = false) {
    disarm()
    for (const robot of all ? robots : [selected]) {
      sendCommand(socket, robot, 'stop')
    }
    notice = mode === 'demo' ? 'Manual control off' : 'Stop requested'
    render()
  }

  function select(robot) {
    if (selected === robot) return
    disarm()
    selected = robot
    notice = ''
    render()
  }

  manual.onclick = () => {
    notice = ''
    if (owner) disarm()
    else if (ready() && !selected.state?.owner) {
      owner = Array.from(crypto.getRandomValues(new Uint32Array(4))).join('-')
      requestedAt = performance.now()
      if (mode === 'demo') armed = true
      else sendCommand(socket, selected, 'arm', owner)
    }
    render()
  }
  $('#stop').onclick = () => stop()
  $('#stop-fleet').onclick = () => stop(true)

  function press(direction, input) {
    if (held || !armed || !ready()) return
    held = { direction, input }
    pad.find(b => b.dataset.drive === direction).classList.add('active')
    drive()
  }
  for (const button of pad) {
    button.oncontextmenu = e => e.preventDefault()
    button.onpointerdown = e => {
      if (e.button !== 0 || held) return
      e.preventDefault()
      button.setPointerCapture(e.pointerId)
      press(button.dataset.drive, e.pointerId)
    }
    button.onpointerup = button.onlostpointercapture = button.onpointercancel = e => {
      if (held?.input === e.pointerId) release()
    }
    button.onpointermove = e => {
      if (held?.input === e.pointerId && !button.contains(document.elementFromPoint(e.clientX, e.clientY))) release()
    }
  }
  window.addEventListener('keydown', e => {
    if (!updateTimer || e.target === endpoint || e.altKey || e.metaKey || e.ctrlKey) return
    if (e.code === 'Escape' || (e.code === 'Space' && armed)) {
      e.preventDefault()
      if (!e.repeat) stop()
      return
    }
    if (e.target.matches('input') && e.code.startsWith('Arrow')) return
    const direction = keys[e.code] || (e.code === 'Enter' ? e.target.dataset.drive : null)
    if (!armed || !direction) return
    e.preventDefault()
    if (!e.repeat) press(direction, e.code)
  })
  window.addEventListener('keyup', e => {
    if (held?.input === e.code) release()
  })
  window.addEventListener('blur', disarm)
  document.addEventListener('visibilitychange', () => { if (document.hidden) disarm() })
  window.addEventListener('pagehide', disarm)

  function setMode(next, status) {
    disarm()
    clearTimeout(connectionTimer)
    mode = next
    notice = ''
    for (const r of robots) resetRobot(r, mode === 'demo')
    $('#bridge-status').textContent = status
    $('#feed-mode').textContent = { demo: 'Local demo', live: 'Live', connecting: 'Linking', offline: 'Offline' }[mode]
    $('#dashboard').dataset.mode = mode
    $('#demo-button').hidden = mode !== 'offline'
    endpoint.disabled = mode === 'live' || mode === 'connecting'
    $('#connect span').textContent = mode === 'live' ? 'Disconnect' : mode === 'connecting' ? 'Cancel' : 'Connect'
    render()
  }

  function disconnect(reason) {
    disarm()
    const previous = socket
    socket = null
    previous?.close()
    setMode('offline', reason)
  }

  $('#bridge-form').onsubmit = e => {
    e.preventDefault()
    if (socket) return disconnect('Bridge disconnected')
    setMode('connecting', 'Connecting to ROS 2…')
    let ws
    try {
      const url = new URL(endpoint.value)
      if (!['ws:', 'wss:'].includes(url.protocol) || url.username || url.password) throw Error()
      if (location.protocol === 'https:' && url.protocol === 'ws:') {
        return disconnect('Use wss:// for a secure page.')
      }
      socket = ws = new WebSocket(url)
    } catch {
      return disconnect('Enter a valid ws:// or wss:// bridge URL.')
    }
    connectionTimer = setTimeout(() => disconnect('Bridge connection timed out.'), 7000)
    ws.onopen = () => {
      if (socket !== ws) return
      setMode('live', 'Bridge connected')
      subscribe(ws)
    }
    ws.onclose = ws.onerror = () => {
      if (socket === ws) disconnect('Bridge unavailable. Check the address and ROS 2 server.')
    }
    ws.onmessage = e => {
      if (socket !== ws) return
      try {
        const frame = JSON.parse(e.data)
        if (frame.op === 'status' && frame.level === 'error') return disconnect('Bridge error: ' + frame.msg)
        if (frame.op === 'publish') telemetry(frame.topic, frame.msg, performance.now())
      } catch {
        disconnect('Invalid bridge message. Check the server address.')
      }
    }
  }
  const demo = () => setMode('demo', 'Local demo · No commands sent to ROS 2')
  $('#demo-button').onclick = demo

  function update() {
    const now = performance.now()
    const elapsed = now - lastUpdate
    lastUpdate = now
    if (mode === 'live') {
      for (const robot of robots) {
        if (now - robot.odomAt > 400) robot.pose = null
        if (now - robot.stateAt > 400) robot.state = null
        if (now - robot.batteryAt > 3500) robot.battery = null
      }
      if (owner) {
        const confirmed = selected.state?.owner === owner
        if (!ready() || elapsed > 400 || socket.bufferedAmount > 4096 ||
          (!confirmed && (armed || now - requestedAt > 800))) {
          disarm()
          notice = 'Control lost · Enable again'
        } else if (confirmed) {
          armed = true
          drive()
        }
      }
    } else if (mode === 'demo' && held) {
      drive()
      const pose = selected.pose
      const seconds = Math.min(elapsed, 150) / 1000
      pose.yaw += pose.angular * seconds
      pose.x += Math.cos(pose.yaw) * pose.linear * seconds
      pose.y += Math.sin(pose.yaw) * pose.linear * seconds
    }
    render()
  }

  function render() {
    renderMap(selected)
    for (const r of robots) {
      const moving = Math.abs(r.pose?.linear) > 0.005 || Math.abs(r.pose?.angular) > 0.005
      const active = r === selected
      const status = !r.pose ? 'No signal' : (active && armed) || r.state?.owner ? 'Manual'
        : r.state?.goal ? 'Auto' : moving ? 'Moving' : 'Idle'
      r.button.setAttribute('aria-pressed', active)
      r.button.querySelector('.bot-status').textContent = status
      r.button.querySelector('.charge span').textContent = r.battery === null ? '—' : r.battery + '%'
      r.button.style.setProperty('--battery', (r.battery || 0) + '%')
      r.button.classList.toggle('lost', !r.pose)
    }
    if (mode === 'live') {
      const count = robots.filter(r => r.pose && r.state).length
      const status = 'Bridge connected · ' + count + '/4 controllers reporting'
      if ($('#bridge-status').textContent !== status) $('#bridge-status').textContent = status
    }
    const p = selected.pose
    $('#linear').textContent = p ? p.linear.toFixed(2) : '—'
    $('#angular').textContent = p ? p.angular.toFixed(2) : '—'
    $('#heading').textContent = p ? (Math.round(p.yaw * 180 / Math.PI) % 360 + 360) % 360 : '—'
    $('#position').textContent = p ? p.x.toFixed(2) + ', ' + p.y.toFixed(2) : '—'
    $('#odom-topic').textContent = '/' + selected.id + '/odom'
    $('#target-id').textContent = selected.id.toUpperCase()
    $('#target-id').style.setProperty('--bot', selected.color)
    const busy = selected.state?.owner && selected.state.owner !== owner
    manual.disabled = !owner && (!ready() || !!busy)
    manual.setAttribute('aria-checked', armed)
    for (const button of pad) button.disabled = !armed
    $('#stop').disabled = $('#stop-fleet').disabled = !['live', 'demo'].includes(mode)
    const hint = mode === 'offline' ? 'Connect to enable control' : mode === 'connecting' ? 'Connecting…'
      : !p ? 'Waiting for odometry' : !ready() ? 'Waiting for line follower'
      : busy ? 'Another pendant is active' : armed ? 'Hold a direction to move'
      : owner ? 'Requesting control…' : notice || (selected.state?.goal ? 'Manual mode cancels the route' : 'Enable manual control to drive')
    if ($('#drive-hint').textContent !== hint) $('#drive-hint').textContent = hint
  }

  for (const slider of [velocity, rotation]) {
    slider.oninput = () => {
      const ratio = (slider.value - slider.min) / (slider.max - slider.min)
      slider.style.setProperty('--amount', ratio * 100 + '%')
      $('#' + slider.id + '-value').textContent = Number(slider.value).toFixed(2) +
        (slider === velocity ? ' m/s' : ' rad/s')
    }
    slider.oninput()
  }
  demo()
  return {
    setVisible(visible) {
      clearInterval(updateTimer)
      updateTimer = null
      if (visible) {
        lastUpdate = performance.now()
        updateTimer = setInterval(update, 100)
        render()
      } else {
        disarm()
        if (socket) disconnect('Bridge disconnected')
      }
    },
  }
}
