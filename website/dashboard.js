import { createBridge } from './bridge.js'
import { robots, resetRobot, telemetry, sendCommand, sendGoal, sendFailsafe, worldTopic } from './fleet.js'
import { worlds } from './worlds.js'
import { createMap } from './fleet-map.js'
import { createNavigation, cancelNavigation, updateNavigation } from './navigation.js'

const $ = selector => document.querySelector(selector)
const directions = {
  forward: [1, 0], back: [-1, 0], left: [0, 1], right: [0, -1],
}
const keys = {
  KeyW: 'forward', ArrowUp: 'forward', KeyS: 'back', ArrowDown: 'back',
  KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right',
}
const faultNames = {
  estop: 'Emergency stop', collision: 'Collision', battery_dead: 'Battery dead',
  battery_down: 'Low battery', line_lost: 'Line lost', clear: 'Clear faults',
}
const stopFaults = ['estop', 'collision', 'battery_dead']

function bindSpeed(slider) {
  const field = $('#' + slider.id + '-value')
  const buttons = slider.parentElement.querySelectorAll('button')
  function refresh(editing = false) {
    const value = slider.valueAsNumber
    slider.style.setProperty('--amount', value / Number(slider.max) * 100 + '%')
    if (!editing) field.value = value.toFixed(2)
    buttons[0].disabled = value <= Number(slider.min)
    buttons[1].disabled = value >= Number(slider.max)
  }
  slider.oninput = () => refresh()
  field.oninput = () => {
    // The range input normalizes typed values to its bounds and step.
    slider.value = field.value || '0'
    refresh(true)
  }
  field.onblur = () => refresh()
  field.onkeydown = event => { if (event.key === 'Enter') field.blur() }
  for (const button of buttons) {
    button.onclick = () => {
      slider.value = slider.valueAsNumber + Number(button.dataset.step)
      refresh()
    }
  }
  refresh()
}

export function createDashboard() {
  const endpoint = $('#bridge-url')
  const manual = $('#manual')
  const pad = Array.from(document.querySelectorAll('[data-drive]'))
  const velocity = $('#velocity'), rotation = $('#rotation')
  const faults = [...document.querySelectorAll('[data-fault]')]
  const faultPanel = $('#fault-panel')
  let selected = robots[0], updateTimer
  const navigation = createNavigation(() => selected, dispatch, stop)
  const map = createMap(select, navigation.pick)
  const world = $('#map-world')
  const file = $('#world-file')
  const automatic = new Option('Select world', '')
  world.add(automatic)
  const label = name => name.replace(/\.(sdf|world)$/i, '').replaceAll('_', ' ').replace(/^./, c => c.toUpperCase())
  for (const name of worlds.keys()) world.add(new Option(label(name), name))
  const local = new Option('', 'local')
  local.hidden = true
  world.add(local)
  world.add(new Option('Open local SDF…', 'open'))
  let demoWorld = 'factory_dual_lane.sdf', currentWorld, localXml
  let gridFitted = false
  let mode = 'offline', owner = '', armed = false, requestedAt, held, lastUpdate
  let notice = ''
  const bridge = createBridge(setMode, (topic, msg) => {
    if (topic === worldTopic) receiveWorld(msg?.data)
    else if (topic === '/map') receiveGrid(msg)
    else telemetry(topic, msg, performance.now())
  })

  function stopFault(robot) {
    return stopFaults.includes(robot.demoFault) ? robot.demoFault : robot.state?.stop_fault
  }

  function ready() {
    return !stopFault(selected) && (mode === 'demo' || (mode === 'live' && selected.pose && selected.state))
  }

  function canDispatch() {
    const now = performance.now()
    return ready() && !owner && !selected.pending && (mode === 'demo' ||
      (!selected.state.owner && now - selected.odomAt < 400 && now - selected.stateAt < 400))
  }

  function dispatch(goal, path) {
    if (!canDispatch() || !path.length) return false
    if (mode === 'demo') {
      selected.state = { goal: goal.name }
      selected.path = path
    } else {
      if (!sendGoal(bridge.socket, selected, goal)) return false
      selected.pending = { ...goal, sent: performance.now() }
    }
    notice = ''
    return true
  }

  function drive() {
    if (!armed) return
    const [v, w] = held ? directions[held.direction] : [0, 0]
    const linear = v * Number(velocity.value), angular = w * Number(rotation.value)
    if (mode === 'demo') Object.assign(selected.pose, { linear, angular })
    else sendCommand(bridge.socket, selected, 'drive', owner, linear, angular)
  }

  function release() {
    held = null
    drive()
    for (const b of pad) b.classList.remove('active')
  }

  function disarm() {
    release()
    if (owner) sendCommand(bridge.socket, selected, 'release', owner)
    owner = ''
    armed = false
  }

  function stop(all = false) {
    disarm()
    navigation.clear()
    for (const robot of all ? robots : [selected]) {
      cancelNavigation(robot, mode === 'demo')
      sendCommand(bridge.socket, robot, 'stop')
    }
    notice = mode === 'demo' ? 'Manual control off' : 'Stop requested'
    render()
  }

  function select(robot) {
    if (selected === robot) return
    faultPanel.hidePopover()
    disarm()
    navigation.clear()
    selected = robot
    notice = ''
    render()
  }

  manual.onclick = () => {
    notice = ''
    if (owner) disarm()
    else if (ready() && !selected.state?.owner) {
      navigation.clear()
      cancelNavigation(selected, mode === 'demo')
      owner = Array.from(crypto.getRandomValues(new Uint32Array(4))).join('-')
      requestedAt = performance.now()
      if (mode === 'demo') armed = true
      else sendCommand(bridge.socket, selected, 'arm', owner)
    }
    render()
  }
  const expand = $('#expand-map')
  expand.onclick = () => {
    disarm()
    const wide = $('#dashboard').classList.toggle('wide')
    expand.setAttribute('aria-pressed', wide)
    expand.title = wide ? 'Restore panels' : 'Expand map'
    expand.setAttribute('aria-label', expand.title)
    window.scrollTo(0, 0)
    render()
  }
  $('#stop').onclick = () => stop()
  $('#stop-fleet').onclick = () => stop(true)

  for (const button of faults) {
    button.onclick = () => {
      const action = button.dataset.fault
      const halt = stopFaults.includes(action)
      if (halt) {
        disarm()
        navigation.clear()
        cancelNavigation(selected, mode === 'demo')
      }
      if (mode === 'demo') {
        selected.demoFault = action === 'clear' ? '' : action
        if (action === 'clear') selected.battery = selected.demo[3]
        if (action === 'line_lost') selected.pose.linear = selected.pose.angular = 0
        if (action === 'battery_dead') selected.battery = 0
        if (action === 'battery_down') {
          selected.battery = 14
          navigation.returnHome()
        }
        selected.faultNotice = action === 'clear' ? 'Faults cleared' : faultNames[action]
      } else if (mode === 'live') {
        selected.faultNotice = sendFailsafe(bridge.socket, selected, action)
          ? faultNames[action] + ' requested' : 'Request not sent'
      }
      render()
    }
  }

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
    if (!updateTimer || e.target === endpoint || e.target.matches('select') || e.altKey || e.metaKey || e.ctrlKey) return
    if (e.code === 'Escape' || (e.code === 'Space' && armed)) {
      e.preventDefault()
      if (!e.repeat) stop()
      return
    }
    if (e.target.matches('input[type=number]')) return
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

  function showWorld(xml, reason) {
    disarm()
    gridFitted = false
    for (const robot of robots) {
      if (mode === 'demo') cancelNavigation(robot, true)
      else robot.path = []
    }
    try {
      const routable = map.setWorld(xml)
      navigation.setWorld(routable ? '' : reason || 'No matching route graph')
    } catch {
      map.setWorld(null)
      world.disabled = false
      navigation.setWorld('Unsupported world geometry')
    }
    render()
  }

  function receiveGrid(msg) {
    const fallback = !currentWorld && !world.disabled && !gridFitted
    if (map.setGrid(msg, fallback) && fallback) {
      gridFitted = true
      automatic.text = 'ROS · Sensor map'
      world.title = '/map · Choose a world to add a floor plan'
      navigation.setWorld('Sensor map · Waiting for world')
    }
  }

  function receiveWorld(data) {
    currentWorld = world.value = ''
    try {
      const { name, sdf } = JSON.parse(data)
      if (typeof name !== 'string' || typeof sdf !== 'string' || !sdf) throw Error()
      automatic.text = 'ROS · ' + label(name)
      world.title = name
      world.disabled = true
      showWorld(sdf)
    } catch {
      automatic.text = 'Select world'
      world.disabled = false
      showWorld(null, 'Invalid world message')
    }
  }

  world.onchange = () => {
    if (world.value === 'open') {
      world.value = currentWorld
      file.value = ''
      file.click()
      return
    }
    currentWorld = world.value
    if (mode === 'demo') demoWorld = world.value
    world.title = world.value === 'local' ? local.text : world.value
    showWorld(world.value === 'local' ? localXml : worlds.get(world.value))
  }
  file.onchange = async () => {
    const input = file.files[0]
    if (!input) return
    const connection = bridge.socket
    const xml = await input.text().catch(() => '')
    if (connection !== bridge.socket || world.disabled || file.files[0] !== input) return
    local.text = 'Local · ' + input.name
    local.hidden = false
    localXml = xml
    world.value = local.value
    world.onchange()
  }

  function setMode(next, status) {
    faultPanel.hidePopover()
    disarm()
    mode = next
    notice = ''
    for (const r of robots) resetRobot(r, mode === 'demo')
    $('#bridge-status').textContent = status
    $('#feed-mode').textContent = { demo: 'Local demo', live: 'Live', connecting: 'Linking', offline: 'Offline' }[mode]
    $('#dashboard').dataset.mode = mode
    $('#demo-button').hidden = mode !== 'offline' && mode !== 'connecting'
    endpoint.disabled = mode === 'live' || mode === 'connecting'
    $('#connect span').textContent = mode === 'live' ? 'Disconnect' : mode === 'connecting' ? 'Cancel' : 'Connect'
    automatic.text = 'Select world'
    automatic.disabled = true
    world.disabled = mode !== 'demo' && mode !== 'live'
    currentWorld = world.value = mode === 'demo' ? demoWorld : ''
    if (mode === 'demo') world.onchange()
    else {
      world.title = 'Choose a world if the bridge does not supply one'
      showWorld(null, mode === 'live' ? 'Waiting for ROS · or select a world' : 'No world connected')
    }
  }

  function update() {
    const now = performance.now()
    const elapsed = now - lastUpdate
    lastUpdate = now
    for (const robot of robots) {
      updateNavigation(robot, now, mode === 'demo' && robot.demoFault !== 'line_lost' ? Math.min(elapsed, 150) / 1000 : 0)
    }
    if (mode === 'live') {
      for (const robot of robots) {
        if (now - robot.odomAt > 400) robot.pose = null
        if (now - robot.stateAt > 400) robot.state = null
        if (now - robot.batteryAt > 3500) robot.battery = null
      }
      if (owner) {
        const confirmed = selected.state?.owner === owner
        if (!ready() || elapsed > 400 || bridge.socket.bufferedAmount > 4096 ||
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
    map.render(selected, navigation.render(selected, canDispatch(), mode === 'demo' || mode === 'live'))
    for (const r of robots) {
      const moving = Math.abs(r.pose?.linear) > 0.005 || Math.abs(r.pose?.angular) > 0.005
      const active = r === selected
      const status = stopFault(r) ? 'Failsafe' : !r.pose ? 'No signal' : mode === 'live' && !r.state ? 'No control'
        : (active && armed) || r.state?.owner ? 'Manual'
        : r.state?.goal ? 'Auto' : moving ? 'Moving' : 'Idle'
      r.button.setAttribute('aria-pressed', active)
      r.button.querySelector('.bot-status').textContent = status
      r.button.querySelector('.charge span').textContent = r.battery === null ? '—' : r.battery + '%'
      r.button.style.setProperty('--battery', (r.battery || 0) + '%')
      r.button.classList.toggle('lost', !r.pose || (mode === 'live' && !r.state))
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
    $('#map-telemetry').textContent = selected.id.toUpperCase() + (p
      ? '   ' + $('#position').textContent + ' m   ' + $('#heading').textContent + '°   ' + $('#linear').textContent + ' m/s'
      : '   No signal')
    $('#odom-topic').textContent = '/' + selected.id + '/odom'
    $('#target-id').textContent = selected.id.toUpperCase()
    $('#telemetry-id').textContent = selected.id.toUpperCase()
    $('#dashboard').style.setProperty('--bot', selected.color)
    $('.metrics svg').style.transform = p ? 'rotate(' + (90 - p.yaw * 180 / Math.PI) + 'deg)' : ''
    $('.metrics svg').style.visibility = p ? 'visible' : 'hidden'
    const busy = selected.state?.owner && selected.state.owner !== owner
    const fault = stopFault(selected)
    const lineLost = selected.state?.line_lost || selected.demoFault === 'line_lost'
    const faultLabel = fault ? faultNames[fault] || 'Stop active' : lineLost ? 'Line lost' : ''
    $('#fault-id').textContent = selected.id.toUpperCase()
    $('#failsafes').disabled = !['live', 'demo'].includes(mode)
    $('#failsafes').classList.toggle('active', !!faultLabel)
    const message = faultLabel || selected.faultNotice || 'Choose a simulated event'
    if ($('#fault-status').textContent !== message) $('#fault-status').textContent = message
    for (const button of faults) {
      const action = button.dataset.fault
      button.disabled = !stopFaults.includes(action) && (action === 'clear'
        ? mode === 'live' && !selected.state
        : !ready() || !!owner || !!busy || !!selected.pending)
    }
    manual.disabled = !owner && (!ready() || !!busy || !!selected.pending)
    manual.setAttribute('aria-checked', armed)
    for (const button of pad) button.disabled = !armed
    $('#stop').disabled = $('#stop-fleet').disabled = !['live', 'demo'].includes(mode)
    const hint = mode === 'offline' ? 'Connect to enable control' : mode === 'connecting' ? 'Connecting…'
      : fault ? faultLabel + ' · Clear via Failsafes'
      : !p ? 'Waiting for odometry' : !ready() ? 'Waiting for line follower'
      : busy ? 'Another pendant is active' : armed ? 'Hold a direction to move'
      : owner ? 'Requesting control…' : notice || (selected.state?.goal ? 'Manual mode cancels the route' : 'Enable manual control to drive')
    if ($('#drive-hint').textContent !== hint) $('#drive-hint').textContent = hint
  }

  bindSpeed(velocity)
  bindSpeed(rotation)
  return {
    previewWorld(name) {
      if (!worlds.has(name)) return
      demoWorld = name
      if (mode !== 'demo') return
      world.value = name
      world.onchange()
    },
    setVisible(visible) {
      clearInterval(updateTimer)
      updateTimer = null
      if (visible) {
        lastUpdate = performance.now()
        updateTimer = setInterval(update, 100)
      } else {
        disarm()
        navigation.clear()
      }
      bridge.setVisible(visible)
    },
  }
}
