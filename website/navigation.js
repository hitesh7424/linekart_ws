import factory from 'virtual:factory'

const { nodes, stations, nextHop } = factory
const stationNames = Object.keys(stations)
const nodeNames = Object.keys(nodes)
const distance = (x, y, pair) => Math.hypot(x - pair[0], y - pair[1])
const nearest = (names, score) => names.reduce((a, b) => score(b) < score(a) ? b : a)
const nearestNode = (x, y) => nearest(nodeNames, id => distance(x, y, nodes[id]))

function destination(name) {
  if (Object.hasOwn(stations, name)) {
    const label = name.replaceAll('_', ' ').replace(/^./, c => c.toUpperCase())
    return { name, node: stations[name], label }
  }
  if (Object.hasOwn(nodes, name)) {
    return { name, node: name, label: 'Waypoint · ' + coordinates(name) }
  }
  return null
}

function coordinates(node) {
  return nodes[node].map(value => value.toFixed(2)).join(', ') + ' m'
}

// Match LineFollower._set_point_goal, including its one-metre station preference.
function pointGoal(x, y) {
  const station = nearest(stationNames, key => distance(x, y, nodes[stations[key]]))
  if (distance(x, y, nodes[stations[station]]) < 1) return destination(station)
  return { ...destination(nearestNode(x, y)), point: { x, y, z: 0 } }
}

function preview(pose, target) {
  if (!pose || !target) return []
  let node = nearestNode(pose.x, pose.y)
  const path = [nodes[node]]
  while (node !== target.node) {
    node = nextHop[node][target.node]
    path.push(nodes[node])
  }
  return path
}

export function plannedPath(robot) {
  const active = destination(robot.state?.goal)
  const last = robot.path.at(-1)
  return active && last && distance(...nodes[active.node], last) < 0.01 ? robot.path : []
}

export function cancelNavigation(robot, demo) {
  robot.pending = null
  robot.goalNotice = ''
  if (demo) {
    robot.state = null
    robot.path = []
    robot.pose.linear = robot.pose.angular = 0
  }
}

export function updateNavigation(robot, now, demoSeconds) {
  if (robot.pending) {
    if (robot.state?.goal === robot.pending.name) robot.pending = null
    else if (now - robot.pending.sent > 3000) {
      robot.pending = null
      robot.goalNotice = 'Goal unconfirmed'
    }
  }
  if (!demoSeconds || !robot.path.length) return
  const p = robot.pose
  const [x, y] = robot.path[0]
  const remaining = Math.hypot(x - p.x, y - p.y)
  const step = Math.min(remaining, demoSeconds * 0.8)
  if (remaining > 0) {
    p.yaw = Math.atan2(y - p.y, x - p.x)
    p.linear = 0.8
    p.x += step * Math.cos(p.yaw)
    p.y += step * Math.sin(p.yaw)
  }
  if (remaining <= step) robot.path.shift()
  if (!robot.path.length) {
    cancelNavigation(robot, true)
    robot.goalNotice = 'Arrived'
  }
}

export function createNavigation(selectedRobot, dispatch, stop) {
  const picker = document.querySelector('#destination')
  const send = document.querySelector('#send-goal')
  const cancel = document.querySelector('#cancel-goal')
  const home = document.querySelector('#return-home')
  const status = document.querySelector('#goal-status')
  const custom = new Option('', 'point')
  for (const name of stationNames) picker.add(new Option(destination(name).label, name))
  let draft, unavailable

  function choose(goal) {
    draft = goal
    custom.remove()
    if (goal?.point) {
      custom.text = goal.label
      picker.add(custom)
    }
    picker.value = goal?.point ? 'point' : goal?.name || ''
    selectedRobot().goalNotice = ''
    send.disabled = true
  }

  picker.onchange = () => choose(destination(picker.value))
  send.onclick = () => {
    if (draft && dispatch(draft, preview(selectedRobot().pose, draft))) choose(null)
  }
  cancel.onclick = () => stop()
  function homeGoal(robot) {
    const configured = robot.state?.home_station
    const station = configured ?? 'charging_' + Number(robot.id.slice(2))
    if (!Object.hasOwn(stations, station)) return null
    return { ...destination(station), returnHome: !!configured }
  }
  function returnHome() {
    const robot = selectedRobot()
    const target = homeGoal(robot)
    if (!unavailable && target && dispatch(target, preview(robot.pose, target))) choose(null)
  }
  home.onclick = returnHome

  return {
    clear: () => choose(null),
    returnHome,
    setWorld(reason) {
      choose(null)
      unavailable = reason
      picker.disabled = !!reason
      picker.options[0].text = reason ? 'Routing unavailable' : 'Choose destination'
    },
    pick(x, y, station) {
      if (unavailable) return
      choose(station ? destination(station) : pointGoal(x, y))
    },
    render(robot, available, connected) {
      const goal = robot.state?.goal
      const active = destination(goal)
      const target = draft || robot.pending || active
      const label = robot.id.toUpperCase()
      const dock = homeGoal(robot)
      home.disabled = !!unavailable || !available || !dock || dock.name === goal
      home.title = unavailable || (!available ? 'Release manual control or check signal and faults'
        : dock ? label + ' → ' + dock.label : 'Unknown home station')
      send.textContent = (goal ? 'Reroute ' : 'Send ') + label
      send.disabled = !draft || !available || draft.name === goal
      cancel.disabled = !connected || !(goal || robot.pending || robot.goalNotice === 'Goal unconfirmed')
      if (unavailable) {
        if (status.textContent !== unavailable) status.textContent = unavailable
        return { path: [] }
      }
      const hint = robot.pending ? 'Awaiting controller…'
        : draft && !available ? 'Release manual control or check signal'
        : draft ? coordinates(draft.node)
        : robot.goalNotice || (goal ? label + ' → ' + (active?.label || goal) : 'Tap map to preview')
      if (status.textContent !== hint) status.textContent = hint
      return {
        pin: target && nodes[target.node],
        path: draft || robot.pending ? preview(robot.pose, target) : plannedPath(robot),
        preview: !!(draft || robot.pending),
      }
    },
  }
}
