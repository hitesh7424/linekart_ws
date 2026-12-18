import { createBridge } from './bridge.js';
import { createNavMap, quatFromYaw, yawFromQuat } from './nav-map.js';
import { createScanMap, validRanges } from './scan-map.js';
import { createCameraStreams, imageBytes } from './camera-streams.js';
const $ = selector => document.querySelector(selector);
const $$ = selector => [...document.querySelectorAll(selector)];
const keys = {
  KeyW: 'forward',
  ArrowUp: 'forward',
  KeyS: 'back',
  ArrowDown: 'back',
  KeyA: 'left',
  ArrowLeft: 'left',
  KeyD: 'right',
  ArrowRight: 'right'
};
const sections = {
  overview: 'Overview',
  navigation: 'Autonomous navigation',
  manual: 'Manual driving',
  sensors: 'Sensors',
  cameras: 'Cameras',
  docking: 'Docking',
  diagnostics: 'Diagnostics',
  settings: 'Settings'
};
const fresh = (at, limit = 1500) => Number.isFinite(at) && performance.now() - at < limit;
const finite = value => typeof value === 'number' && Number.isFinite(value);
const format = (value, digits, unit) => finite(value) ? `${value.toFixed(digits)} ${unit}` : '—';
const degrees = radians => radians * 180 / Math.PI;
const blankControl = () => ({
  mode: 'UNKNOWN',
  active_source: '—',
  estop: false,
  faults: [],
  sensor_health: {}
});
const compose = (a, b) => ({
  x: a.x + Math.cos(a.yaw) * b.x - Math.sin(a.yaw) * b.y,
  y: a.y + Math.sin(a.yaw) * b.x + Math.cos(a.yaw) * b.y,
  yaw: a.yaw + b.yaw
});
const invert = p => ({
  x: -Math.cos(p.yaw) * p.x - Math.sin(p.yaw) * p.y,
  y: Math.sin(p.yaw) * p.x - Math.cos(p.yaw) * p.y,
  yaw: -p.yaw
});
const pose2d = p => ({
  x: p.position.x,
  y: p.position.y,
  yaw: yawFromQuat(p.orientation)
});
const readJson = message => {
  try {
    return JSON.parse(message.data);
  } catch {
    return null;
  }
};
export function createDashboard() {
  const dashboard = $('#dashboard'),
    content = $('#dashboard-content'),
    manual = $('#manual'),
    stop = $('#stop');
  const pad = $$('[data-drive]'),
    raise = $('#raise-plate'),
    lower = $('#lower-plate'),
    speed = $('#velocity'),
    turn = $('#rotation'),
    namespace = $('#robot-namespace');
  const draw = createScanMap($('#scan-map')),
    cameras = createCameraStreams();
  let mode,
    visible = false,
    section = 'overview',
    held,
    armed = false,
    armRequestedAt,
    watchdog,
    prefix = '',
    moving = false;
  let control = blankControl(),
    dock = null,
    aruco = null,
    navState = '—',
    activeNav = null,
    activeDock = null,
    navFeedback = null,
    stopRequested = false;
  let odomAt, filtAt, liftAt, scanAt, irAt, relayAt, mapAt, controlAt, dockAt, arucoAt, imuAt, globalAt, localAt;
  let lastOdom = null,
    lastFiltered = null,
    lastScan = null,
    lastGlobal = null,
    lastLocal = null,
    mapFrame = 'map';
  const transforms = new Map(),
    events = [];
  const topic = name => prefix + name;
  const connected = () => mode === 'live';
  const controlFresh = () => fresh(controlAt);
  const ready = () => connected() && controlFresh() && !control.estop && !control.fault_latched && control.mode === 'MANUAL' && fresh(odomAt) && fresh(relayAt);
  const canRequestManual = () => connected() && controlFresh() && !control.estop && !control.fault_latched && fresh(odomAt) && fresh(liftAt);
  const liftReady = () => ready() && fresh(liftAt) && !moving && !held;

  function event(message) {
    if (!message || events[0]?.message === message) return;
    events.unshift({
      message,
      time: new Date().toLocaleTimeString()
    });
    events.splice(40);
    $('#latest-event').textContent = message;
    $('#event-log').replaceChildren(...events.map(entry => {
      const item = document.createElement('li');
      item.textContent = `${entry.time} · ${entry.message}`;
      return item;
    }));
  }
  const navMap = createNavMap($('#nav-map'), goal => {
    $('#nav-goal-readout').textContent = goal ? `Goal ${goal.x.toFixed(2)}, ${goal.y.toFixed(2)} m · ${Math.round(degrees(goal.yaw))}°` : 'No goal selected';
    if (goal) {
      $('#goal-x').value = goal.x.toFixed(2);
      $('#goal-y').value = goal.y.toFixed(2);
      $('#goal-yaw').value = Math.round(degrees(goal.yaw));
    }
    render();
  });

  function subscribe(socket) {
    prefix = namespace.value.trim().replace(/^\/+|\/+$/g, '');
    prefix = prefix ? '/' + prefix : '';
    mapFrame = prefix ? `${prefix.slice(1)}/map` : 'map';
    const qos = {
      depth: 1,
      history: 'keep_last',
      durability: 'volatile'
    };
    for (const [name, type] of [['/web/drive', 'geometry_msgs/msg/Twist'], ['/web/lift', 'std_msgs/msg/Float64'], ['/control/estop', 'std_msgs/msg/Bool'], ['/control/mode_request', 'std_msgs/msg/String']]) socket.send(JSON.stringify({
      op: 'advertise',
      topic: topic(name),
      type,
      qos
    }));
    const subscriptions = [['/web/ready', 'std_msgs/msg/Bool'], ['/control/status', 'std_msgs/msg/String'], ['/odom', 'nav_msgs/msg/Odometry'], ['/odometry/filtered', 'nav_msgs/msg/Odometry'], ['/joint_states', 'sensor_msgs/msg/JointState'], ['/scan', 'sensor_msgs/msg/LaserScan'], ['/imu/data', 'sensor_msgs/msg/Imu'], ['/map', 'nav_msgs/msg/OccupancyGrid'], ['/plan', 'nav_msgs/msg/Path'], ['/local_plan', 'nav_msgs/msg/Path'], ['/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray'], ['/docking/status', 'std_msgs/msg/String'], ['/perception/aruco/status', 'std_msgs/msg/String'], ['/tf', 'tf2_msgs/msg/TFMessage'], ['/tf_static', 'tf2_msgs/msg/TFMessage']];
    function listen(name, type) {
      const latched = name.endsWith('/tf_static') || name.endsWith('/map');
      socket.send(JSON.stringify({
        op: 'subscribe',
        topic: name,
        type,
        queue_length: 1,
        throttle_rate: 100,
        qos: {
          ...qos,
          durability: latched ? 'transient_local' : 'volatile',
          reliability: latched ? 'reliable' : 'best_effort'
        }
      }));
    }
    for (const [name, type] of subscriptions) listen(topic(name), type);
    if (prefix) {
      listen('/tf', 'tf2_msgs/msg/TFMessage');
      listen('/tf_static', 'tf2_msgs/msg/TFMessage');
    }
    cameras.connect(socket, prefix);
  }

  function resolve(from, to) {
    if (!from || !to) return null;
    const queue = [[from, {
        x: 0,
        y: 0,
        yaw: 0
      }]],
      visited = new Set([from]);
    while (queue.length) {
      const [frame, pose] = queue.shift();
      if (frame === to) return pose;
      for (const edge of transforms.values()) {
        if (!edge.static && !fresh(edge.at)) continue;
        const child = edge.parent === frame ? edge.child : edge.child === frame ? edge.parent : null;
        if (!child || visited.has(child)) continue;
        visited.add(child);
        queue.push([child, compose(pose, edge.parent === frame ? edge.pose : invert(edge.pose))]);
      }
    }
    return null;
  }

  function frame(name) {
    return prefix ? `${prefix.slice(1)}/${name}` : name;
  }

  function mapPose() {
    const base = resolve(mapFrame, frame('base_footprint')) || resolve(mapFrame, frame('base_link'));
    if (base) return base;
    const odom = fresh(filtAt) ? lastFiltered : fresh(odomAt) ? lastOdom : null;
    if (odom) {
      const tf = resolve(mapFrame, odom.frame);
      if (tf) return compose(tf, odom.pose);
    }
    return null;
  }

  function updateMapOverlays() {
    const pose = mapPose();
    navMap.setPose(pose);
    const scanPose = lastScan && fresh(scanAt) ? resolve(mapFrame, lastScan.header?.frame_id?.replace(/^\/+/, '') || frame('lidar_link')) : null;
    const points = [];
    if (scanPose && Array.isArray(lastScan.ranges)) for (const [i, range] of lastScan.ranges.entries()) {
      if (!finite(range) || range < lastScan.range_min || range > lastScan.range_max) continue;
      const angle = lastScan.angle_min + i * lastScan.angle_increment + scanPose.yaw;
      if (finite(angle)) points.push({
        x: scanPose.x + range * Math.cos(angle),
        y: scanPose.y + range * Math.sin(angle)
      });
    }
    navMap.setScan(points);
    function mapPath(message, at, limit) {
      if (!message || !fresh(at, limit)) return {
        poses: []
      };
      const source = message.header?.frame_id?.replace(/^\/+/, '') || mapFrame;
      const transform = resolve(mapFrame, source);
      if (!transform) return {
        poses: []
      };
      return {
        poses: (message.poses || []).filter(p => finite(p.pose?.position?.x) && finite(p.pose?.position?.y)).map(p => ({
          pose: {
            position: compose(transform, {
              x: p.pose.position.x,
              y: p.pose.position.y,
              yaw: 0
            })
          }
        }))
      };
    }
    navMap.setGlobalPath(mapPath(lastGlobal, globalAt, 5000));
    navMap.setLocalPath(mapPath(lastLocal, localAt, 2000));
  }

  function publish(name, msg, stopCommand = false) {
    const socket = bridge.socket;
    if (socket?.readyState !== WebSocket.OPEN || !stopCommand && socket.bufferedAmount > 4096) return false;
    socket.send(JSON.stringify({
      op: 'publish',
      topic: topic(name),
      msg
    }));
    return true;
  }
  const velocity = (linear = 0, angular = 0) => publish('/web/drive', {
    linear: {
      x: linear,
      y: 0,
      z: 0
    },
    angular: {
      x: 0,
      y: 0,
      z: angular
    }
  }, !linear && !angular);

  function release() {
    if (!held) return;
    held.button.classList.remove('active');
    held = null;
    velocity();
  }

  function disarm(requestStop = false) {
    if (held) release();else if (requestStop) velocity();
    armed = false;
    armRequestedAt = undefined;
  }

  function render() {
    const live = connected(),
      known = live && controlFresh(),
      active = ready(),
      safe = known && !control.estop && !control.fault_latched && !['FAULT', 'ESTOP'].includes(control.mode);
    if (armed && !active) disarm(true);
    if (armRequestedAt && active) {
      armed = true;
      armRequestedAt = undefined;
    }
    if (armRequestedAt && !fresh(armRequestedAt, 3000)) {
      armRequestedAt = undefined;
      event('Manual mode request timed out');
    }
    manual.disabled = !active && !canRequestManual();
    manual.setAttribute('aria-checked', String(armed));
    manual.textContent = armed ? 'Drive enabled' : armRequestedAt ? 'Requesting manual mode…' : 'Enable drive';
    stop.disabled = !live;
    pad.forEach(button => button.disabled = !(armed && active));
    raise.disabled = lower.disabled = !liftReady();
    const current = known ? control.mode : live ? 'AWAITING STATUS' : mode === 'connecting' ? 'CONNECTING' : 'DISCONNECTED';
    $('#control-mode').textContent = current;
    $('#control-mode').dataset.state = current;
    $('#active-source').textContent = known ? control.active_source || '—' : '—';
    $('#control-faults').textContent = known ? control.faults?.join(', ') || 'None' : '—';
    const health = control.sensor_health || {};
    $('#sensor-health').textContent = known ? ['odom', 'joints', 'scan', 'imu', 'localization'].map(k => `${k}: ${health[k] === true ? 'OK' : health[k] === false ? 'Lost' : '—'}`).join(' · ') : '—';
    $('#health-summary').textContent = known ? `Health · ${Object.values(health).filter(Boolean).length}/${Object.keys(health).length} reported healthy` : 'Health · awaiting status';
    $('#estop-btn').disabled = !live;
    $('#estop-btn').textContent = known && control.estop ? 'E-STOP ACTIVE' : stopRequested ? 'E-STOP REQUESTED' : 'EMERGENCY STOP';
    $('#estop-reset-btn').disabled = !known || !control.estop;
    $('#estop-reset-btn').hidden = !(known && control.estop);
    $('#fault-reset').disabled = !known || !control.fault_latched;
    $('#nav-state').textContent = known && control.estop ? 'Emergency stopped' : live ? navState : 'Disconnected';
    $('#nav-map-status').textContent = !live ? 'Disconnected' : mapAt ? `Map received · ${Math.floor((performance.now() - mapAt) / 1000)} s ago` : 'Waiting for /map';
    $('#map-empty').hidden = Boolean(live && mapAt);
    $('#map-empty strong').textContent = live ? 'Waiting for occupancy grid' : 'Map unavailable';
    $('#map-empty span').textContent = live ? 'Start mapping or navigation to receive /map.' : 'Connect to ROS 2 to receive an occupancy grid.';
    $('#nav-start').disabled = !safe || !mapAt || !navMap.getGoal() || !!activeNav || !!activeDock || fresh(dockAt) && ['NAV_TO_STAGING', 'HANDOVER', 'ACQUIRING_MARKER', 'ALIGNING_AND_APPROACHING', 'VERIFYING', 'UNDOCKING'].includes(dock?.state);
    $('#nav-cancel').disabled = !live || !activeNav || activeNav.cancel;
    $('#nav-progress').textContent = navFeedback ? `Remaining ${format(navFeedback.distance_remaining, 2, 'm')} · ${navFeedback.number_of_recoveries ?? '—'} recoveries` : navState;
    $('#map-feed').textContent = !live ? 'Disconnected' : fresh(scanAt) ? 'LiDAR live' : scanAt ? 'LiDAR stale' : 'Waiting for scan';
    if (!fresh(scanAt)) {
      draw();
      $('#lidar-distance').textContent = '—';
      navMap.setScan([]);
    }
    for (const [at, ids] of [[odomAt, ['linear', 'angular', 'pose', 'raw-yaw']], [filtAt, ['pose-filtered', 'ekf-yaw']], [liftAt, ['lift-height']], [irAt, ['ir-distance']], [imuAt, ['imu-accel', 'imu-gyro']]]) if (!fresh(at)) ids.forEach(id => $('#' + id).textContent = '—');
    if (!fresh(globalAt, 5000)) navMap.setGlobalPath({});
    if (!fresh(localAt, 2000)) navMap.setLocalPath({});
    const dockLive = live && fresh(dockAt),
      markerLive = live && fresh(arucoAt),
      dockBusy = dockLive && ['NAV_TO_STAGING', 'HANDOVER', 'ACQUIRING_MARKER', 'ALIGNING_AND_APPROACHING', 'VERIFYING', 'UNDOCKING'].includes(dock.state);
    $('#dock-state').textContent = !live ? 'Disconnected' : dockLive ? dock.state : 'Awaiting docking status';
    $('#dock-progress').textContent = dockLive && finite(dock.progress) ? `${Math.round(dock.progress * 100)}%` : '—';
    $('#dock-marker').textContent = markerLive ? aruco.detected ? `ID ${aruco.target_marker_id} · ${format(aruco.forward_z_m, 2, 'm')}` : aruco.reason || 'Marker unavailable' : '—';
    $('#dock-alignment').textContent = dockLive ? dock.alignment_ok ? 'Aligned' : 'Not aligned' : '—';
    $('#dock-failure').textContent = dockLive ? dock.failure_reason || 'None' : '—';
    $('#dock-distance').textContent = dockLive ? format(dock.forward_distance_m, 3, 'm') : '—';
    $('#dock-lateral').textContent = dockLive && finite(dock.lateral_error_m) ? format(dock.lateral_error_m * 1000, 1, 'mm') : '—';
    $('#dock-bearing').textContent = dockLive && finite(dock.yaw_error_rad) ? format(degrees(dock.yaw_error_rad), 1, '°') : '—';
    $('#dock-start').disabled = !safe || !dockLive || dockBusy || !!activeDock || !!activeNav;
    $('#undock-start').disabled = $('#dock-start').disabled;
    $('#dock-cancel').disabled = !live || !activeDock || activeDock.cancel;
    const stage = $$('[data-dock-step]'),
      index = stage.findIndex(el => el.dataset.dockStep === dock?.state);
    stage.forEach((el, i) => {
      el.classList.toggle('active', dockLive && i === index);
      el.classList.toggle('complete', dockLive && (i < index || dock.state === 'DOCKED'));
    });
    cameras.render(live);
  }

  function setMode(next, status) {
    disarm(true);
    mode = dashboard.dataset.mode = next;
    control = blankControl();
    dock = aruco = null;
    navState = next === 'live' ? 'Idle' : 'Disconnected';
    activeNav = activeDock = navFeedback = null;
    stopRequested = false;
    odomAt = filtAt = liftAt = scanAt = irAt = relayAt = mapAt = controlAt = dockAt = arucoAt = imuAt = globalAt = localAt = undefined;
    lastOdom = lastFiltered = lastScan = lastGlobal = lastLocal = null;
    transforms.clear();
    navMap.clear();
    cameras.disconnect();
    namespace.disabled = next !== 'offline';
    $('#bridge-status').textContent = status;
    $('#connect').textContent = next === 'offline' ? 'Connect' : 'Disconnect';
    $('#nav-goal-readout').textContent = 'No goal selected';
    $('#goal-x').value = $('#goal-y').value = $('#goal-yaw').value = '';
    $('#lift-status').textContent = 'Stop driving before moving the plate.';
    event(status);
    render();
  }

  function handleResponse(message) {
    if (message.op === 'status') {
      if (message.level === 'error' || message.level === 'warning') event(`Bridge: ${message.msg}`);
      return;
    }
    if (message.op === 'service_response') {
      event(message.values?.message || `Service ${message.result ? 'completed' : 'failed'}`);
      return;
    }
    const action = message.id === activeNav?.id ? activeNav : message.id === activeDock?.id ? activeDock : null;
    if (!action) return;
    if (message.op === 'action_feedback') {
      if (action === activeNav) {
        navFeedback = message.values;
        navState = action.cancel ? 'Cancellation requested' : 'Navigating';
      }
      return;
    }
    if (message.op === 'action_result') {
      const result = message.status === 4 && message.result ? 'Succeeded' : message.status === 5 ? 'Cancelled' : 'Failed';
      if (action === activeNav) {
        navState = result;
        activeNav = null;
        navFeedback = null;
      } else activeDock = null;
      event(`${action.label}: ${result}${message.values?.error_msg ? ` · ${message.values.error_msg}` : ''}`);
    }
  }

  function receive(name, message) {
    if (name === null) {
      handleResponse(message);
      render();
      return;
    }
    const now = performance.now(),
      relative = name.startsWith(prefix) ? name.slice(prefix.length) : name;
    if (relative === '/web/ready') relayAt = message.data === true ? now : undefined;else if (relative === '/control/status') {
      const data = readJson(message);
      if (data) {
        if (data.mode !== control.mode) event(`Robot mode · ${data.mode}`);
        control = data;
        controlAt = now;
        if (control.estop) stopRequested = false;
      }
    } else if (relative === '/odom' || relative === '/odometry/filtered') {
      const p = message.pose?.pose;
      if (!finite(p?.position?.x) || !finite(p?.position?.y)) return;
      const raw = relative === '/odom',
        data = {
          frame: message.header?.frame_id?.replace(/^\/+/, '') || frame('odom'),
          pose: pose2d(p)
        };
      if (raw) {
        const linear = message.twist?.twist?.linear?.x,
          angular = message.twist?.twist?.angular?.z;
        if (!finite(linear) || !finite(angular)) return;
        odomAt = now;
        lastOdom = data;
        moving = Math.abs(linear) > .04 || Math.abs(angular) > .08;
        $('#linear').textContent = format(linear, 2, 'm/s');
        $('#angular').textContent = format(angular, 2, 'rad/s');
      } else {
        filtAt = now;
        lastFiltered = data;
      }
      $(raw ? '#pose' : '#pose-filtered').textContent = `${p.position.x.toFixed(2)} / ${p.position.y.toFixed(2)} m`;
      $(raw ? '#raw-yaw' : '#ekf-yaw').textContent = format(degrees(data.pose.yaw), 1, '°');
      updateMapOverlays();
    } else if (relative === '/tf' || relative === '/tf_static') {
      for (const tr of message.transforms || []) {
        const parent = tr.header?.frame_id?.replace(/^\/+/, ''),
          child = tr.child_frame_id?.replace(/^\/+/, ''),
          p = tr.transform?.translation;
        if (parent && child && finite(p?.x) && finite(p?.y)) transforms.set(`${parent}->${child}`, {
          parent,
          child,
          pose: {
            x: p.x,
            y: p.y,
            yaw: yawFromQuat(tr.transform.rotation)
          },
          at: now,
          static: relative === '/tf_static'
        });
      }
      updateMapOverlays();
    } else if (relative === '/map') {
      if (navMap.setMap(message)) {
        mapAt = now;
        mapFrame = message.header?.frame_id?.replace(/^\/+/, '') || frame('map');
        updateMapOverlays();
      }
    } else if (relative === '/plan') {
      globalAt = now;
      lastGlobal = message;
      updateMapOverlays();
    } else if (relative === '/local_plan') {
      localAt = now;
      lastLocal = message;
      updateMapOverlays();
    } else if (relative === '/navigate_to_pose/_action/status' && !activeNav) {
      const last = message.status_list?.at(-1);
      navState = {
        1: 'Planning',
        2: 'Navigating',
        3: 'Cancelling',
        4: 'Goal reached',
        5: 'Goal cancelled',
        6: 'Failed'
      }[last?.status] || 'Idle';
    } else if (relative === '/joint_states') {
      const height = message.position?.[message.name?.indexOf('top_plate_joint')];
      if (finite(height)) {
        liftAt = now;
        $('#lift-height').textContent = format(Math.max(0, height) * 1000, 0, 'mm');
      }
    } else if (relative === '/scan') {
      const ranges = validRanges(message);
      scanAt = now;
      lastScan = message;
      draw(message);
      $('#lidar-distance').textContent = ranges.length ? format(Math.min(...ranges), 2, 'm') : 'No return';
      updateMapOverlays();
    } else if (relative === '/imu/data') {
      const a = message.linear_acceleration,
        w = message.angular_velocity;
      const values = v => [v?.x, v?.y, v?.z].every(finite) ? [v.x, v.y, v.z].map(n => n.toFixed(2)).join(' / ') : '—';
      imuAt = now;
      $('#imu-accel').textContent = values(a);
      $('#imu-gyro').textContent = values(w);
    } else if (relative === '/docking/status') {
      const data = readJson(message);
      if (data) {
        if (data.state !== dock?.state) event(`Docking · ${data.state}`);
        dock = data;
        dockAt = now;
        const sel = $('#dock-station');
        if (Array.isArray(dock.stations) && dock.stations.length && dock.stations.join('|') !== [...sel.options].map(o => o.value).join('|')) {
          const previous = sel.value;
          sel.replaceChildren(...dock.stations.filter(s => typeof s === 'string').map(s => new Option(s, s)));
          if ([...sel.options].some(o => o.value === previous)) sel.value = previous;
        }
      }
    } else if (relative === '/perception/aruco/status') {
      const data = readJson(message);
      if (data) {
        aruco = data;
        arucoAt = now;
      }
    } else {
      cameras.receive(relative, message);
      if (relative === '/ir_sensor/image_raw') {
        try {
          const bytes = imageBytes(message.data);
          if (bytes?.length) {
            irAt = now;
            let sum = 0;
            for (const value of bytes) sum += value;
            $('#ir-distance').textContent = `${Math.round(sum / bytes.length)}/255`;
          }
        } catch {}
      }
    }
    render();
  }
  const bridge = createBridge(setMode, receive, subscribe);

  function drive() {
    if (!held) return;
    if (!ready() || !armed) {
      disarm(true);
      return;
    }
    const direction = held.button.dataset.drive;
    const v = direction === 'forward' ? +speed.value : direction === 'back' ? -speed.value : 0,
      w = direction === 'left' ? +turn.value : direction === 'right' ? -turn.value : 0;
    if (!velocity(v, w)) disarm(true);
  }

  function press(button, input) {
    if (section !== 'manual' || !armed || !ready() || held || !button) return;
    held = {
      button,
      input
    };
    button.classList.add('active');
    drive();
    render();
  }
  for (const button of pad) {
    button.oncontextmenu = e => e.preventDefault();
    button.onpointerdown = e => {
      if (e.button !== 0 || held) return;
      e.preventDefault();
      button.setPointerCapture(e.pointerId);
      press(button, e.pointerId);
    };
    button.onpointerup = button.onpointercancel = button.onlostpointercapture = e => {
      if (held?.input === e.pointerId) {
        release();
        render();
      }
    };
    button.onpointermove = e => {
      if (held?.input === e.pointerId && !button.contains(document.elementFromPoint(e.clientX, e.clientY))) {
        release();
        render();
      }
    };
  }
  manual.onclick = () => {
    if (armed || armRequestedAt) disarm(true);else if (ready()) armed = true;else if (canRequestManual() && publish('/control/mode_request', {
      data: 'MANUAL'
    })) {
      armRequestedAt = performance.now();
      event('Manual mode requested');
    }
    render();
  };
  stop.onclick = () => {
    disarm(true);
    render();
  };
  $('#estop-btn').onclick = () => {
    disarm(true);
    stopRequested = publish('/control/estop', {
      data: true
    }, true);
    event(stopRequested ? 'Emergency stop request sent' : 'Emergency stop request could not be sent');
    render();
  };
  $('#estop-reset-btn').onclick = () => {
    if (controlFresh() && control.estop) {
      publish('/control/estop', {
        data: false
      }, true);
      event('Emergency stop reset requested');
    }
  };
  $('#fault-reset').onclick = () => {
    if (controlFresh() && control.fault_latched && bridge.socket?.readyState === WebSocket.OPEN) bridge.socket.send(JSON.stringify({
      op: 'call_service',
      id: `fault_${Date.now()}`,
      service: topic('/control/fault_reset'),
      type: 'std_srvs/srv/Trigger',
      args: {}
    }));
  };

  function sendAction(name, type, args, label) {
    const socket = bridge.socket;
    if (socket?.readyState !== WebSocket.OPEN) return null;
    disarm(true);
    const action = {
      id: `${name.slice(1)}_${Date.now()}`,
      name,
      label,
      cancel: false
    };
    socket.send(JSON.stringify({
      op: 'send_action_goal',
      id: action.id,
      action: topic(name),
      action_type: type,
      args,
      feedback: true
    }));
    event(`${label} requested`);
    return action;
  }

  function cancelAction(action) {
    if (!action || action.cancel || bridge.socket?.readyState !== WebSocket.OPEN) return;
    bridge.socket.send(JSON.stringify({
      op: 'cancel_action_goal',
      id: action.id,
      action: topic(action.name)
    }));
    action.cancel = true;
    event(`${action.label}: cancellation requested`);
    render();
  }
  $('#nav-start').onclick = () => {
    const goal = navMap.getGoal();
    if (!goal || $('#nav-start').disabled) return;
    activeNav = sendAction('/navigate_to_pose', 'nav2_msgs/action/NavigateToPose', {
      pose: {
        header: {
          frame_id: mapFrame
        },
        pose: {
          position: {
            x: goal.x,
            y: goal.y,
            z: 0
          },
          orientation: quatFromYaw(goal.yaw)
        }
      }
    }, 'Navigation');
    navState = 'Goal submitted';
    render();
  };
  $('#nav-cancel').onclick = () => {
    if (activeNav) {
      navState = 'Cancellation requested';
      cancelAction(activeNav);
    }
  };
  $('#dock-start').onclick = () => {
    if (!$('#dock-start').disabled) activeDock = sendAction('/dock_robot', 'nav2_msgs/action/DockRobot', {
      use_dock_id: true,
      dock_id: $('#dock-station').value,
      navigate_to_staging_pose: true,
      max_staging_time: 60
    }, 'Docking');
    render();
  };
  $('#undock-start').onclick = () => {
    if (!$('#undock-start').disabled) activeDock = sendAction('/undock_robot', 'nav2_msgs/action/UndockRobot', {
      dock_type: '',
      max_undocking_time: 30
    }, 'Undocking');
    render();
  };
  $('#dock-cancel').onclick = () => cancelAction(activeDock);
  for (const [button, target] of [[raise, .045], [lower, 0]]) button.onclick = () => {
    if (!liftReady()) return;
    disarm();
    $('#lift-status').textContent = publish('/web/lift', {
      data: target
    }) ? `Lift target sent · ${Math.round(target * 1000)} mm` : 'Lift target could not be sent.';
    render();
  };
  for (const [input, unit] of [[speed, 'm/s'], [turn, 'rad/s']]) input.oninput = () => {
    $(`#${input.id}-value`).textContent = format(Number(input.value), 2, unit);
  };
  window.addEventListener('keydown', event => {
    if (!visible || section !== 'manual' || event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.code === 'Escape' && armed) {
      event.preventDefault();
      disarm(true);
      render();
      return;
    }
    if (event.target.closest('input,textarea,select,[contenteditable]')) return;
    if (event.code === 'Space' && armed && !event.target.closest('button')) {
      event.preventDefault();
      disarm(true);
      render();
      return;
    }
    const direction = keys[event.code] || event.code === 'Enter' && event.target.dataset.drive;
    if (!armed || !direction) return;
    event.preventDefault();
    if (!event.repeat) press(pad.find(button => button.dataset.drive === direction), event.code);
  });
  window.addEventListener('keyup', event => {
    if (held?.input === event.code) {
      release();
      render();
    }
  });
  window.addEventListener('blur', () => {
    disarm();
    render();
  });
  window.addEventListener('pagehide', () => disarm());
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
      disarm();
      render();
    }
  });
  $$('[data-map-mode]').forEach(button => button.onclick = () => {
    navMap.setMode(button.dataset.mapMode);
    $$('[data-map-mode]').forEach(el => el.setAttribute('aria-pressed', String(el === button)));
  });
  $$('[data-map-layer]').forEach(input => input.onchange = () => navMap.setLayer(input.dataset.mapLayer, input.checked));
  $('#map-zoom-in').onclick = () => navMap.zoom(1.25);
  $('#map-zoom-out').onclick = () => navMap.zoom(.8);
  $('#map-fit').onclick = () => navMap.fit();
  $('#map-center').onclick = () => navMap.recenter();
  $('#map-full').onclick = () => $('#nav-card').classList.toggle('map-expanded');
  $('#goal-preview').onclick = () => {
    const inputs = ['#goal-x', '#goal-y', '#goal-yaw'].map(id => $(id).value);
    if (inputs.some(value => value === '')) return;
    if (!navMap.setGoal({
      x: Number(inputs[0]),
      y: Number(inputs[1]),
      yaw: Number(inputs[2]) * Math.PI / 180
    })) event('Goal is outside the available map');
  };

  function toggleConnection(open) {
    $('#connection-panel').hidden = !open;
    $('#connection-toggle').setAttribute('aria-expanded', String(open));
  }
  $('#connection-toggle').onclick = () => toggleConnection($('#connection-panel').hidden);
  $('#dashboard-collapse').onclick = () => $('#dashboard-collapse').setAttribute('aria-expanded', String(!content.classList.toggle('sidebar-collapsed')));
  $('#mobile-dashboard-more').onclick = () => $('#mobile-dashboard-more').setAttribute('aria-expanded', String($('#dashboard-sidebar').classList.toggle('mobile-more-open')));

  function setSection(value) {
    const next = Object.hasOwn(sections, value) ? value : 'overview';
    if (next !== section) {
      disarm(true);
      $('#nav-card').classList.remove('map-expanded');
    }
    section = next;
    $('#dashboard-sidebar').classList.remove('mobile-more-open');
    $('#mobile-dashboard-more').setAttribute('aria-expanded','false');
    content.dataset.section = section;
    $('#dashboard-title').textContent = sections[section];
    $('#dock-card h2').textContent = section === 'cameras' ? 'Live cameras' : section === 'sensors' ? 'Downward IR camera' : 'Docking & Center Camera';
    $$('[data-section-link]').forEach(link => {
      if (link.dataset.sectionLink === section) link.setAttribute('aria-current', 'page');else link.removeAttribute('aria-current');
    });
    toggleConnection(section === 'settings');
    cameras.setSection(section);
    navMap.refresh();
    render();
  }
  setMode('offline', 'Connect to the local Robo bridge.');
  return {
    setSection,
    refresh: () => navMap.refresh(),
    setVisible(active) {
      if (visible === active) return;
      visible = active;
      clearInterval(watchdog);
      if (active) watchdog = setInterval(() => {
        drive();
        updateMapOverlays();
        render();
      }, 100);else disarm(true);
      bridge.setVisible(active);
    }
  };
}
