import assert from 'node:assert/strict'
import { setTimeout as delay } from 'node:timers/promises'
import { resolve } from 'node:path'

const bridgeUrl = 'ws://127.0.0.1:9090'

async function until(condition) {
  for (let i = 0; i < 100; ++i) {
    if (await condition()) return
    await delay(30)
  }
  assert.fail('Timed out waiting for dashboard state')
}

// Intercept all commands; the tests never drive a real ROS robot.
export async function verifyDashboard(browser, site) {
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  const errors = [], frames = []
  let socket, timer, prefix = ''
  page.on('pageerror', error => errors.push(error.message))
  await page.routeWebSocket(bridgeUrl + '/', ws => {
    socket = ws
    ws.onMessage(message => {
      const frame = JSON.parse(message); frames.push(frame)
      if (frame.op === 'cancel_action_goal') ws.send(JSON.stringify({op:'action_result',id:frame.id,action:frame.action,status:5,result:true,values:{}}))
    })
  })
  const publish = (topic, msg) => socket.send(JSON.stringify({ op: 'publish', topic: prefix + topic, msg }))
  const feed = () => {
    publish('/web/ready', { data: true })
    publish('/control/status', { data: JSON.stringify({ mode: 'MANUAL', active_source: 'none', estop: false, ready: true, faults: [], sensor_health: { odom: true, joints: true, scan: true, imu: true } }) })
    publish('/joint_states', { name: ['top_plate_joint'], position: [0.045] })
    publish('/odom', {
      pose: { pose: { position: { x: 1.25, y: -0.5 } } },
      twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } },
    })
    publish('/odometry/filtered', {
      pose: { pose: { position: { x: 1.26, y: -0.49 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
    })
    publish('/tf', {
      transforms: [
        { header: { frame_id: 'map' }, child_frame_id: 'odom', transform: { translation: { x: 0.1, y: 0.2, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } } },
        { header: { frame_id: 'odom' }, child_frame_id: 'base_footprint', transform: { translation: { x: 1.26, y: -0.49, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } } },
      ],
    })
    publish('/map', {
      info: { resolution: 0.05, width: 20, height: 20, origin: { position: { x: -0.5, y: -0.5, z: 0 }, orientation: { w: 1 } } },
      data: Array(400).fill(0),
    })
    publish('/scan', { angle_min: 0, angle_increment: Math.PI / 2, range_min: 0.1, range_max: 8, ranges: [1, 2, null, 6] })
    publish('/ir_sensor/image_raw', { width: 2, height: 1, encoding: 'rgb8', data: btoa('\x80\x80\x80\x80\x80\x80') })
    publish('/docking/status', { data: JSON.stringify({ state: 'IDLE', stations: ['dock_0', 'dock_1'], progress: 0.45, alignment_ok: true, failure_reason: '' }) })
    publish('/perception/aruco/status', { data: JSON.stringify({ detected: true, target_marker_id: 0, forward_z_m: 0.65 }) })
    publish('/camera/center/image_raw', { width: 2, height: 1, encoding: 'rgb8', data: btoa('\x40\x80\xc0\x40\x80\xc0') })
    publish('/camera/left/image_raw', { width: 1, height: 1, encoding: 'bgr8', step: 3, data: [30, 20, 10] })
    publish('/camera/depth/image_raw', { width: 1, height: 1, encoding: '32FC1', step: 4, is_bigendian: 0, data: [0, 0, 128, 64] })
    publish('/imu/data', { linear_acceleration: {x: 0, y: 0, z: 9.81}, angular_velocity: {x: 0, y: 0, z: 0} })
  }
  const commands = topic => frames.filter(frame => frame.op === 'publish' && frame.topic === prefix + topic)
  const toggle = page.locator('#manual')
  try {
    await page.goto(site + '#dashboard/navigation')
    await until(() => frames.some(f => f.op === 'subscribe' && f.topic === '/odom'))
    assert.ok(await toggle.isDisabled())
    assert.ok(await page.locator('#raise-plate').isDisabled())
    timer = setInterval(feed, 125)
    feed()
    await until(() => toggle.isEnabled())
    await until(() => page.locator('#scan-map .scan-points circle').count().then(n => n === 2))
    assert.equal(await page.locator('#scan-map .scan-points circle').first().getAttribute('cy'), '-1')
    assert.equal(await page.locator('#lidar-distance').textContent(), '1.00 m')
    await until(async () => (await page.locator('#ir-distance').textContent()) === '128/255')
    assert.equal(await page.locator('#pose').textContent(), '1.25 / -0.50 m')
    assert.equal(await page.locator('#pose-filtered').textContent(), '1.26 / -0.49 m')
    assert.equal(await page.locator('#control-mode').textContent(), 'MANUAL')
    assert.equal(await page.locator('#lift-height').textContent(), '45 mm')

    // Interactive map goal + NavigateToPose + cancel
    const mapBox = await page.locator('#nav-map').boundingBox()
    await page.mouse.click(mapBox.x + mapBox.width * 0.5, mapBox.y + mapBox.height * 0.5)
    await until(() => page.locator('#nav-start').isEnabled())
    await page.locator('#nav-start').click()
    await until(() => frames.some(f => f.op === 'send_action_goal' && f.action === '/navigate_to_pose'))
    await page.locator('#nav-cancel').click()
    await until(() => frames.some(f => f.op === 'cancel_action_goal' && f.action === '/navigate_to_pose'))

    // Docking controls: Dock + Cancel + Undock
    await page.evaluate(() => location.hash = 'dashboard/docking')
    await page.locator('#dock-card').waitFor()
    await until(() => page.locator('#dock-start').isEnabled())
    assert.equal(await page.locator('#dock-alignment').textContent(), 'Aligned')
    await page.locator('#dock-start').click()
    await until(() => frames.some(f => f.op === 'send_action_goal' && f.action === '/dock_robot'))
    await page.locator('#dock-cancel').click()
    await until(() => frames.some(f => f.op === 'cancel_action_goal' && f.action === '/dock_robot'))
    await page.locator('#undock-start').click()
    await until(() => frames.some(f => f.op === 'send_action_goal' && f.action === '/undock_robot'))

    await page.locator('#dock-cancel').click()
    await until(() => frames.some(f => f.op === 'cancel_action_goal' && f.action === '/undock_robot'))
    await page.evaluate(() => location.hash = 'dashboard/cameras')
    await page.locator('#camera-select').selectOption('center')
    await until(() => frames.some(f => f.op === 'subscribe' && f.topic === '/camera/center/image_raw'))
    await until(async () => (await page.locator('#center-camera-status').textContent()).includes('2×1'))
    assert.deepEqual(await page.locator('#center-camera').evaluate(el => Array.from(el.getContext('2d').getImageData(0,0,1,1).data)), [64,128,192,255])
    await page.locator('#camera-select').selectOption('left')
    await until(() => frames.some(f => f.op === 'subscribe' && f.topic === '/camera/left/image_raw'))
    await until(async () => (await page.locator('#left-camera-status').textContent()).includes('1×1'))
    assert.deepEqual(await page.locator('#left-camera').evaluate(el => Array.from(el.getContext('2d').getImageData(0,0,1,1).data)), [10,20,30,255])
    await page.locator('#camera-select').selectOption('depth')
    await until(async () => (await page.locator('#depth-camera-status').textContent()).includes('1×1'))
    assert.deepEqual(await page.locator('#depth-camera').evaluate(el => Array.from(el.getContext('2d').getImageData(0,0,1,1).data)), [128,255,128,255])
    await page.evaluate(() => location.hash = 'dashboard/manual')
    await page.locator('#drive-card').waitFor()
    // E-stop button
    await page.locator('#estop-btn').click()
    await until(() => commands('/control/estop').at(-1)?.msg.data === true)

    await toggle.click()
    await page.keyboard.down('w')
    await until(() => commands('/web/drive').at(-1)?.msg.linear.x === 0.25)
    assert.equal(commands('/web/drive').at(-1).msg.linear.x, 0.25)
    assert.ok(await page.locator('#raise-plate').isDisabled())
    await page.keyboard.up('w')
    await until(() => commands('/web/drive').at(-1)?.msg.linear.x === 0)
    await page.locator('#raise-plate').click()
    await until(() => commands('/web/lift').at(-1)?.msg.data === 0.045)
    assert.equal(await toggle.getAttribute('aria-checked'), 'false')
    await page.locator('#lower-plate').click()
    await until(() => commands('/web/lift').at(-1)?.msg.data === 0)

    await toggle.click()
    const right = page.getByRole('button', { name: 'Turn right' })
    const bounds = await right.boundingBox()
    await page.mouse.move(bounds.x + bounds.width / 2, bounds.y + bounds.height / 2)
    await page.mouse.down()
    await until(() => commands('/web/drive').at(-1)?.msg.angular.z === -0.35)
    await page.mouse.move(0, 0)
    await page.mouse.up()
    await until(() => commands('/web/drive').at(-1)?.msg.angular.z === 0)

    await page.keyboard.down('w')
    await until(() => commands('/web/drive').at(-1)?.msg.linear.x > 0)
    clearInterval(timer)
    await until(() => toggle.isDisabled())
    await until(() => commands('/web/drive').at(-1)?.msg.linear.x === 0)
    await page.keyboard.up('w')
    assert.equal(await toggle.getAttribute('aria-checked'), 'false')
    await page.locator('#connection-toggle').click()
    await page.locator('#connect').click()
    prefix = '/robo1'
    await page.locator('#robot-namespace').fill('robo1')
    await page.locator('#connect').click()
    await until(() => frames.some(f => f.op === 'subscribe' && f.topic === '/robo1/odom'))
    feed()
    await until(() => toggle.isEnabled())
    await toggle.click()
    await page.keyboard.down('w')
    await until(() => commands('/web/drive').at(-1)?.msg.linear.x > 0)
    await page.keyboard.up('w')

    await page.setViewportSize({ width: 390, height: 844 })
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390)
    assert.deepEqual(errors, [])
    console.log('Passed: live scan, IR, odometry, drive and 45 mm lift, stale telemetry stop, namespace and mobile layout')
  } finally {
    clearInterval(timer)
    await page.close()
  }
}

// Mimic a Cloudflare Access session without using a real account or robot.
export async function verifyRemoteAccess(browser) {
  const origin = 'https://robo.hitesh.sbs'
  const bridge = 'https://bridge.hitesh.sbs'
  const context = await browser.newContext({ viewport: { width: 390, height: 844 } })
  const page = await context.newPage()
  const errors = []
  let signedIn = false, connections = 0
  page.on('pageerror', error => errors.push(error.message))
  try {
    await context.route(origin + '/**', async route => {
      const { pathname } = new URL(route.request().url())
      const file = pathname === '/' ? 'index.html' : pathname.slice(1)
      await route.fulfill({ path: resolve('dist', file) })
    })
    await context.route(bridge + '/session', route => route.fulfill({
      status: signedIn ? 200 : 401,
      contentType: 'application/json',
      headers: {
        'Access-Control-Allow-Origin': origin,
        'Access-Control-Allow-Credentials': 'true',
      },
      body: JSON.stringify(signedIn ? { email: 'owner@example.com' } : {}),
    }))
    await context.route(bridge + '/login', async route => {
      signedIn = true
      // A document navigation keeps Playwright's mocked site routing active.
      await route.fulfill({
        contentType: 'text/html',
        body: `<script>location.replace(${JSON.stringify(origin + '/#dashboard')})</script>`,
      })
    })
    await context.route(bridge + '/cdn-cgi/access/logout', async route => {
      signedIn = false
      await route.fulfill({ status: 200, contentType: 'text/html', body: 'Signed out' })
    })
    await page.routeWebSocket('wss://bridge.hitesh.sbs/', () => { connections++ })

    await page.goto(origin + '/')
    await page.waitForSelector('#hero-copy:visible')
    assert.equal(connections, 0)
    await page.evaluate(() => location.hash = 'dashboard')
    await page.waitForSelector('#account-sign-in:visible')
    assert.ok(await page.locator('#dashboard-content').isHidden())
    assert.equal(connections, 0)
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390)
    await page.locator('#account-sign-in').click()
    await page.waitForSelector('#account-email:visible')
    await until(() => connections === 1)
    assert.equal(await page.locator('#account-email').textContent(), 'owner@example.com')
    assert.equal(await page.locator('#bridge-url').inputValue(), 'wss://bridge.hitesh.sbs')
    assert.ok(await page.locator('#account-gate').isHidden())
    const popup = page.waitForEvent('popup')
    await page.locator('#account-sign-out').click()
    await (await popup).close()
    await page.waitForSelector('#account-sign-in:visible')
    assert.ok(await page.locator('#dashboard-content').isHidden())
    assert.deepEqual(errors, [])
    console.log('Passed: public explorer, protected remote sign-in, account identity, default secure bridge and sign-out')
  } finally {
    await context.close()
  }
}
