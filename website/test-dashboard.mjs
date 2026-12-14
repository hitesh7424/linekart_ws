import assert from 'node:assert/strict'
import { readFile } from 'node:fs/promises'
import { setTimeout as delay } from 'node:timers/promises'

// Never connect the test browser to an operator's bridge.
export async function verifyDashboard(browser, site) {
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 }, hasTouch: true })
  const errors = [], subscriptions = [], commands = []
  let bridge, owner = '', timer, controllerOnline = true, goal = null, connections = 0, fault = ''
  let frame = 'lk02/odom'
  page.on('pageerror', err => errors.push(err.message))
  page.setDefaultTimeout(5000)
  await page.routeWebSocket('wss://mock.invalid/**', ws => {
    connections++
    bridge = ws
    ws.onMessage(raw => {
      const frame = JSON.parse(raw)
      if (frame.op === 'subscribe') subscriptions.push(frame.topic)
      if (frame.op !== 'publish') return
      if (!frame.topic.endsWith('/pendant/command')) {
        commands.push({ topic: frame.topic, msg: frame.msg })
        return
      }
      const command = JSON.parse(frame.msg.data)
      commands.push({ ...command, topic: frame.topic })
      if (command.action === 'arm') owner = command.owner
      if (['stop', 'release'].includes(command.action)) owner = ''
      if (command.action === 'stop') goal = null
    })
  })
  // Intercept the automatic connection before any site scripts run. Hold the
  // handshake open to exercise the local-network permission delay.
  await page.addInitScript(() => {
    const original = window.WebSocket
    window.WebSocket = class extends original {
      constructor(address) {
        const url = new URL(address)
        if (url.hostname === 'mock.invalid') {
          super(url)
          return
        }
        window.pendingAddress = url.href
        return { close() { window.pendingClosed = true } }
      }
    }
  })
  function feed() {
    const publish = (name, msg) => bridge.send(JSON.stringify({ op: 'publish', topic: '/lk02/' + name, msg }))
    publish('odom', {
      header: { frame_id: frame },
      pose: { pose: { position: { x: 2, y: 1 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
      twist: { twist: { linear: { x: 0.23 }, angular: { z: 0.15 } } },
    })
    publish('battery_state', { percentage: 0.83 })
    if (controllerOnline) publish('pendant/state', { data: JSON.stringify({
      tick: Date.now(), owner, goal, home_station: 'charging_2', stop_fault: fault,
    }) })
  }
  function sendWorld(name, sdf) {
    bridge.send(JSON.stringify({ op: 'publish', topic: '/linekart/world', msg: { data: JSON.stringify({ name, sdf }) } }))
  }
  function screenPoint(x, y) {
    return page.locator('#floor > svg').evaluate((svg, [x, y]) => {
      const p = new DOMPoint(x, y).matrixTransform(svg.getScreenCTM())
      return [p.x, p.y]
    }, [x, y])
  }
  async function pickMap(x, y) {
    await page.mouse.click(...await screenPoint(x, y))
  }
  async function expectCommand(matches) {
    for (let i = 0; i < 100; i++) {
      if (commands.some(matches)) return
      await delay(25)
    }
    assert.fail('Missing command ' + matches + ' in ' + JSON.stringify(commands))
  }
  try {
    await page.goto(site + '#dashboard')
    await page.waitForSelector('#lk01')
    assert.equal(await page.textContent('#feed-mode'), 'Linking')
    assert.equal(await page.inputValue('#bridge-url'), 'ws://rusky.local:9090')
    await page.waitForFunction(() => document.querySelector('#bridge-status').textContent
      .includes('Still connecting'), null, { timeout: 10000 })
    assert.equal(await page.evaluate(() => window.pendingAddress), 'ws://rusky.local:9090/')
    assert.equal(await page.evaluate(() => window.pendingClosed), undefined)
    await page.click('#connect')
    assert.equal(await page.evaluate(() => window.pendingClosed), true)
    await page.click('#demo-button')
    assert.equal(await page.textContent('#feed-mode'), 'Local demo')
    for (const [id, initial] of [['velocity', '0.15'], ['rotation', '0.7']]) {
      const field = '#' + id + '-value'
      const row = page.locator('.speed-row').filter({ has: page.locator('#' + id) })
      await page.fill(field, '4.9')
      await row.locator('[data-step="0.1"]').click()
      assert.equal(await page.inputValue('#' + id), '5')
      assert.equal(await page.inputValue(field), '5.00')
      await row.locator('[data-step="-0.1"]').click()
      assert.equal(await page.inputValue(field), '4.90')
      await page.fill(field, '8')
      await page.press(field, 'Enter')
      assert.equal(await page.inputValue(field), '5.00')
      await page.press('#' + id, 'Home')
      assert.equal(await page.inputValue(field), '0.00')
      await page.fill(field, initial)
    }
    await page.click('#return-home')
    await page.waitForFunction(() => document.querySelector('#goal-status').textContent.includes('Charging 1'))
    await page.click('#cancel-goal')
    await page.click('#failsafes')
    await page.click('[data-fault=estop]')
    assert.ok(await page.isDisabled('#manual'))
    assert.ok(await page.isDisabled('#return-home'))
    await page.click('[data-fault=clear]')
    await page.click('#failsafes')
    assert.ok(await page.isEnabled('#manual'))
    assert.equal(await page.locator('#robot-list button').count(), 4)
    assert.equal(await page.locator('#destination option').count(), 13)
    assert.equal(await page.inputValue('#map-world'), 'factory_dual_lane.sdf')
    assert.match(await page.getAttribute('[data-shape=mid_south_vis]', 'transform'), /translate\(330 248\)/)
    assert.match(await page.getAttribute('[data-shape=mid_north_vis]', 'transform'), /translate\(350 248\)/)
    await page.selectOption('#destination', 'assembly')
    await page.click('#zoom-in')
    await page.selectOption('#map-world', 'factory_warehouse.sdf')
    assert.equal(await page.locator('#station-zones rect').count(), 0)
    assert.equal(await page.locator('[data-shape=mid_north_vis]').count(), 0)
    assert.ok(await page.isVisible('[data-shape=center_rack_top]'))
    assert.equal(await page.textContent('#zoom-level'), '1×')
    assert.ok(await page.isDisabled('#send-goal'))
    assert.equal(await page.inputValue('#destination'), '')
    const chooser = page.waitForEvent('filechooser')
    await page.focus('#map-world')
    await page.keyboard.press('End')
    await (await chooser).setFiles('../src/linekart/worlds/factory_complex.sdf')
    await page.waitForSelector('[data-shape=main_00_vis]')
    assert.equal(await page.inputValue('#map-world'), 'local')
    assert.equal(await page.locator('[data-shape=center_rack_top]').count(), 0)
    await page.selectOption('#map-world', 'factory_dual_lane.sdf')
    await pickMap(580, 248)
    assert.equal(await page.textContent('#target-id'), 'LK02')
    await page.click('#follow')
    await page.waitForSelector('#follow[aria-pressed=true]')
    const floor = await page.locator('#floor > svg').boundingBox()
    const centre = [floor.x + floor.width / 2, floor.y + floor.height / 2]
    const near = (a, b) => assert.ok(Math.hypot(a[0] - b[0], a[1] - b[1]) < 1, a + ' vs ' + b)
    near(await screenPoint(580, 248), centre)
    await page.mouse.move(...centre)
    await page.mouse.down()
    await page.mouse.move(centre[0] - 80, centre[1] + 25, { steps: 5 })
    await page.mouse.up()
    near(await screenPoint(580, 248), [centre[0] - 80, centre[1] + 25])
    assert.equal(await page.getAttribute('#follow', 'aria-pressed'), 'false')
    assert.equal(await page.inputValue('#destination'), '')
    const anchor = await screenPoint(640, 218)
    await page.mouse.move(...anchor)
    await page.mouse.wheel(0, -180)
    await page.waitForFunction(() => document.querySelector('#floor > svg').viewBox.baseVal.width < 360)
    near(await screenPoint(640, 218), anchor)
    await pickMap(640, 218)
    assert.equal(await page.inputValue('#destination'), 'packaging')
    await page.click('#layers')
    await page.uncheck('[data-layer=labels]')
    assert.ok(await page.isHidden('#markers .map-label'))
    await page.check('[data-layer=labels]')
    await page.click('#layers')
    await page.click('#zoom-reset')
    await page.click('#lk01')
    await page.click('[data-station="assembly"]')
    assert.equal(await page.inputValue('#destination'), 'assembly')
    await page.waitForSelector('#send-goal:enabled')
    assert.match(await page.getAttribute('#goal-route', 'points'), /340,160$/)
    await page.click('#send-goal')
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.80')
    await page.waitForFunction(() => document.querySelector('#trails polyline').points.length > 1)
    await page.click('#lk03')
    assert.equal(await page.inputValue('#destination'), '')
    assert.equal(await page.textContent('#lk01 .bot-status'), 'Auto')
    assert.match(await page.getAttribute('#other-routes polyline', 'points'), /340,160$/)
    await page.click('#lk01')
    await page.click('#cancel-goal')
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.00')
    await page.click('#manual')
    const pad = await page.locator('#pad').boundingBox()
    await page.mouse.move(pad.x + pad.width / 2, pad.y + pad.height * 0.22)
    await page.mouse.down()
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.15')
    await page.mouse.up()
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.00')
    await page.click('#expand-map')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    assert.ok(await page.isVisible('#stop-fleet'))
    assert.ok(await page.isVisible('#map-telemetry'))
    await page.click('#expand-map')
    await page.click('#manual')
    await page.click('#lk02')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    assert.equal(bridge, undefined)
    await page.fill('#bridge-url', 'wss://mock.invalid')
    await page.click('#connect')
    await page.waitForSelector('[data-mode="live"]')
    assert.equal(bridge.url(), 'wss://mock.invalid/')
    assert.equal(await page.textContent('#linear'), '—')
    assert.ok(await page.isDisabled('#manual'))
    assert.equal(await page.locator('[data-shape]').count(), 0)
    assert.ok(await page.isDisabled('#destination'))
    bridge.send(JSON.stringify({ op: 'publish', topic: '/map', msg: {
      header: { frame_id: 'map' }, info: { width: 2, height: 2, resolution: 0.5,
        origin: { position: { x: 1, y: -2 }, orientation: { z: 0, w: 1 } } },
      data: [-1, 100, 0, 0],
    } }))
    await page.waitForSelector('#occupancy[href]')
    assert.match(await page.getAttribute('#occupancy', 'transform'), /translate\(380 240\).*scale\(20 -20\)/)
    // An older bridge can use a manual map. A live snapshot overrides it,
    // even with the same name and a layout absent from the static build.
    await page.selectOption('#map-world', 'factory_dual_lane.sdf')
    assert.ok(await page.isEnabled('#destination'))
    const name = 'factory_dual_lane.sdf'
    sendWorld(name, `<sdf version="1.8"><world name="empty">
      <model name="outpost"><pose degrees="true">40 20 0 0 0 90</pose>
        <link name="wall"><pose>1 0 0 0 0 0</pose>
          <visual name="new_wall"><pose>0 2 0 0 0 0</pose><geometry><box><size>6 1 1</size></box></geometry></visual>
        </link>
      </model>
    </world></sdf>`)
    await page.waitForSelector('[data-shape=new_wall]')
    assert.ok(await page.isDisabled('#map-world'))
    assert.ok(await page.isDisabled('#destination'))
    assert.equal(await page.locator('[data-shape=mid_south_vis]').count(), 0)
    near(await screenPoint(1860, -680), centre)
    sendWorld(name, '<sdf><world name="empty"><include/></world></sdf>')
    await page.waitForFunction(() => document.querySelector('#goal-status').textContent.includes('Unsupported'))
    assert.equal(await page.locator('[data-shape]').count(), 0)
    sendWorld(name, await readFile('../src/linekart/worlds/' + name, 'utf8'))
    await page.waitForSelector('[data-shape=mid_north_vis]')
    assert.ok(await page.isEnabled('#destination'))
    assert.deepEqual(commands, [])
    // All four map-frame spawn poses should coincide with the charging pad centres.
    for (const [id, x, y, sign] of [
      ['lk01', -1, -1.25, 1], ['lk02', 1, -1.25, 1],
      ['lk03', -1, -3.15, -1], ['lk04', 1, -3.15, -1],
    ]) {
      bridge.send(JSON.stringify({
        op: 'publish', topic: '/' + id + '/odom',
        msg: {
          header: { frame_id: 'map' }, child_frame_id: id + '/base_footprint',
          pose: { pose: { position: { x, y }, orientation: { x: 0, y: 0, z: sign * Math.SQRT1_2, w: Math.SQRT1_2 } } },
          twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } },
        },
      }))
    }
    await page.waitForFunction(() => document.querySelectorAll('#markers > g:not([style*="display: none"])').length === 4)
    const docks = await page.evaluate(() => {
      const pads = document.querySelectorAll('#floor use[href="#dock"]')
      return Array.from(document.querySelectorAll('#markers > g'), (g, index) => {
        const { e, f } = g.transform.baseVal.getItem(0).matrix
        return [e - pads[index].x.baseVal.value, f - pads[index].y.baseVal.value,
          Math.round(g.querySelector('path').transform.baseVal.getItem(0).angle)]
      })
    })
    assert.deepEqual(docks, [[0, 0, -90], [0, 0, -90], [0, 0, 90], [0, 0, 90]])
    timer = setInterval(feed, 60)
    await page.waitForSelector('#manual:enabled')
    assert.equal(subscriptions.length, 18)
    assert.ok(subscriptions.includes('/map'))
    assert.ok(subscriptions.includes('/linekart/world'))
    assert.ok(subscriptions.includes('/lk04/odom'))
    assert.equal(await page.textContent('#position'), '0.00, 0.75')
    assert.equal(await page.textContent('#heading'), '90')
    frame = 'map'
    await page.waitForFunction(() => document.querySelector('#position').textContent === '2.00, 1.00')
    assert.equal(await page.textContent('#heading'), '0')
    const marker = page.locator('#markers [aria-label="Select LK02"]')
    assert.match(await marker.getAttribute('transform'), /^translate\(420 120\)/)
    assert.equal(await marker.locator('path').getAttribute('transform'), 'rotate(0)')
    frame = 'lk03/odom'
    await page.waitForSelector('#manual:disabled')
    assert.equal(await page.textContent('#position'), '—')
    assert.ok(await marker.isHidden())
    frame = 'map'
    await page.waitForSelector('#manual:enabled')
    assert.equal(await page.textContent('#lk02 .charge span'), '83%')
    await page.click('#manual')
    await page.waitForSelector('#manual[aria-checked=true]')
    await page.selectOption('#destination', 'quality_check')
    assert.ok(await page.isDisabled('#send-goal'))
    await page.keyboard.down('w')
    await expectCommand(c => c.linear === 0.15)
    await page.keyboard.up('w')
    await expectCommand((c, i) => c.action === 'drive' && c.linear === 0 && commands[i - 1]?.linear === 0.15)
    await page.keyboard.down('ArrowRight')
    await expectCommand(c => c.angular === -0.7)
    await page.click('#lk04')
    await page.keyboard.up('ArrowRight')
    await expectCommand(c => c.action === 'release')
    assert.ok(commands.every(c => c.topic === '/lk02/pendant/command'))
    await page.click('#lk02')
    await page.selectOption('#destination', 'quality_check')
    await page.waitForSelector('#send-goal:enabled')
    assert.ok(commands.every(c => c.topic === '/lk02/pendant/command'))
    await page.click('#send-goal')
    await expectCommand(c => c.topic === '/lk02/line_follower/goal' && c.msg.data === 'quality_check')
    goal = 'quality_check'
    bridge.send(JSON.stringify({
      op: 'publish', topic: '/lk02/line_follower/planned_path',
      msg: { header: { frame_id: 'map' }, poses: [0, 2, 4].map(x => ({ pose: { position: { x, y: 0 } } })) },
    }))
    await page.waitForFunction(() => document.querySelector('#goal-status').textContent.includes('Quality check'))
    assert.equal(await page.getAttribute('#goal-route', 'points'), '340,160 420,160 500,160')
    await page.click('#zoom-in')
    await page.waitForFunction(() => document.querySelector('#floor > svg').viewBox.baseVal.width === 480)
    await pickMap(260, 160)
    await page.waitForSelector('#send-goal:enabled')
    assert.equal(await page.inputValue('#destination'), 'point')
    assert.match(await page.getAttribute('#goal-route', 'points'), /260,160$/)
    await page.click('#send-goal')
    await expectCommand(c => c.topic === '/clicked_point')
    const target = commands.find(c => c.topic === '/clicked_point').msg
    assert.equal(target.header.frame_id, 'map')
    assert.ok(Math.abs(target.point.x + 2) < 0.08 && Math.abs(target.point.y) < 0.08)
    goal = 'o_t_m2'
    await page.waitForFunction(() => document.querySelector('#goal-status').textContent.includes('Waypoint'))
    await page.click('#cancel-goal')
    await expectCommand(c => c.action === 'stop' && c.topic === '/lk02/pendant/command')
    await page.click('#return-home:enabled')
    await expectCommand(c => c.topic === '/lk02/line_follower/goal' && c.msg.data === 'return_home')
    goal = 'charging_2'
    await page.waitForFunction(() => document.querySelector('#goal-status').textContent.includes('Charging 2'))
    await page.click('#cancel-goal')
    await page.click('#failsafes')
    for (const action of ['line_lost', 'battery_down', 'collision', 'estop', 'battery_dead', 'clear']) {
      await page.click('[data-fault=' + action + ']')
      await expectCommand(c => c.topic === '/lk02/safety_failsafe' && c.msg.data === action)
      if (action === 'collision') {
        fault = action
        await page.waitForSelector('#manual:disabled')
      }
    }
    fault = ''
    await page.click('#failsafes')
    await page.fill('#velocity-value', '5')
    await page.fill('#rotation-value', '5')
    await page.click('#manual:enabled')
    await page.waitForSelector('#manual[aria-checked=true]')
    await page.keyboard.down('d')
    await expectCommand(c => c.angular === -5)
    await page.keyboard.up('d')
    await page.keyboard.down('w')
    await expectCommand(c => c.linear === 5)
    clearInterval(timer)
    await bridge.close()
    await page.waitForSelector('[data-mode="offline"]')
    await page.keyboard.up('w')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    commands.length = 0
    owner = ''
    await page.waitForSelector('[data-mode="live"]')
    assert.equal(connections, 2)
    assert.equal(await page.locator('[data-shape]').count(), 0)
    sendWorld('replacement.sdf', await readFile('../src/linekart/worlds/' + name, 'utf8'))
    await page.waitForSelector('[data-shape=mid_south_vis]')
    assert.equal(await page.getAttribute('#map-world', 'title'), 'replacement.sdf')
    assert.equal(subscriptions.filter(t => t === '/linekart/world').length, 2)
    timer = setInterval(feed, 60)
    await page.waitForSelector('#manual:enabled')
    assert.deepEqual(commands, [])
    await page.fill('#velocity-value', '0.15')
    await page.fill('#rotation-value', '0.70')
    await page.click('#manual:enabled')
    await page.waitForSelector('#manual[aria-checked=true]')
    controllerOnline = false
    await page.waitForSelector('#manual:disabled')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    assert.equal(await page.textContent('#lk02 .bot-status'), 'No control')
    clearInterval(timer)
    await page.waitForFunction(() => document.querySelector('#lk02 .bot-status').textContent === 'No signal')
    commands.length = 0
    await page.click('#stop-fleet')
    await expectCommand(c => c.action === 'stop' && c.topic === '/lk04/pendant/command')
    assert.equal(commands.filter(c => c.action === 'stop').length, 4)
    await page.click('#connect')
    await page.waitForSelector('[data-mode="offline"]')
    await delay(1200)
    assert.equal(connections, 2)
    assert.equal(await page.textContent('#linear'), '—')
    await page.setViewportSize({ width: 390, height: 844 })
    await page.tap('#demo-button')
    await page.tap('#zoom-reset')
    await page.waitForFunction(() => document.querySelector('#floor > svg').viewBox.baseVal.width === 720)
    const session = await page.context().newCDPSession(page)
    const [x, y] = await screenPoint(360, 229)
    for (const [type, span] of [['touchStart', 28], ['touchMove', 56], ['touchEnd', 0]]) {
      await session.send('Input.dispatchTouchEvent', {
        type, touchPoints: span ? [{ x: x - span, y, id: 1 }, { x: x + span, y, id: 2 }] : [],
      })
    }
    await page.waitForFunction(() => Math.abs(document.querySelector('#floor > svg').viewBox.baseVal.width - 360) < 2)
    assert.equal(await page.inputValue('#destination'), '')
    await page.tap('#zoom-reset')
    await page.tap('[data-station="packaging"]')
    assert.equal(await page.inputValue('#destination'), 'packaging')
    await page.tap('#manual')
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390)
    await page.locator('#pad').scrollIntoViewIfNeeded()
    const mobile = await page.locator('#pad').boundingBox()
    await session.send('Input.dispatchTouchEvent', {
      type: 'touchStart', touchPoints: [{ x: mobile.x + mobile.width * 0.23, y: mobile.y + mobile.height / 2 }],
    })
    await page.waitForFunction(() => document.querySelector('#angular').textContent === '0.70')
    await session.send('Input.dispatchTouchEvent', { type: 'touchCancel', touchPoints: [] })
    await page.waitForFunction(() => document.querySelector('#angular').textContent === '0.00')
    assert.deepEqual(errors, [])
    console.log('Passed: bundled, local and ROS worlds, dock alignment, heading, map gestures, routing, mock rosbridge, manual drive, release, stale data, stop all, touch cancellation')
  } finally {
    clearInterval(timer)
    await page.close()
  }
}
