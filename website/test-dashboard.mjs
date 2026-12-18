import assert from 'node:assert/strict'
import { setTimeout as delay } from 'node:timers/promises'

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
    ws.onMessage(message => frames.push(JSON.parse(message)))
  })
  const publish = (topic, msg) => socket.send(JSON.stringify({ op: 'publish', topic: prefix + topic, msg }))
  const feed = () => {
    publish('/web/ready', { data: true })
    publish('/joint_states', { name: ['top_plate_joint'], position: [0.045] })
    publish('/odom', {
      pose: { pose: { position: { x: 1.25, y: -0.5 } } },
      twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } },
    })
    publish('/scan', { angle_min: 0, angle_increment: Math.PI / 2, range_min: 0.1, range_max: 8, ranges: [1, 2, null, 6] })
    publish('/ir_sensor/scan', { range_min: 0.005, range_max: 0.5, ranges: [0.031, 0.04] })
  }
  const commands = topic => frames.filter(frame => frame.op === 'publish' && frame.topic === prefix + topic)
  const toggle = page.locator('#manual')
  try {
    await page.goto(site + '#dashboard')
    await until(() => frames.some(f => f.op === 'subscribe' && f.topic === '/odom'))
    assert.ok(await toggle.isDisabled())
    assert.ok(await page.locator('#raise-plate').isDisabled())
    timer = setInterval(feed, 125)
    feed()
    await until(() => toggle.isEnabled())
    await until(() => page.locator('#scan-map .scan-points circle').count().then(n => n === 2))
    assert.equal(await page.locator('#scan-map .scan-points circle').first().getAttribute('cy'), '-1')
    assert.equal(await page.locator('#lidar-distance').textContent(), '1.00 m')
    assert.equal(await page.locator('#ir-distance').textContent(), '31 mm')
    assert.equal(await page.locator('#pose').textContent(), '1.25 / -0.50 m')
    assert.equal(await page.locator('#lift-height').textContent(), '45 mm')

    await toggle.click()
    await page.keyboard.down('w')
    await until(() => commands('/web/drive').length >= 2)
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
