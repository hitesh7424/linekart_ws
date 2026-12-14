import assert from 'node:assert/strict'
import { setTimeout as delay } from 'node:timers/promises'

// Never connect the test browser to an operator's bridge.
export async function verifyDashboard(browser, site) {
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 }, hasTouch: true })
  const errors = [], subscriptions = [], commands = []
  let bridge, owner = '', timer
  page.on('pageerror', err => errors.push(err.message))
  page.setDefaultTimeout(5000)
  await page.routeWebSocket('**', ws => {
    bridge = ws
    ws.onMessage(raw => {
      const frame = JSON.parse(raw)
      if (frame.op === 'subscribe') subscriptions.push(frame.topic)
      if (frame.op !== 'publish') return
      const command = JSON.parse(frame.msg.data)
      commands.push({ ...command, topic: frame.topic })
      if (command.action === 'arm') owner = command.owner
      if (['stop', 'release'].includes(command.action)) owner = ''
    })
  })
  function feed() {
    const publish = (name, msg) => bridge.send(JSON.stringify({ op: 'publish', topic: '/lk02/' + name, msg }))
    publish('odom', {
      pose: { pose: { position: { x: 2, y: 1 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
      twist: { twist: { linear: { x: 0.23 }, angular: { z: 0.15 } } },
    })
    publish('battery_state', { percentage: 0.83 })
    publish('pendant/state', { data: JSON.stringify({ tick: Date.now(), owner }) })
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
    assert.equal(await page.textContent('#feed-mode'), 'Local demo')
    assert.equal(await page.locator('#robot-list button').count(), 4)
    await page.click('#manual')
    const pad = await page.locator('#pad').boundingBox()
    await page.mouse.move(pad.x + pad.width / 2, pad.y + pad.height * 0.22)
    await page.mouse.down()
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.15')
    await page.mouse.up()
    await page.waitForFunction(() => document.querySelector('#linear').textContent === '0.00')
    await page.click('#lk02')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    assert.equal(bridge, undefined)
    await page.fill('#bridge-url', site.startsWith('https:') ? 'wss://mock.invalid' : 'ws://mock.invalid')
    await page.click('#connect')
    await page.waitForSelector('[data-mode="live"]')
    assert.equal(await page.textContent('#linear'), '—')
    assert.ok(await page.isDisabled('#manual'))
    timer = setInterval(feed, 60)
    await page.waitForSelector('#manual:enabled')
    assert.equal(subscriptions.length, 12)
    assert.ok(subscriptions.includes('/lk04/odom'))
    assert.equal(await page.textContent('#position'), '0.00, 0.75')
    assert.equal(await page.textContent('#lk02 .charge span'), '83%')
    await page.click('#manual')
    await page.waitForSelector('#manual[aria-checked=true]')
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
    await page.click('#manual:enabled')
    await page.waitForSelector('#manual[aria-checked=true]')
    clearInterval(timer)
    await page.waitForSelector('#manual:disabled')
    assert.equal(await page.getAttribute('#manual', 'aria-checked'), 'false')
    await page.click('#stop-fleet')
    await expectCommand(c => c.action === 'stop' && c.topic === '/lk04/pendant/command')
    assert.equal(commands.filter(c => c.action === 'stop').length, 4)
    await bridge.close()
    await page.waitForSelector('[data-mode="offline"]')
    assert.equal(await page.textContent('#linear'), '—')
    await page.setViewportSize({ width: 390, height: 844 })
    await page.tap('#demo-button')
    await page.tap('#manual')
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390)
    const mobile = await page.locator('#pad').boundingBox()
    const session = await page.context().newCDPSession(page)
    await session.send('Input.dispatchTouchEvent', {
      type: 'touchStart', touchPoints: [{ x: mobile.x + mobile.width * 0.23, y: mobile.y + mobile.height / 2 }],
    })
    await page.waitForFunction(() => document.querySelector('#angular').textContent === '0.70')
    await session.send('Input.dispatchTouchEvent', { type: 'touchCancel', touchPoints: [] })
    await page.waitForFunction(() => document.querySelector('#angular').textContent === '0.00')
    assert.deepEqual(errors, [])
    console.log('Passed: fleet selection, mock rosbridge, manual drive, release, stale data, stop all, touch cancellation')
  } finally {
    clearInterval(timer)
    await page.close()
  }
}
