import { verifyDashboard, verifyRemoteAccess } from './test-dashboard.mjs'
import assert from 'node:assert/strict'
import { chromium } from 'playwright-core'
import { preview, createServer } from 'vite'
import { pathToFileURL } from 'node:url'
import { resolve } from 'node:path'

const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || '/usr/bin/google-chrome',
  args: ['--enable-unsafe-swiftshader'],
})
let server
const expectedLinks = [
  'chassis_link', 'left_wheel_link', 'right_wheel_link', 'front_caster_link',
  'rear_caster_link', 'top_plate_link', 'lidar_link', 'camera_link',
  'ir_mount_link', 'ir_sensor_link', 'ir_light_link', 'imu_link',
]
try {
  const errors = []
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  page.on('pageerror', error => errors.push(error.message))
  page.on('console', msg => { if (msg.type() === 'error') errors.push(msg.text()) })
  page.on('response', res => { if (res.status() >= 400) errors.push(res.url()) })
  page.setDefaultTimeout(30000)
  const dev = process.argv.includes('--dev')
  const hosted = process.argv.includes('--hosted') && process.env.SITE_URL
  if (!hosted) {
    server = dev ? await createServer({ server: { host: '127.0.0.1' } })
      : await preview({ preview: { host: '127.0.0.1' } })
    if (dev) await server.listen()
  }
  const site = hosted || server.resolvedUrls.local[0]
  if (!hosted) await verifyDashboard(browser, site)
  if (!hosted) await verifyRemoteAccess(browser)

  async function verifyModel() {
    await page.waitForSelector('#parts button:last-child img[src]')
    assert.equal(await page.locator('#parts button').count(), expectedLinks.length)
    assert.equal(await page.getAttribute('#source', 'download'), 'robo.urdf')
    assert.equal(await page.textContent('#material'), 'chassis_charcoal')
    assert.match(await page.textContent('#dimensions'), /250 × 242 × 113 mm/)
    assert.equal(await page.textContent('#colour'), '#3A404A')
    await page.click('#exploded')
    for (const [i, id] of expectedLinks.entries()) {
      await page.locator('#parts button').nth(i).click()
      assert.equal(await page.textContent('#link-name'), id)
      assert.match(await page.textContent('#dimensions'), /mm/)
      assert.notEqual(await page.locator('#parts button').nth(i).locator('img').getAttribute('src'), '')
    }
    await page.click('#assembled')
    await page.locator('#parts button').first().click()
  }

  async function verifySimulation() {
    await page.click('a[href="#simulation"]')
    await page.waitForSelector('#play:enabled', { timeout: 60000 })
    assert.equal(await page.textContent('#state'), 'Ready')
    await page.click('#play')
    await page.keyboard.down('w')
    await page.waitForFunction(() => parseFloat(document.querySelector('#distance').textContent) > 0.04)
    await page.keyboard.up('w')
    await page.click('#play')
    assert.equal(await page.textContent('#state'), 'Paused')
    await page.click('[data-view="left"]')
    assert.ok(await page.locator('#camera').isVisible())
    assert.deepEqual(await page.locator('#camera').evaluate(el => [el.width, el.height]), [1280, 800])
    await page.click('[data-view="right"]')
    assert.match(await page.textContent('#camera-meta'), /Right/)
    await page.click('[data-view="orbit"]')
    await page.click('#restart')
    await page.waitForFunction(() => document.querySelector('#distance').textContent === '0.00 m')
    assert.equal(await page.textContent('#state'), 'Ready')
    await page.click('a[href="#home"]')
    await page.waitForSelector('#scene')
  }

  await page.goto(site)
  await verifyModel()
  await page.click('#workspace')
  await page.click('dialog a')
  await page.waitForSelector('#documentation')
  await page.click('a[href="#about"]')
  await page.waitForSelector('#about')
  await page.click('#theme')
  assert.equal(await page.getAttribute('html', 'class'), 'light')
  await page.click('#theme')
  await page.click('a[href="#home"]')
  await verifySimulation()
  console.log('Passed: CAD meshes, component selection, exploded view, routes, theme, MuJoCo drive and stereo views')

  await page.setViewportSize({ width: 390, height: 844 })
  if (!hosted) {
    await page.goto(pathToFileURL(resolve('index.html')).href)
    await page.waitForURL('**/Robo.html')
  } else await page.goto(site)
  await verifyModel()
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390)
  await verifySimulation()
  assert.deepEqual(errors, [])
  console.log('Passed: mobile layout, portable CAD model and simulation')
} finally {
  await browser.close()
  await server?.close()
}
