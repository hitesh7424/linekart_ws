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
    await page.locator('#hero-copy').waitFor({state:'visible'})
    await page.evaluate(() => location.hash = 'explorer')
    await page.locator('#viewport.model-ready').waitFor()
    await page.waitForFunction(() => { const canvas=document.querySelector('#scene'); return canvas.width >= canvas.clientWidth && canvas.height >= canvas.clientHeight })
    if (page.viewportSize().width <= 800) await page.click('#toggle-parts')
    await page.waitForSelector('#parts button[data-index="0"] img[src]')
    assert.equal(await page.locator('#parts button').count(), expectedLinks.length)
    assert.equal(await page.getAttribute('#source', 'download'), 'robo.urdf')
    assert.equal(await page.textContent('#material'), 'chassis_charcoal')
    assert.match(await page.textContent('#dimensions'), /250 × 242 × 113 mm/)
    assert.equal(await page.textContent('#colour'), '#3A404A')
    if (page.viewportSize().width <= 800) await page.click('#toggle-parts')
    await page.click('#exploded')
    if (page.viewportSize().width <= 800) await page.click('#toggle-parts')
    for (const [i, id] of expectedLinks.entries()) {
      await page.locator(`#parts button[data-index="${i}"]`).click()
      assert.equal(await page.textContent('#link-name'), id)
      assert.match(await page.textContent('#dimensions'), /mm/)
      assert.notEqual(await page.locator(`#parts button[data-index="${i}"] img`).getAttribute('src'), '')
    }
    await page.locator('#parts button[data-index="0"]').click()
    if (page.viewportSize().width <= 800) await page.click('#toggle-parts')
    await page.click('#assembled')
    if (page.viewportSize().width <= 800) await page.click('#toggle-details')
    await page.click('#isolate')
    assert.equal(await page.locator('#parts button[data-index="1"]').getAttribute('data-hidden'), 'true')
    await page.click('#restore-parts')
    await page.click('#transparent-part')
    assert.equal(await page.locator('#transparent-part').getAttribute('aria-pressed'), 'true')
    await page.click('#restore-parts')
    if (page.viewportSize().width <= 800) await page.click('#toggle-details')
  }

  async function verifySimulation() {
    await page.evaluate(() => location.hash = 'simulation')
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
    await page.evaluate(() => location.hash = 'home')
    await page.waitForSelector('#scene')
  }

  await page.goto(site)
  await verifyModel()
  await page.click('#workspace')
  await page.click('dialog a')
  await page.waitForSelector('#documentation')
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), page.viewportSize().width)
  await page.locator('#docs-search').fill('mapping')
  assert.ok(await page.locator('#docs-links a[href="#documentation/mapping"]').isVisible())
  await page.locator('#docs-search').fill('')
  await page.evaluate(() => location.hash = 'about')
  await page.waitForSelector('#about')
  await page.click('#theme')
  assert.equal(await page.getAttribute('html', 'class'), 'light')
  await page.click('#theme')
  await page.evaluate(() => location.hash = 'home')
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
