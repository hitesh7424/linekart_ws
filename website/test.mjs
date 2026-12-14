import { verifyDashboard } from "./test-dashboard.mjs";
import assert from "node:assert/strict";
import { load } from "js-yaml";
import { chromium } from "playwright-core";
import { preview, createServer } from "vite";
import { pathToFileURL } from "node:url";
import { resolve, join } from "node:path";
import { cp, mkdtemp, readFile, writeFile, rm } from "node:fs/promises";
import { tmpdir } from "node:os";
import { descriptionPlugin } from "./description.mjs";

const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || "/usr/bin/google-chrome",
  args: ["--enable-unsafe-swiftshader"],
});
let server, fixture;
try {
  const errors = [];
  const page = await browser.newPage({
    viewport: { width: 1366, height: 768 },
  });
  page.on("console", (msg) => {
    if (msg.type() === "error") errors.push(msg.text());
  });
  page.on("pageerror", (e) => errors.push(e.message));
  page.on("response", (res) => {
    if (res.status() >= 400) errors.push(res.url());
  });
  page.setDefaultTimeout(15000);
  async function verifyDetails(mass, material, colour) {
    assert.equal(await page.textContent("#mass"), mass);
    assert.equal(await page.textContent("#material"), material);
    assert.equal(await page.textContent("#colour"), colour);
    const swatch = await page
      .locator("#colour span")
      .evaluate(
        (sample) => getComputedStyle(sample, "::before").backgroundColor,
      );
    const rgb = colour
      .slice(1)
      .match(/../g)
      .map((hex) => parseInt(hex, 16));
    assert.equal(swatch, `rgb(${rgb.join(", ")})`);
  }
  async function verifySimulation() {
    await page.click('a[href="#simulation"]');
    await page.waitForSelector("#play:enabled", { timeout: 45000 });
    const slider = page.locator("#throttle");
    const speedLimit = Number(await slider.inputValue());
    assert.equal(await page.textContent("#target"), speedLimit.toFixed(2) + " m/s");
    assert.equal(await page.textContent("#drive-info"), "Tracking line");
    const camera = page.locator("#camera");
    const pixel = (x, y) =>
      camera.evaluate((el, [x, y]) =>
        [...el.getContext("2d").getImageData(x, y, 1, 1).data.slice(0, 3)], [x, y]);
    assert.ok(await camera.isHidden());
    await page.click('[data-view="normal"]');
    assert.ok(await camera.isVisible());
    assert.deepEqual(await camera.evaluate(el => [el.width, el.height]), [640, 400]);
    // The raw frame has a dark stripe in the middle and light ground on both sides.
    assert.ok((await pixel(320, 370))[0] < 65);
    assert.ok((await pixel(100, 370))[0] > 150);
    // Check the configured crop and the centroid of the raw stripe independently.
    const parameters = load(await readFile(fixture ? join(fixture, "line_follower.yaml")
      : "../src/linekart/configs/line_follower.yaml", "utf8")).line_follower.ros__parameters;
    const top = Math.trunc(parameters.roi_top_ratio * 400);
    const bottom = Math.trunc(parameters.roi_bottom_ratio * 400);
    const stripeY = await camera.evaluate((el, [top, bottom, threshold]) => {
      const pixels = el.getContext("2d").getImageData(0, top, el.width, bottom - top).data;
      let sum = 0, count = 0;
      for (let i = 0; i < pixels.length; i += 4) {
        if (pixels[i] <= threshold) {
          sum += Math.floor(i / (4 * el.width));
          count++;
        }
      }
      return top + Math.round(sum / count);
    }, [top, bottom, parameters.black_threshold]);
    assert.ok(stripeY > top && stripeY < bottom);
    await page.click('[data-view="debug"]');
    assert.deepEqual(await pixel(100, top), [0, 200, 255]);
    assert.deepEqual(await pixel(320, stripeY), [0, 255, 0]);
    assert.equal(await page.inputValue("#world"), "line_follower.sdf");
    assert.ok(await page.isVisible("#course"));
    const start = await page.getAttribute("#course circle", "cx");
    await page.click("#play");
    await page.waitForFunction(
      () => parseFloat(document.querySelector("#distance").textContent) > 0.1,
    );
    await page.click("#play");
    assert.equal(await page.textContent("#state"), "Paused");
    assert.notEqual(await page.getAttribute("#course circle", "cx"), start);
    await page.focus("#throttle");
    await page.keyboard.press("End");
    const maximum = Number(await slider.getAttribute("max"));
    assert.equal(await page.textContent("#target"), maximum.toFixed(2) + " m/s");
    await page.click("#play");
    await page.waitForFunction(
      () => parseFloat(document.querySelector("#speed").textContent) > 0.45,
    );
    // An empty camera frame must stop the robot, even with a non-zero speed limit.
    await page.selectOption("#world", "empty.sdf");
    await page.waitForFunction(
      () => document.querySelector("#time").textContent === "0.00 s",
    );
    assert.equal(await page.textContent("#state"), "Ready");
    assert.equal(await page.textContent("#distance"), "0.00 m");
    assert.equal(await page.textContent("#drive-info"), "Line lost · Stopped");
    assert.ok((await pixel(320, 370))[0] > 150);
    assert.ok(await page.isHidden("#course"));
    await page.click("#play");
    await page.waitForFunction(
      () => parseFloat(document.querySelector("#time").textContent) > 0.5,
    );
    assert.equal(await page.textContent("#speed"), "0.00 m/s");
    assert.ok(parseFloat(await page.textContent("#distance")) < 0.01);
    await page.click('[data-view="orbit"]');
    assert.ok(await camera.isHidden());
    await page.selectOption("#world", "line_follower.sdf");
    assert.ok(await page.isVisible("#course"));
    await page.click("#play");
    await page.waitForFunction(
      () => parseFloat(document.querySelector("#time").textContent) > 0.1,
    );
    await page.click("#restart");
    await page.waitForFunction(
      () => document.querySelector("#distance").textContent === "0.00 m",
    );
    assert.equal(await page.textContent("#state"), "Ready");
    assert.equal(await page.textContent("#drive-info"), "Tracking line");
    await page.click('[data-view="normal"]');
    await page.click('nav a[href="#home"]');
    await camera.waitFor({ state: "hidden" });
    await page.waitForSelector("#scene");
    assert.deepEqual(errors, []);
  }
  const hosted = process.argv.includes("--hosted");
  const deployment = hosted && process.env.SITE_URL;
  if (process.argv.includes("--dev")) {
    fixture = await mkdtemp(join(tmpdir(), "linecart-model-"));
    await cp("../src/linekart/urdf", fixture, { recursive: true });
    const config = join(fixture, "line_follower.yaml");
    await cp("../src/linekart/configs/line_follower.yaml", config);
    server = await createServer({
      configFile: false,
      plugins: [descriptionPlugin(join(fixture, "linekart.urdf.xacro"), config)],
      optimizeDeps: { exclude: ["@mujoco/mujoco"] },
      server: { host: "127.0.0.1" },
    });
    await server.listen();
  } else if (!deployment) {
    server = await preview({ preview: { host: "127.0.0.1" } });
  }
  const site = deployment || server.resolvedUrls.local[0];
  await verifyDashboard(browser, site);
  await page.goto(site);
  await page.waitForSelector("#parts img[src]");
  const expectedLinks = [
    "base_link",
    "right_wheel",
    "left_wheel",
    "caster_shaft",
    "caster_ball",
    "fork_mast_link",
    "fork_carriage_link",
    "camera_link",
    "imu_link",
    "ir_link",
    "distance_link",
  ];
  assert.equal(await page.locator("#parts button").count(), expectedLinks.length);
  assert.equal(await page.getAttribute("#source", "download"), "linekart.urdf.xacro");
  await verifyDetails("5 kg", "teal", "#0A8585");
  await page.click("#next");
  await verifyDetails("95 g", "charcoal", "#1F2429");
  await page.click("#previous");
  assert.equal(await page.locator("#visuals").count(), 0);
  await page.click("#exploded");
  await page.waitForTimeout(1800);
  assert.equal(await page.getAttribute("#exploded", "aria-pressed"), "true");
  for (const [i, id] of expectedLinks.entries()) {
    await page.locator("#parts button").nth(i).click();
    assert.equal(await page.textContent("#details dd"), id);
    // Pick the projected link again after changing the sidebar selection.
    await page.waitForFunction(
      () =>
        document.querySelector("#tag").textContent ===
        document.querySelector("#details h2").textContent,
    );
    const marker = await page.locator("#pointer circle").first().boundingBox();
    await page.click("#next");
    await page.mouse.click(
      marker.x + marker.width / 2,
      marker.y + marker.height / 2,
    );
    assert.equal(await page.textContent("#details dd"), id);
    if (id === "caster_shaft") await verifyDetails("45 g", "silver", "#A6ADB8");
    if (id === "imu_link") await verifyDetails("10 g", "yellow", "#F2C714");
    if (id === "camera_link") await verifyDetails("60 g", "orange", "#FF610D");
    if (id === "caster_ball")
      await verifyDetails("35 g", "charcoal", "#1F2429");
  }
  await page.click("#assembled");
  await page.click("#workspace");
  await page.click("dialog a");
  await page.waitForSelector("#documentation");
  await page.click('a[href="#about"]');
  await page.waitForSelector("#about");
  await page.click("#theme");
  assert.equal(await page.getAttribute("html", "class"), "light");
  await page.click("#theme");
  await verifySimulation();
  if (fixture) {
    const commands = await page.evaluate(async () => {
      const { createController } = await import("/line-follower.js");
      const update = createController(640);
      return [
        update({ x: 480 }, 0, 1),
        update({ x: 160 }, 0.033, 1),
        update(null, 0.067, 1),
        update(null, 3.1, 1),
        update({ x: 240 }, 4, 1),
      ];
    });
    assert.deepEqual(commands, [
      { linear: 0.625, angular: -0.6 },
      { linear: 0.625, angular: 1.5 },
      { linear: 0, angular: 0.5 },
      { linear: 0, angular: 0 },
      { linear: 0.8125, angular: 0.3 },
    ]);
    const properties = join(fixture, "properties.xacro");
    const input = await readFile(properties, "utf8");
    const initial = await page.getAttribute("#parts img", "src");
    const updated = input
      .replace('name="base_mass" value="5.0"', 'name="base_mass" value="2.75"')
      .replace(
        'name="chassis_colour" value="teal"',
        'name="chassis_colour" value="blue"',
      )
      .replace(
        'name="base_length" value="0.30"',
        'name="base_length" value="0.337"',
      );
    await writeFile(properties, updated);
    await page.waitForFunction(() =>
      document
        .querySelector("#details")
        ?.textContent.includes("337 × 145 × 50"),
    );
    await verifyDetails("2.75 kg", "blue", "#0000CC");
    assert.notEqual(await page.getAttribute("#parts img", "src"), initial);
    const model = join(fixture, "linekart.urdf.xacro");
    const withCamera = (await readFile(model, "utf8")).replace(
      "</robot>",
      `<link name="test_camera">
        <visual><geometry><box size="0.05 0.05 0.02"/></geometry><material name="orange"/></visual>
        <visual><origin xyz="0 0 0.015"/><geometry><sphere radius="0.01"/></geometry></visual>
      </link>
      <joint name="test_mount" type="fixed"><parent link="base_link"/><child link="test_camera"/><origin xyz="0 0 0.04"/></joint>
      </robot>`,
    );
    await writeFile(model, withCamera);
    await page.waitForSelector(`#parts button:nth-child(${expectedLinks.length + 1}) img[src]`);
    await verifyDetails("2.75 kg", "blue", "#0000CC");
    assert.match(await page.textContent("#details"), /337 × 145 × 50/);
    assert.notEqual(await page.getAttribute("#parts img", "src"), initial);
    await page.locator("#parts button").nth(expectedLinks.length).click();
    assert.equal(await page.textContent("#mass"), "Unspecified");
    assert.equal(await page.textContent("#material"), "orange / Unspecified");
    assert.equal(await page.locator("#colour span").count(), 2);
    assert.match(
      await page.textContent("#details"),
      /50 × 50 × 20 mm \/ Ø20 mm/,
    );
    await writeFile(
      properties,
      updated.replace('value="0.337"', 'value="0.352"'),
    );
    await page.waitForFunction(() =>
      document
        .querySelector("#details")
        ?.textContent.includes("352 × 145 × 50"),
    );
    console.log(
      "Passed: automatic reload on model and Xacro include saves, new link, multiple visuals and thumbnail",
    );
  }
  console.log(
    "Passed: all sidebar and mesh selections, routes, theme, both simulation worlds and controls",
  );
  await page.setViewportSize({ width: 390, height: 844 });
  if (hosted) {
    await page.goto(site);
  } else {
    await page.goto(pathToFileURL(resolve("index.html")).href);
    await page.waitForURL("**/LineCart.html");
  }
  await page.waitForSelector("#parts img[src]");
  assert.equal(
    await page.evaluate(() => document.documentElement.scrollWidth),
    390,
  );
  await verifyDetails("5 kg", "teal", "#0A8585");
  await verifySimulation();
  console.log("Passed: mobile layout and simulation", hosted ? site : "portable build");
} finally {
  await browser.close();
  await server?.close();
  if (fixture) await rm(fixture, { recursive: true, force: true });
}
