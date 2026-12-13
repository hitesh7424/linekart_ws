// Browser port of linekart/control/line_follower.py. Commands are in m/s and rad/s.
import { parameters as p } from 'virtual:linecart'

const clamp = (value, min, max) => Math.max(min, Math.min(max, value))

export function createDetector(cv, width, height) {
  const top = clamp(Math.trunc(height * p.roi_top_ratio), 0, height - 1)
  const bottom = clamp(Math.trunc(height * p.roi_bottom_ratio), top + 1, height)
  // The simulation owns a single camera. Reuse its OpenCV buffers across frames and worlds.
  const rgba = new cv.Mat(bottom - top, width, cv.CV_8UC4)
  const gray = new cv.Mat(),
    mask = new cv.Mat(),
    hierarchy = new cv.Mat()
  const kernel = cv.Mat.ones(3, 3, cv.CV_8U)
  const blur = new cv.Size(5, 5)
  const contours = new cv.MatVector()
  function detect(ctx) {
    rgba.data.set(ctx.getImageData(0, top, width, bottom - top).data)
    cv.cvtColor(rgba, gray, cv.COLOR_RGBA2GRAY)
    cv.GaussianBlur(gray, gray, blur, 0)
    cv.threshold(gray, mask, p.black_threshold, 255, cv.THRESH_BINARY_INV)
    cv.morphologyEx(mask, mask, cv.MORPH_OPEN, kernel)
    cv.morphologyEx(mask, mask, cv.MORPH_CLOSE, kernel)
    cv.findContours(mask, contours, hierarchy, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    let largest = 0,
      center = null
    for (let i = 0; i < contours.size(); i++) {
      const contour = contours.get(i)
      try {
        const area = cv.contourArea(contour)
        if (area < p.min_contour_area || area <= largest) continue
        const { m00, m10, m01 } = cv.moments(contour)
        if (m00 > 0) {
          largest = area
          center = { x: m10 / m00, y: top + m01 / m00 }
        }
      } finally {
        contour.delete()
      }
    }
    return center
  }
  return { top, bottom, detect }
}

export function createController(width) {
  let previous = 0,
    integral = 0,
    lastTime = null,
    lostSince = null
  return (center, time, maxSpeed) => {
    const dt = lastTime === null ? 0 : time - lastTime
    lastTime = time
    if (!center) {
      lostSince ??= time
      const search = time - lostSince < p.lost_timeout_sec && Math.abs(previous) > 1e-3
      return { linear: 0, angular: search ? -Math.sign(previous) * p.search_angular_vel : 0 }
    }
    const error = (center.x - width / 2) / (width / 2)
    let derivative = 0
    if (dt > 0 && dt < 0.5) {
      integral = clamp(integral + error * dt, -1, 1)
      derivative = (error - previous) / dt
    }
    previous = error
    lostSince = null
    const turn = -(p.kp * error + p.ki * integral + p.kd * derivative)
    return {
      linear: clamp(maxSpeed * (1 - p.speed_turn_gain * Math.abs(error)), p.min_linear_vel, maxSpeed),
      angular: clamp(turn, -p.max_angular_vel, p.max_angular_vel),
    }
  }
}
