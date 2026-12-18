export function yawFromQuat(q) {
  if (!q) return 0
  const x = q.x ?? 0, y = q.y ?? 0, z = q.z ?? 0, w = q.w ?? 1
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}

export function quatFromYaw(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
}

export function createNavMap(canvas, onGoalSelect) {
  const ctx = canvas.getContext('2d')
  let map = null
  let mapImage = null
  let pose = null
  let globalPath = []
  let localPath = []
  let goal = null
  let dragStart = null

  function originTransform() {
    if (!map) return { ox: 0, oy: 0, cos: 1, sin: 0, res: 0.05, w: 1, h: 1 }
    const res = map.info.resolution || 0.05
    const ox = map.info.origin?.position?.x ?? 0
    const oy = map.info.origin?.position?.y ?? 0
    const yaw = yawFromQuat(map.info.origin?.orientation)
    return { ox, oy, cos: Math.cos(yaw), sin: Math.sin(yaw), res, w: map.info.width, h: map.info.height }
  }

  function worldToCanvas(wx, wy) {
    const { ox, oy, cos, sin, res, w, h } = originTransform()
    const dx = wx - ox
    const dy = wy - oy
    const mx = dx * cos + dy * sin
    const my = -dx * sin + dy * cos
    return {
      x: (mx / res) * (canvas.width / w),
      y: (h - 1 - my / res) * (canvas.height / h),
    }
  }

  function canvasToWorld(cx, cy) {
    const { ox, oy, cos, sin, res, w, h } = originTransform()
    const px = (cx / canvas.width) * w
    const py = (cy / canvas.height) * h
    const mx = px * res
    const my = (h - 1 - py) * res
    return {
      x: ox + mx * cos - my * sin,
      y: oy + mx * sin + my * cos,
    }
  }

  function buildMapBitmap(msg) {
    const w = msg.info?.width ?? 0
    const h = msg.info?.height ?? 0
    if (!w || !h || !Array.isArray(msg.data)) return null
    const off = document.createElement('canvas')
    off.width = w
    off.height = h
    const octx = off.getContext('2d')
    const img = octx.createImageData(w, h)
    for (let row = 0; row < h; ++row) {
      const py = h - 1 - row
      for (let col = 0; col < w; ++col) {
        const val = msg.data[row * w + col]
        const idx = (py * w + col) * 4
        if (val < 0) {
          img.data[idx] = 28; img.data[idx + 1] = 32; img.data[idx + 2] = 40; img.data[idx + 3] = 255
        } else if (val >= 65) {
          img.data[idx] = 225; img.data[idx + 1] = 230; img.data[idx + 2] = 238; img.data[idx + 3] = 255
        } else {
          img.data[idx] = 52; img.data[idx + 1] = 60; img.data[idx + 2] = 74; img.data[idx + 3] = 255
        }
      }
    }
    octx.putImageData(img, 0, 0)
    return off
  }

  function drawPath(poses, color, width) {
    if (!map || !poses.length) return
    ctx.save()
    ctx.strokeStyle = color
    ctx.lineWidth = width
    ctx.beginPath()
    poses.forEach((p, i) => {
      const pt = worldToCanvas(p.pose.position.x, p.pose.position.y)
      if (i === 0) ctx.moveTo(pt.x, pt.y)
      else ctx.lineTo(pt.x, pt.y)
    })
    ctx.stroke()
    ctx.restore()
  }

  function drawArrow(wx, wy, yaw, color, radius = 6) {
    if (!map) return
    const pt = worldToCanvas(wx, wy)
    ctx.save()
    ctx.translate(pt.x, pt.y)
    ctx.rotate(-yaw)
    ctx.fillStyle = color
    ctx.beginPath()
    ctx.arc(0, 0, radius, 0, Math.PI * 2)
    ctx.fill()
    ctx.strokeStyle = '#ffffff'
    ctx.lineWidth = 2
    ctx.beginPath()
    ctx.moveTo(0, 0)
    ctx.lineTo(radius + 8, 0)
    ctx.stroke()
    ctx.restore()
  }

  function render() {
    ctx.clearRect(0, 0, canvas.width, canvas.height)
    if (mapImage) {
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(mapImage, 0, 0, canvas.width, canvas.height)
    } else {
      ctx.fillStyle = '#14171d'
      ctx.fillRect(0, 0, canvas.width, canvas.height)
    }
    drawPath(globalPath, '#61afef', 2)
    drawPath(localPath, '#98c379', 2.5)
    if (goal) drawArrow(goal.x, goal.y, goal.yaw, '#e5c07b', 5)
    if (pose) drawArrow(pose.x, pose.y, pose.yaw, '#e06c75', 6)
  }

  function pointerCoords(event) {
    const rect = canvas.getBoundingClientRect()
    return {
      x: ((event.clientX - rect.left) / rect.width) * canvas.width,
      y: ((event.clientY - rect.top) / rect.height) * canvas.height,
    }
  }

  canvas.addEventListener('pointerdown', event => {
    if (!map) return
    canvas.setPointerCapture(event.pointerId)
    dragStart = pointerCoords(event)
    const w = canvasToWorld(dragStart.x, dragStart.y)
    goal = { x: w.x, y: w.y, yaw: 0 }
    render()
  })

  canvas.addEventListener('pointermove', event => {
    if (!dragStart || !map) return
    const cur = pointerCoords(event)
    const dx = cur.x - dragStart.x
    const dy = cur.y - dragStart.y
    if (Math.hypot(dx, dy) > 4) {
      goal.yaw = Math.atan2(-dy, dx)
      render()
    }
  })

  canvas.addEventListener('pointerup', () => {
    if (!dragStart || !goal) return
    dragStart = null
    onGoalSelect?.(goal)
  })

  return {
    setMap(msg) {
      map = msg
      mapImage = buildMapBitmap(msg)
      render()
    },
    setPose(nextPose) {
      pose = nextPose
      render()
    },
    setGlobalPath(msg) {
      globalPath = msg?.poses ?? []
      render()
    },
    setLocalPath(msg) {
      localPath = msg?.poses ?? []
      render()
    },
    clear() {
      map = mapImage = pose = goal = null
      globalPath = localPath = []
      render()
    },
    getGoal() {
      return goal
    },
  }
}
