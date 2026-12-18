export function yawFromQuat(q) {
  if (!q) return 0;
  const {
    x = 0,
    y = 0,
    z = 0,
    w = 1
  } = q;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}
export function quatFromYaw(yaw) {
  return {
    x: 0,
    y: 0,
    z: Math.sin(yaw / 2),
    w: Math.cos(yaw / 2)
  };
}

// Canvas coordinates preserve the occupancy grid's physical aspect ratio and origin rotation.
export function createNavMap(canvas, onGoalSelect) {
  const ctx = canvas.getContext('2d');
  let map,
    mapImage,
    pose,
    goal,
    scan = [],
    globalPath = [],
    localPath = [];
  let zoom = 1,
    panX = 0,
    panY = 0,
    mode = 'goal',
    drag,
    redraw = false;
  const layers = {
    global: true,
    local: true,
    scan: true
  };
  const footprint = [[.16, .12], [.16, -.12], [-.13, -.12], [-.13, .12]];

  function geometry() {
    const info = map?.info;
    const resolution = info?.resolution || .05,
      width = info?.width || 1,
      height = info?.height || 1;
    const origin = info?.origin?.position || {
        x: 0,
        y: 0
      },
      yaw = yawFromQuat(info?.origin?.orientation);
    const scale = Math.min(canvas.width / width, canvas.height / height) * zoom;
    return {
      resolution,
      width,
      height,
      origin,
      yaw,
      scale,
      left: (canvas.width - width * scale) / 2 + panX,
      top: (canvas.height - height * scale) / 2 + panY
    };
  }

  function worldToCanvas(x, y) {
    const g = geometry(),
      dx = x - g.origin.x,
      dy = y - g.origin.y,
      c = Math.cos(g.yaw),
      s = Math.sin(g.yaw);
    return {
      x: g.left + (dx * c + dy * s) / g.resolution * g.scale,
      y: g.top + (g.height - (-dx * s + dy * c) / g.resolution) * g.scale
    };
  }

  function canvasToWorld(x, y) {
    const g = geometry(),
      mx = (x - g.left) / g.scale * g.resolution,
      my = (g.height - (y - g.top) / g.scale) * g.resolution,
      c = Math.cos(g.yaw),
      s = Math.sin(g.yaw);
    return {
      x: g.origin.x + mx * c - my * s,
      y: g.origin.y + mx * s + my * c
    };
  }

  function buildMapBitmap(msg) {
    const {
      width,
      height
    } = msg.info || {};
    if (!Number.isInteger(width) || !Number.isInteger(height) || width < 1 || height < 1 || width * height > 16_000_000 || msg.data?.length !== width * height) return null;
    const bitmap = document.createElement('canvas');
    bitmap.width = width;
    bitmap.height = height;
    const bitmapCtx = bitmap.getContext('2d'),
      pixels = bitmapCtx.createImageData(width, height);
    const light = document.documentElement.classList.contains('light');
    for (let row = 0; row < height; row++) for (let col = 0; col < width; col++) {
      const value = msg.data[row * width + col],
        idx = ((height - 1 - row) * width + col) * 4;
      const color = value < 0 ? light ? 183 : 26 : value >= 65 ? light ? 48 : 224 : light ? 238 : 64;
      pixels.data.set([color, color, color, 255], idx);
    }
    bitmapCtx.putImageData(pixels, 0, 0);
    return bitmap;
  }

  function path(points, color, dashed = false) {
    if (!points.length || !mapImage) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2 * Math.min(devicePixelRatio, 2);
    ctx.setLineDash(dashed ? [6, 4] : []);
    ctx.beginPath();
    points.forEach((p, i) => {
      const q = worldToCanvas(p.x, p.y);
      if (i) ctx.lineTo(q.x, q.y);else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
    ctx.restore();
  }

  function marker(value, color, robot = false) {
    if (!value || !mapImage) return;
    const c = Math.cos(value.yaw),
      s = Math.sin(value.yaw),
      p = worldToCanvas(value.x, value.y);
    const local = (x, y) => worldToCanvas(value.x + x * c - y * s, value.y + x * s + y * c);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2 * Math.min(devicePixelRatio, 2);
    if (robot) {
      ctx.beginPath();
      footprint.forEach(([x, y], i) => {
        const q = local(x, y);
        if (i) ctx.lineTo(q.x, q.y);else ctx.moveTo(q.x, q.y);
      });
      ctx.closePath();
      ctx.globalAlpha = .38;
      ctx.fill();
      ctx.globalAlpha = 1;
      ctx.stroke();
    } else {
      ctx.beginPath();
      ctx.arc(p.x, p.y, 7 * Math.min(devicePixelRatio, 2), 0, Math.PI * 2);
      ctx.stroke();
    }
    const q = local(robot ? .26 : .20, 0);
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(q.x, q.y);
    ctx.stroke();
    ctx.restore();
  }

  function render() {
    redraw = false;
    const dpr = Math.min(devicePixelRatio, 2),
      w = Math.round(canvas.clientWidth * dpr),
      h = Math.round(canvas.clientHeight * dpr);
    if (!w || !h) return;
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg');
    ctx.fillRect(0, 0, w, h);
    if (!mapImage) return;
    const g = geometry();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImage, g.left, g.top, g.width * g.scale, g.height * g.scale);
    if (layers.global) path(globalPath, '#55b8ff');
    if (layers.local) path(localPath, '#c1f950', true);
    if (layers.scan) {
      ctx.fillStyle = '#55b8ff';
      for (const point of scan) {
        const p = worldToCanvas(point.x, point.y);
        ctx.fillRect(p.x - 1, p.y - 1, 2, 2);
      }
    }
    marker(goal, '#ffb547');
    marker(pose, '#c1f950', true);
    const metresPerPixel = g.resolution / g.scale,
      length = 1 / metresPerPixel;
    if (length < w * .6) {
      ctx.strokeStyle = '#a0a8b5';
      ctx.beginPath();
      ctx.moveTo(16, h - 18);
      ctx.lineTo(16 + length, h - 18);
      ctx.stroke();
      ctx.fillStyle = '#a0a8b5';
      ctx.font = `${12 * dpr}px monospace`;
      ctx.fillText('1 m', 16, h - 26);
    }
  }

  function schedule() {
    if (!redraw) {
      redraw = true;
      requestAnimationFrame(render);
    }
  }
  new ResizeObserver(schedule).observe(canvas);

  function point(event) {
    const bounds = canvas.getBoundingClientRect();
    return {
      x: (event.clientX - bounds.left) * canvas.width / bounds.width,
      y: (event.clientY - bounds.top) * canvas.height / bounds.height
    };
  }

  function setGoal(value) {
    if (!mapImage || ![value.x, value.y, value.yaw].every(Number.isFinite)) return false;
    const p = worldToCanvas(value.x, value.y),
      g = geometry();
    if (p.x < g.left || p.x > g.left + g.width * g.scale || p.y < g.top || p.y > g.top + g.height * g.scale) return false;
    goal = value;
    onGoalSelect?.(goal);
    schedule();
    return true;
  }
  canvas.addEventListener('pointerdown', event => {
    if (!mapImage || event.button !== 0) return;
    canvas.setPointerCapture(event.pointerId);
    const p = point(event);
    drag = {
      p,
      panX,
      panY,
      mode,
      previous: goal
    };
    if (mode === 'goal') {
      const w = canvasToWorld(p.x, p.y);
      if (!setGoal({
        ...w,
        yaw: 0
      })) drag = null;
    }
  });
  canvas.addEventListener('pointermove', event => {
    if (!drag) return;
    const p = point(event);
    if (drag.mode === 'pan') {
      panX = drag.panX + p.x - drag.p.x;
      panY = drag.panY + p.y - drag.p.y;
      schedule();
    } else if (goal && Math.hypot(p.x - drag.p.x, p.y - drag.p.y) > 4) {
      const w = canvasToWorld(p.x, p.y);
      setGoal({
        ...goal,
        yaw: Math.atan2(w.y - goal.y, w.x - goal.x)
      });
    }
  });
  canvas.addEventListener('pointerup', () => {
    drag = null;
  });
  canvas.addEventListener('pointercancel', () => {
    if (drag?.mode === 'goal') {
      goal = drag.previous;
      onGoalSelect?.(goal);
      schedule();
    }
    drag = null;
  });

  function changeZoom(factor) {
    zoom = Math.max(.5, Math.min(20, zoom * factor));
    schedule();
  }
  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    changeZoom(event.deltaY < 0 ? 1.15 : 1 / 1.15);
  }, {
    passive: false
  });

  function poses(msg) {
    return (msg?.poses || []).map(p => p.pose?.position).filter(p => Number.isFinite(p?.x) && Number.isFinite(p?.y));
  }
  return {
    setMap(msg) {
      const bitmap = buildMapBitmap(msg);
      if (!bitmap || !(msg.info.resolution > 0)) return false;
      map = msg;
      mapImage = bitmap;
      schedule();
      return true;
    },
    setPose(value) {
      pose = value;
      schedule();
    },
    setScan(value) {
      scan = value;
      schedule();
    },
    setGlobalPath(msg) {
      globalPath = poses(msg);
      schedule();
    },
    setLocalPath(msg) {
      localPath = poses(msg);
      schedule();
    },
    setMode(value) {
      mode = value;
      canvas.style.cursor = mode === 'pan' ? 'grab' : 'crosshair';
    },
    setLayer(name, enabled) {
      layers[name] = enabled;
      schedule();
    },
    zoom: changeZoom,
    fit() {
      zoom = 1;
      panX = panY = 0;
      schedule();
    },
    recenter() {
      if (pose) {
        const p = worldToCanvas(pose.x, pose.y);
        panX += canvas.width / 2 - p.x;
        panY += canvas.height / 2 - p.y;
        schedule();
      }
    },
    refresh() {
      if (map) mapImage = buildMapBitmap(map);
      schedule();
    },
    setGoal,
    clear() {
      map = mapImage = pose = goal = null;
      scan = globalPath = localPath = [];
      zoom = 1;
      panX = panY = 0;
      schedule();
    },
    getGoal() {
      return goal;
    }
  };
}
