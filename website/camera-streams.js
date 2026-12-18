// Decode ROS Image messages with their declared stride and encoding. Only active views are subscribed.
const streams = {
  center: '/camera/center/image_raw',
  left: '/camera/left/image_raw',
  right: '/camera/right/image_raw',
  depth: '/camera/depth/image_raw',
  ir: '/ir_sensor/image_raw',
  aruco: '/perception/aruco/debug_image'
};
const $ = selector => document.querySelector(selector);
export const cameraTopics = streams;
export function imageBytes(data) {
  if (Array.isArray(data)) return Uint8Array.from(data);
  if (typeof data === 'string' && data) {
    const raw = atob(data);
    return Uint8Array.from(raw, c => c.charCodeAt(0));
  }
  return null;
}
export function createCameraStreams() {
  const states = new Map(),
    subscription = new Map();
  let section = 'overview',
    single = null,
    socket,
    prefix = '';
  const grid = $('#camera-tiles'),
    selector = $('#camera-select');

  function syncTiles() {
    grid.classList.toggle('single', Boolean(single));
    for (const figure of grid.children) figure.hidden = section === 'cameras' && single !== null && figure.dataset.camera !== single;
    $('#camera-grid').setAttribute('aria-pressed', String(!single));
  }

  function syncSubscriptions() {
    if (socket?.readyState !== WebSocket.OPEN) return;
    const desired = new Set(section === 'cameras' ? single ? [single] : Object.keys(streams) : section === 'docking' ? ['center', 'aruco'] : section === 'sensors' ? ['ir'] : []);
    // IR is also used for the existing luminance readout throughout the dashboard.
    desired.add('ir');
    const interval = name => single === name || section === 'docking' && name === 'center' ? 150 : 500;
    for (const [name, record] of subscription) if (!desired.has(name) || record.interval !== interval(name)) {
      socket.send(JSON.stringify({
        op: 'unsubscribe',
        topic: prefix + streams[name],
        id: `camera-${name}`
      }));
      subscription.delete(name);
      states.delete(name);
    }
    for (const name of desired) if (!subscription.has(name)) {
      const throttle = interval(name);
      socket.send(JSON.stringify({
        op: 'subscribe',
        id: `camera-${name}`,
        topic: prefix + streams[name],
        type: 'sensor_msgs/msg/Image',
        queue_length: 1,
        throttle_rate: throttle,
        qos: {
          depth: 1,
          history: 'keep_last',
          durability: 'volatile',
          reliability: 'best_effort'
        }
      }));
      subscription.set(name, {
        at: performance.now(),
        interval: throttle
      });
    }
  }
  selector.onchange = () => {
    single = selector.value;
    syncTiles();
    syncSubscriptions();
  };
  $('#camera-grid').onclick = () => {
    single = null;
    syncTiles();
    syncSubscriptions();
  };
  for (const figure of grid.children) {
    const button = document.createElement('button');
    button.textContent = 'Expand';
    button.setAttribute('aria-label', `Expand ${figure.dataset.camera} camera`);
    figure.querySelector('figcaption').append(button);
    button.onclick = () => {
      location.hash = 'dashboard/cameras';
      single = figure.dataset.camera;
      selector.value = single;
      syncTiles();
      syncSubscriptions();
    };
  }

  function receive(name, message) {
    const key = Object.keys(streams).find(key => streams[key] === name);
    if (!key) return false;
    const state = states.get(key) || {},
      canvas = $(`#${key}-camera`),
      width = Number(message.width),
      height = Number(message.height),
      encoding = String(message.encoding || '').toLowerCase();
    if (!Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0 || width * height > 8_000_000) return true;
    const channels = {
      rgb8: 3,
      bgr8: 3,
      rgba8: 4,
      bgra8: 4,
      mono8: 1,
      '8uc1': 1,
      '32fc1': 4,
      '16uc1': 2,
      mono16: 2
    }[encoding];
    const stride = Number(message.step) || width * channels;
    try {
      const bytes = imageBytes(message.data);
      if (!channels || !bytes || stride < width * channels || bytes.length < stride * height) {
        states.set(key, {
          ...state,
          error: 'Unsupported frame'
        });
        return true;
      }
      const previous = state.at,
        now = performance.now(),
        little = !message.is_bigendian,
        view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
      canvas.width = width;
      canvas.height = height;
      const ctx = canvas.getContext('2d'),
        frame = ctx.createImageData(width, height);
      for (let y = 0; y < height; y++) for (let x = 0; x < width; x++) {
        const i = y * stride + x * channels,
          j = (y * width + x) * 4;
        let r, g, b;
        if (encoding === '32fc1' || encoding === '16uc1' || encoding === 'mono16') {
          const metres = encoding === '32fc1' ? view.getFloat32(i, little) : view.getUint16(i, little) / 1000;
          if (Number.isFinite(metres) && metres > 0) {
            const v = Math.min(1, metres / 8);
            r = 255 * (1 - v);
            g = 255 * (1 - Math.abs(v - .5) * 2);
            b = 255 * v;
          } else r = g = b = 0;
        } else if (channels === 1) r = g = b = bytes[i];else if (encoding.startsWith('bgr')) {
          r = bytes[i + 2];
          g = bytes[i + 1];
          b = bytes[i];
        } else {
          r = bytes[i];
          g = bytes[i + 1];
          b = bytes[i + 2];
        }
        frame.data[j] = r;
        frame.data[j + 1] = g;
        frame.data[j + 2] = b;
        frame.data[j + 3] = 255;
      }
      ctx.putImageData(frame, 0, 0);
      states.set(key, {
        at: now,
        width,
        height,
        fps: previous ? 1000 / (now - previous) : null
      });
    } catch {
      states.set(key, {
        ...state,
        error: 'Frame decode failed'
      });
    }
    return true;
  }

  function render(connected) {
    for (const key of Object.keys(streams)) {
      const state = states.get(key),
        figure = $(`[data-camera="${key}"]`),
        status = $(`#${key}-camera-status`),
        age = performance.now() - (state?.at ?? -Infinity);
      const kind = !connected ? 'disconnected' : state?.error ? 'unavailable' : !subscription.has(key) ? 'unavailable' : !state?.at ? performance.now() - subscription.get(key).at > 6000 ? 'unavailable' : 'waiting' : age > 2000 ? 'stale' : 'live';
      figure.dataset.streamState = kind;
      figure.dataset.streamMessage = kind === 'live' || kind === 'stale' ? '' : kind === 'disconnected' ? 'Bridge disconnected' : kind === 'waiting' ? 'Waiting for camera' : 'Stream unavailable';
      status.textContent = kind === 'live' ? `${state.width}×${state.height}${state.fps ? ` · ${state.fps.toFixed(1)} fps` : ''}` : kind === 'stale' ? `Stale · ${(age / 1000).toFixed(1)} s` : kind === 'waiting' ? 'Waiting for stream' : kind === 'disconnected' ? 'Disconnected' : state?.error || 'Unavailable';
    }
  }
  return {
    receive,
    render,
    setSection(value) {
      section = value;
      syncTiles();
      syncSubscriptions();
    },
    connect(value, ns) {
      socket = value;
      prefix = ns;
      subscription.clear();
      syncSubscriptions();
    },
    disconnect() {
      socket = null;
      subscription.clear();
      states.clear();
      for (const key of Object.keys(streams)) {
        const canvas = $(`#${key}-camera`);
        canvas.getContext('2d').clearRect(0, 0, canvas.width, canvas.height);
      }
      render(false);
    }
  };
}
