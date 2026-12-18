import { usesRemoteAccess } from './remote-access.js'

const $ = selector => document.querySelector(selector)
const storageKey = 'robo.bridge'

export function createBridge(setMode, receive, subscribe) {
  const endpoint = $('#bridge-url')
  const retryButton = $('#cancel-retry')
  let socket, retry, hint, timeout, attempts = 0, enabled = true, visible = false
  const remote = usesRemoteAccess()
  endpoint.value = remote ? 'wss://bridge.hitesh.sbs' : 'ws://127.0.0.1:9090'
  endpoint.readOnly = remote
  if (!remote) {
    try { endpoint.value = localStorage.getItem(storageKey) || endpoint.value } catch { /* private browsing */ }
  }

  function clearTimers() {
    clearTimeout(hint)
    clearTimeout(timeout)
    clearTimeout(retry)
    retryButton.hidden = true
  }

  function close(reason, reconnect = false) {
    clearTimers()
    const previous = socket
    const again = reconnect && enabled && visible
    const seconds = Math.min(30, 2 ** attempts)
    // Release the current manual session while its transport is still available.
    setMode('offline', reason + (again ? ' · Retrying in ' + seconds + ' s' : ''))
    socket = null
    previous?.close()
    if (again) {
      attempts++
      retryButton.hidden = false
      retry = setTimeout(connect, seconds * 1000)
    }
  }

  function stop() {
    enabled = false
    attempts = 0
    close('Bridge disconnected')
  }

  function connect() {
    if (!visible || !enabled || socket) return
    clearTimers()
    const namespace = $('#robot-namespace').value.trim().replace(/^\/+|\/+$/g, '')
    if (namespace && !namespace.split('/').every(part => /^[A-Za-z_][A-Za-z0-9_]*$/.test(part))) {
      return close('Enter a valid ROS robot namespace.')
    }
    let url, ws
    try {
      url = new URL(endpoint.value)
      if (!['ws:', 'wss:'].includes(url.protocol) || url.username || url.password || url.hash) throw Error()
    } catch {
      return close('Enter a valid ws:// or wss:// bridge URL.')
    }
    setMode('connecting', 'Connecting to ROS 2…')
    const blocked = 'Check local network access or use a TLS-enabled wss:// bridge.'
    try {
      socket = ws = new WebSocket(url)
    } catch (error) {
      return close(error.name === 'SecurityError' ? blocked : 'Invalid WebSocket URL.')
    }
    hint = setTimeout(() => {
      $('#bridge-status').textContent = url.hostname.endsWith('.local')
        ? 'Still connecting. Check local network permission or try the ROS host’s LAN IP.'
        : 'Still connecting. Check the bridge address and port.'
    }, 7000)
    timeout = setTimeout(() => close('Bridge timed out', true), 30000)
    ws.onopen = () => {
      if (socket !== ws) return
      clearTimers()
      attempts = 0
      if (!remote && !url.search) {
        try { localStorage.setItem(storageKey, endpoint.value) } catch { /* storage unavailable */ }
      }
      setMode('live', 'Bridge connected')
      subscribe(ws)
    }
    ws.onerror = ws.onclose = () => {
      if (socket !== ws) return
      const reason = location.protocol === 'https:' && url.protocol === 'ws:' ? blocked : 'Bridge unavailable'
      close(reason, true)
    }
    ws.onmessage = event => {
      if (socket !== ws) return
      try {
        const frame = JSON.parse(event.data)
        if (frame.op === 'publish') receive(frame.topic, frame.msg)
        else if (['action_result','action_feedback','service_response','status'].includes(frame.op)) receive(null, frame)
      } catch {
        close('Invalid bridge message. Check the server address.')
      }
    }
  }

  $('#bridge-form').onsubmit = event => {
    event.preventDefault()
    if (socket) return stop()
    enabled = true
    attempts = 0
    connect()
  }
  retryButton.onclick = stop
  endpoint.oninput = () => { if (!retryButton.hidden) stop() }
  return {
    get socket() { return socket },
    setVisible(active) {
      visible = active
      if (visible) connect()
      else if (socket || !retryButton.hidden) close('Bridge disconnected')
    },
  }
}
