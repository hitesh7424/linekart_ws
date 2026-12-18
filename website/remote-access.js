const site = 'robo.hitesh.sbs'
const bridge = 'https://bridge.hitesh.sbs'

export function usesRemoteAccess() {
  return location.hostname === site || location.hostname.endsWith('.vercel.app')
}

export function createRemoteAccess(setDashboardEnabled) {
  const gate = document.querySelector('#account-gate')
  const content = document.querySelector('#dashboard-content')
  const message = document.querySelector('#account-message')
  const signIn = document.querySelector('#account-sign-in')
  const retry = document.querySelector('#account-retry')
  const account = document.querySelector('#account-email')
  const signOut = document.querySelector('#account-sign-out')
  let visible = false, authorized = false, request, timer

  function cancelCheck() {
    clearTimeout(timer)
    request?.abort()
    request = undefined
  }

  function lock(status, checking = false) {
    if (authorized) setDashboardEnabled(false)
    authorized = false
    content.hidden = true
    gate.hidden = false
    account.textContent = ''
    message.textContent = status
    signIn.hidden = checking
    retry.hidden = checking
  }

  async function verify() {
    cancelCheck()
    if (!visible) return
    if (location.hostname !== site) {
      lock('Sign in with an authorized Google account to use the live robot dashboard.')
      return
    }
    if (!authorized) lock('Checking your session…', true)
    const check = new AbortController()
    request = check
    const timeout = setTimeout(() => check.abort(), 6000)
    try {
      const response = await fetch(bridge + '/session', {
        credentials: 'include',
        redirect: 'error',
        cache: 'no-store',
        signal: check.signal,
      })
      if (!response.ok) throw new Error('Sign-in required')
      const user = await response.json()
      if (typeof user.email !== 'string' || !user.email) throw new Error('Invalid session')
      if (!visible || request !== check) return
      account.textContent = user.email
      gate.hidden = true
      content.hidden = false
      if (!authorized) {
        authorized = true
        setDashboardEnabled(true)
      }
      timer = setTimeout(verify, 30000)
    } catch {
      if (visible && request === check) {
        lock('Sign in with an authorized Google account to use the live robot dashboard.')
      }
    } finally {
      clearTimeout(timeout)
      if (request === check) request = undefined
    }
  }

  retry.onclick = verify
  signOut.onclick = () => {
    cancelCheck()
    lock('You signed out of the dashboard.')
    // Cloudflare revokes the server-side session and clears its HttpOnly cookie.
    window.open(bridge + '/cdn-cgi/access/logout', '_blank', 'noopener')
  }
  window.addEventListener('focus', () => {
    if (visible && authorized) verify()
  })

  return {
    setVisible(active) {
      visible = active
      cancelCheck()
      if (active) verify()
      else {
        if (authorized) setDashboardEnabled(false)
        authorized = false
        content.hidden = true
        gate.hidden = true
      }
    },
  }
}
