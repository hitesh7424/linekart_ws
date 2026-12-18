#!/usr/bin/env python3
"""Browser account endpoints behind the authenticated Cloudflare Tunnel."""

import base64
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


WEBSITE = 'https://robo.hitesh.sbs'


class AccessHandler(BaseHTTPRequestHandler):
    def respond(self, code, body=b'', headers=None):
        self.send_response(code)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Content-Type-Options', 'nosniff')
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path not in ('/login', '/session'):
            self.respond(404)
            return

        # Both ingress routes require Cloudflared to validate the Access JWT.
        # This listener is reachable only on loopback. Never return the JWT.
        token = self.headers.get('Cf-Access-Jwt-Assertion', '')
        try:
            payload = token.split('.')[1]
            claims = json.loads(base64.urlsafe_b64decode(payload + '=' * (-len(payload) % 4)))
            email = claims['email']
            if not isinstance(email, str) or not email:
                raise ValueError('Missing user email')
        except (ValueError, KeyError, IndexError, TypeError):
            self.respond(401)
            return

        if path == '/login':
            self.respond(302, headers={'Location': WEBSITE + '/#dashboard'})
            return

        if self.headers.get('Origin') != WEBSITE:
            self.respond(403)
            return

        body = json.dumps({'email': email}).encode()
        self.respond(200, body, {
            'Content-Type': 'application/json',
            'Access-Control-Allow-Origin': WEBSITE,
            'Access-Control-Allow-Credentials': 'true',
            'Vary': 'Origin',
        })


if __name__ == '__main__':
    ThreadingHTTPServer(('127.0.0.1', 9091), AccessHandler).serve_forever()
