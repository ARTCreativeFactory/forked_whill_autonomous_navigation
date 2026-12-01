"""Small read-only HTTP/SSE server; no ROS callbacks or commands in request handlers."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
import json
import threading
import time


class MonitorHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, state, assets, route, web_dir, stream_rate_hz, max_clients):
        super().__init__(address, MonitorHandler)
        self.state = state
        self.assets = assets
        self.route = route
        self.web_dir = Path(web_dir)
        self.stream_period = 1.0 / stream_rate_hz
        self.client_limit = threading.BoundedSemaphore(max_clients)
        self.stopping = threading.Event()

    def server_close(self):
        self.stopping.set()
        super().server_close()


class MonitorHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'WHILL-Monitor/0.1'

    def log_message(self, format, *args):
        # Avoid verbose logs of frequent browser reconnects or status polls.
        if args and str(args[1]) not in ('200',):
            super().log_message(format, *args)

    def _headers(self, status, mime, length=None, cache='no-store'):
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', cache)
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; object-src 'none'; base-uri 'none'; frame-ancestors 'none'")
        if length is not None:
            self.send_header('Content-Length', str(length))
        self.end_headers()

    def _send(self, body, mime, cache='no-store'):
        self._headers(200, mime, len(body), cache)
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, value):
        self._send(json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode('utf-8'),
                   'application/json; charset=utf-8')

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/':
            self._send((self.server.web_dir / 'index.html').read_bytes(), 'text/html; charset=utf-8')
        elif path == '/app.js':
            self._send((self.server.web_dir / 'app.js').read_bytes(), 'text/javascript; charset=utf-8')
        elif path == '/style.css':
            self._send((self.server.web_dir / 'style.css').read_bytes(), 'text/css; charset=utf-8')
        elif path == '/api/map':
            self._json(self.server.assets.metadata)
        elif path == '/api/route':
            self._json({'waypoints': self.server.route})
        elif path == '/map.png':
            self._send(self.server.assets.png, 'image/png', cache='private, max-age=3600')
        elif path == '/api/events':
            self._events()
        elif path == '/healthz':
            self._json({'service': 'whill_web_monitor', 'status': 'up'})
        else:
            body = b'Not Found'
            self._headers(404, 'text/plain; charset=utf-8', len(body))
            self.wfile.write(body)

    def do_POST(self):
        body = b'Read-only monitor: POST not supported'
        self._headers(405, 'text/plain; charset=utf-8', len(body))
        self.wfile.write(body)
        self.close_connection = True

    def _events(self):
        if not self.server.client_limit.acquire(blocking=False):
            body = b'Too many clients'
            self._headers(503, 'text/plain; charset=utf-8', len(body))
            self.wfile.write(body)
            return
        self.close_connection = True
        try:
            self._headers(200, 'text/event-stream; charset=utf-8')
            self.wfile.write(b'retry: 3000\n\n')
            while not self.server.stopping.is_set():
                state = self.server.state.snapshot()
                payload = json.dumps(state, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
                self.wfile.write(('data: ' + payload + '\n\n').encode('utf-8'))
                self.wfile.flush()
                self.server.stopping.wait(self.server.stream_period)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
            pass
        finally:
            self.server.client_limit.release()
