"""Servidor HTTP + WebSocket mínimo, solo con la librería estándar.

Sirve los archivos de la página (web/) y abre /ws para el intercambio en vivo con el nodo de la
estación. Sin dependencias nuevas: la laptop ya tiene todo, y en el laboratorio puede no haber
internet para instalar paquetes.

WebSocket (RFC 6455): solo lo que usa la página, que son mensajes de texto (JSON) no fragmentados,
ping/pong y cierre. Los mensajes del navegador llegan enmascarados; los del servidor van sin máscara.
"""

import base64
import gzip
import hashlib
import json
import mimetypes
import os
import socket
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
MAX_MESSAGE = 1 << 20          # 1 MB: lo que manda el navegador son teclas y formularios

mimetypes.add_type('text/javascript', '.js')
mimetypes.add_type('application/octet-stream', '.bin')


def accept_key(client_key):
    """Sec-WebSocket-Accept para la llave del navegador."""
    return base64.b64encode(hashlib.sha1((client_key + WS_GUID).encode()).digest()).decode()


def encode_frame(payload, opcode=0x1):
    """Un cuadro completo (FIN) sin máscara, como los manda un servidor."""
    if isinstance(payload, str):
        payload = payload.encode()
    n = len(payload)
    if n < 126:
        header = struct.pack('!BB', 0x80 | opcode, n)
    elif n < 1 << 16:
        header = struct.pack('!BBH', 0x80 | opcode, 126, n)
    else:
        header = struct.pack('!BBQ', 0x80 | opcode, 127, n)
    return header + payload


def read_frame(rfile):
    """Lee un cuadro. Devuelve (opcode, payload) o None si se cerró la conexión."""
    head = rfile.read(2)
    if len(head) < 2:
        return None
    b0, b1 = head
    opcode, masked, n = b0 & 0x0F, b1 & 0x80, b1 & 0x7F
    if n == 126:
        n = struct.unpack('!H', rfile.read(2))[0]
    elif n == 127:
        n = struct.unpack('!Q', rfile.read(8))[0]
    if n > MAX_MESSAGE:
        return None
    mask = rfile.read(4) if masked else b''
    data = rfile.read(n)
    if len(data) < n:
        return None
    if masked:
        data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
    return opcode, data


class Client:
    """Una conexión WebSocket abierta."""

    def __init__(self, handler):
        self.handler = handler
        self.lock = threading.Lock()
        self.closed = False
        self.view = ''                 # 'operador' o 'nino', lo dice la página al conectarse

    def send(self, text):
        if self.closed:
            return False
        try:
            with self.lock:
                self.handler.wfile.write(encode_frame(text))
                self.handler.wfile.flush()
            return True
        except (OSError, ValueError):
            self.closed = True
            return False


class WebServer:
    """Archivos estáticos + rutas extra + /ws. on_message(client, dict) recibe lo que manda la página."""

    def __init__(self, static_dir, port=8080, host='0.0.0.0', on_message=None, on_connect=None, routes=None):
        self.static_dir = os.path.abspath(static_dir)    # sin realpath: con --symlink-install son enlaces
        self.on_message = on_message or (lambda c, m: None)
        self.on_connect = on_connect or (lambda c: None)
        self.routes = routes or {}     # ruta -> función que devuelve (bytes, content_type)
        self.clients = set()
        self._lock = threading.Lock()
        self.httpd = ThreadingHTTPServer((host, port), self._handler_class())
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self._thread.start()

    def stop(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    def broadcast(self, message, view=None):
        """Manda un dict (como JSON) a todas las páginas abiertas, o solo a las de una vista."""
        text = json.dumps(message, separators=(',', ':'))
        with self._lock:
            clients = list(self.clients)
        for c in clients:
            if (view is None or c.view == view) and not c.send(text):
                with self._lock:
                    self.clients.discard(c)

    def has_clients(self):
        with self._lock:
            return bool(self.clients)

    def _handler_class(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, fmt, *args):     # sin una línea por cada archivo servido
                pass

            def do_GET(self):
                path = self.path.split('?', 1)[0]
                if path == '/ws' and self.headers.get('Upgrade', '').lower() == 'websocket':
                    self._websocket()
                    return
                if path in server.routes:
                    body, ctype = server.routes[path]()
                    self._send(body, ctype)
                    return
                if path == '/':
                    path = '/index.html'
                full = os.path.normpath(os.path.join(server.static_dir, path.lstrip('/')))
                if not full.startswith(server.static_dir + os.sep) or not os.path.isfile(full):
                    self._send(b'No existe', 'text/plain; charset=utf-8', status=404)
                    return
                with open(full, 'rb') as f:
                    body = f.read()
                ctype = mimetypes.guess_type(full)[0] or 'application/octet-stream'
                if ctype.startswith('text/') or ctype.endswith('javascript'):
                    ctype += '; charset=utf-8'
                self._send(body, ctype, cache=path.startswith('/vendor/'))

            def _send(self, body, ctype, status=200, cache=False):
                gz = len(body) > 2048 and 'gzip' in self.headers.get('Accept-Encoding', '')
                if gz:
                    body = gzip.compress(body, compresslevel=5)
                self.send_response(status)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'max-age=86400' if cache else 'no-cache')
                if gz:
                    self.send_header('Content-Encoding', 'gzip')
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):    # la página se cerró o recargó a medias
                    self.close_connection = True

            def _websocket(self):
                key = self.headers.get('Sec-WebSocket-Key')
                if not key:
                    self._send(b'Falta Sec-WebSocket-Key', 'text/plain', status=400)
                    return
                self.send_response(101, 'Switching Protocols')
                self.send_header('Upgrade', 'websocket')
                self.send_header('Connection', 'Upgrade')
                self.send_header('Sec-WebSocket-Accept', accept_key(key))
                self.end_headers()
                self.wfile.flush()
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                client = Client(self)
                with server._lock:
                    server.clients.add(client)
                try:
                    server.on_connect(client)
                    while True:
                        frame = read_frame(self.rfile)
                        if frame is None:
                            break
                        opcode, data = frame
                        if opcode == 0x8:                       # cierre
                            break
                        if opcode == 0x9:                       # ping -> pong
                            with client.lock:
                                self.wfile.write(encode_frame(data, opcode=0xA))
                            continue
                        if opcode != 0x1:
                            continue
                        try:
                            message = json.loads(data.decode())
                        except (UnicodeDecodeError, json.JSONDecodeError):
                            continue
                        server.on_message(client, message)
                except OSError:
                    pass
                finally:
                    client.closed = True
                    with server._lock:
                        server.clients.discard(client)
                    self.close_connection = True

        return Handler
