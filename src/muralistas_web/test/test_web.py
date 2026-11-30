import base64
import json
import os
import socket
import struct

import numpy as np
import pytest

from muralistas_web.robot_model import decimate
from muralistas_web.sessions import build_command, list_profiles, read_profile
from muralistas_web.ws_server import WebServer, accept_key, encode_frame

HERE = os.path.dirname(os.path.realpath(__file__))
PROFILE = os.path.join(HERE, '..', '..', 'muralistas_bringup', 'config', 'perfiles', 'nino_ejemplo.yaml')


def test_llave_del_handshake_como_en_el_rfc():
    assert accept_key('dGhlIHNhbXBsZSBub25jZQ==') == 's3pPLMBiTxaQ9kYGzzhZRbK+xOo='


def _client_frame(text):
    data = text.encode()
    mask = b'\x01\x02\x03\x04'
    return struct.pack('!BB', 0x81, 0x80 | len(data)) + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data))


def _read_server_frame(sock):
    b0, b1 = sock.recv(2)
    n = b1 & 0x7F
    if n == 126:
        n = struct.unpack('!H', sock.recv(2))[0]
    data = b''
    while len(data) < n:
        data += sock.recv(n - len(data))
    return json.loads(data)


def test_websocket_ida_y_vuelta(tmp_path):
    (tmp_path / 'index.html').write_text('<h1>hola</h1>')
    got = []
    server = WebServer(str(tmp_path), port=0, host='127.0.0.1', on_message=lambda c, m: got.append(m),
                       on_connect=lambda c: c.send(json.dumps({'type': 'hello'})))
    server.start()
    try:
        s = socket.create_connection(('127.0.0.1', server.port), timeout=3)
        key = base64.b64encode(os.urandom(16)).decode()
        s.sendall((f'GET /ws HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n').encode())
        head = b''
        while b'\r\n\r\n' not in head:
            head += s.recv(1)
        assert b'101' in head.split(b'\r\n')[0] and accept_key(key).encode() in head
        assert _read_server_frame(s) == {'type': 'hello'}
        s.sendall(_client_frame(json.dumps({'type': 'switch', 'id': 0, 'pressed': True})))
        server.broadcast({'type': 'frame', 'x': list(range(100))})    # > 125 bytes: largo de 16 bits
        assert _read_server_frame(s)['x'][-1] == 99
        assert got == [{'type': 'switch', 'id': 0, 'pressed': True}]
        s.close()
    finally:
        server.stop()


def test_no_sirve_archivos_fuera_de_web(tmp_path):
    (tmp_path / 'index.html').write_text('ok')
    server = WebServer(str(tmp_path), port=0, host='127.0.0.1')
    server.start()
    try:
        s = socket.create_connection(('127.0.0.1', server.port), timeout=3)
        s.sendall(b'GET /../../etc/passwd HTTP/1.1\r\nHost: x\r\n\r\n')
        assert b'404' in s.recv(200).split(b'\r\n')[0]
    finally:
        server.stop()


def test_cuadro_largo():
    f = encode_frame('a' * 70000)
    assert f[1] == 127 and struct.unpack('!Q', f[2:10])[0] == 70000


def test_comando_de_simulacion():
    cmd = build_command({'entorno': 'sim', 'interaccion': 'J1', 'modo': 'rehabilitacion', 'asistencia': 'alta',
                         'etapa': '1', 'mando': 'teclado', 'visor': False})
    assert cmd[:4] == ['ros2', 'launch', 'muralistas_bringup', 'sim_mural.launch.py']
    assert {'ui:=false', 'viewer:=false', 'interaccion:=J1', 'etapa:=1', 'mando:=teclado'} <= set(cmd)


def test_comando_del_robot_es_solo_la_parte_de_la_laptop():
    cmd = build_command({'entorno': 'robot', 'interaccion': 'S', 'modo': 'figuras', 'nivel': 3})
    assert 'real_mural.launch.py' in cmd and 'parte:=laptop' in cmd and 'nivel:=3' in cmd


@pytest.mark.parametrize('cfg', [
    {'entorno': 'marte'},
    {'interaccion': 'J9'},
    {'interaccion': 'J1', 'modo': 'figuras'},
    {'modo': 'libre; rm -rf /'},
    {'nivel': 7},
    {'perfil': '/no/existe.yaml'},
])
def test_comando_rechaza_valores_raros(cfg):
    with pytest.raises(ValueError):
        build_command(cfg)


def test_perfil_de_ejemplo():
    p = read_profile(PROFILE)
    assert p['usuario'] == 'nino_01' and p['interaccion'] == 'S' and p['nivel'] == 3
    assert [x['name'] for x in list_profiles([os.path.dirname(PROFILE)])] == ['nino_ejemplo']


def test_decimar_junta_vertices_y_quita_caras_degeneradas():
    rng = np.random.default_rng(0)
    verts = rng.uniform(0, 0.1, (2000, 3))
    faces = rng.integers(0, 2000, (3000, 3))
    v, f = decimate(verts, faces, cell=0.02)
    assert len(v) <= 125 and f.max() < len(v)
    assert np.all((f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2]))


def test_detener_mata_tambien_a_los_nodos_que_no_se_dejan(tmp_path, monkeypatch):
    # Un "launch" que deja un hijo que ignora Ctrl+C y SIGTERM, como el control colgado del 30-nov
    import subprocess
    import sys
    import time
    from muralistas_web import sessions
    script = tmp_path / 'launch.py'
    script.write_text(
        'import signal, subprocess, sys, time\n'
        'subprocess.Popen([sys.executable, "-c", "import signal, time\\n'
        'signal.signal(signal.SIGINT, signal.SIG_IGN)\\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\\n'
        'time.sleep(60)"])\n'
        'time.sleep(60)\n')
    monkeypatch.setattr(sessions, 'build_command', lambda cfg: [sys.executable, str(script)])
    s = sessions.Session()
    s.start({})
    time.sleep(1.0)
    pgid = s.proc.pid
    assert sessions._group_alive(pgid)
    t0 = time.monotonic()
    s.stop(timeout=1.0)
    assert not sessions._group_alive(pgid) and time.monotonic() - t0 < 10
