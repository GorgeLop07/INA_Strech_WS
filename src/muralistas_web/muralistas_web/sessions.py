"""Perfiles y sesiones: lo que la página usa para arrancar y detener una prueba.

La estación lanza la parte de la laptop (`real_mural.launch.py parte:=laptop`) o la simulación
completa (`sim_mural.launch.py`), siempre con ui:=false porque la pantalla ahora es la página. La
parte del robot (driver, cámara, `parte:=robot`) se sigue lanzando en sus terminales: arrancar
motores desde un botón de una página es más fácil de hacer por error.
"""

import glob
import os
import signal
import subprocess
import threading
import time
from collections import deque

import yaml

INTERACTIONS = ('S', 'J1', 'J2', 'J3')
MODES = ('figuras', 'libre', 'rehabilitacion')
LEVELS = ('alta', 'media', 'baja')
MANDOS = ('teclado', 'pro_controller')
ENVIRONMENTS = ('sim', 'robot')


def read_profile(path):
    """Resumen de un perfil (YAML de parámetros, como config/perfiles/nino_ejemplo.yaml)."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    perfil = data.get('perfil', {}).get('ros__parameters', {})
    menu = data.get('scanning_menu', {}).get('ros__parameters', {})
    ghost = data.get('fantasma', {}).get('ros__parameters', {})
    user = (menu.get('user_id') or ghost.get('user_id')
            or data.get('decision_logger', {}).get('ros__parameters', {}).get('user_id') or '')
    return {
        'path': path,
        'name': os.path.splitext(os.path.basename(path))[0],
        'usuario': user,
        'interaccion': perfil.get('interaccion', 'S'),
        'modo': perfil.get('modo', 'figuras'),
        'asistencia': perfil.get('asistencia', 'media'),
        'nivel': menu.get('level', 3),
        'etapa': menu.get('rehab', {}).get('stage', ghost.get('rehab', {}).get('etapa', 0)),
    }


def list_profiles(dirs):
    """Perfiles de config/perfiles y los que deja la calibración en datos/ (perfil_*.yaml)."""
    out = []
    for d in dirs:
        pattern = '*.yaml' if os.path.basename(d.rstrip('/')) == 'perfiles' else 'perfil_*.yaml'
        for path in sorted(glob.glob(os.path.join(d, pattern))):
            try:
                out.append(read_profile(path))
            except (OSError, yaml.YAMLError, AttributeError):
                continue
    return out


def build_command(cfg):
    """Comando de ros2 launch para una sesión. cfg viene de la página: se valida todo."""
    env = cfg.get('entorno', 'sim')
    if env not in ENVIRONMENTS:
        raise ValueError(f'entorno debe ser sim o robot, no {env!r}')
    args = ['ui:=false', 'rviz:=false']
    if env == 'sim':
        launch = 'sim_mural.launch.py'
        args.append(f"viewer:={'true' if cfg.get('visor') else 'false'}")
    else:
        launch = 'real_mural.launch.py'
        args.append('parte:=laptop')
    perfil = cfg.get('perfil') or ''
    if perfil:
        if not (perfil.endswith('.yaml') and os.path.isfile(perfil)):
            raise ValueError(f'No encuentro el perfil {perfil}')
        args.append(f'perfil:={perfil}')
    checks = {'interaccion': INTERACTIONS, 'modo': MODES, 'asistencia': LEVELS, 'mando': MANDOS}
    for key, allowed in checks.items():
        value = cfg.get(key)
        if value in (None, ''):
            continue
        if value not in allowed:
            raise ValueError(f'{key} debe ser uno de {allowed}, no {value!r}')
        args.append(f'{key}:={value}')
    if cfg.get('interaccion') != 'S' and cfg.get('modo') == 'figuras':
        raise ValueError('El modo figuras es solo para la interacción S')
    for key, lo, hi in (('nivel', 1, 4), ('etapa', 0, 3)):
        value = cfg.get(key)
        if value in (None, ''):
            continue
        value = int(value)
        if not lo <= value <= hi:
            raise ValueError(f'{key} debe estar entre {lo} y {hi}')
        args.append(f'{key}:={value}')
    return ['ros2', 'launch', 'muralistas_bringup', launch] + args


class Session:
    """Un ros2 launch corriendo, con su salida guardada para la página."""

    def __init__(self, on_line=None, on_change=None, keep=400):
        self.on_line = on_line or (lambda line: None)
        self.on_change = on_change or (lambda status: None)
        self.lines = deque(maxlen=keep)
        self.proc = None
        self.cfg = None
        self.command = None
        self.started = None
        self.exit_code = None
        self._lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def status(self):
        return {'running': self.running(), 'cfg': self.cfg, 'command': ' '.join(self.command or []),
                'started': self.started, 'exit_code': self.exit_code}

    def start(self, cfg):
        with self._lock:
            if self.running():
                raise RuntimeError('Ya hay una sesión corriendo: detenla primero')
            command = build_command(cfg)
            self.lines.clear()
            self.cfg, self.command, self.exit_code = cfg, command, None
            self.started = time.time()
            # Grupo de procesos propio: al detener, el Ctrl+C le llega a ros2 launch y a sus nodos
            self.proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                         bufsize=1, start_new_session=True)
        self._emit(f'$ {" ".join(command)}')
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        self.on_change(self.status())

    def _read(self, proc):
        for line in proc.stdout:
            self._emit(line.rstrip())
        proc.wait()
        self.exit_code = proc.returncode
        self._emit(f'(terminó con código {proc.returncode})')
        self.on_change(self.status())

    def _emit(self, line):
        self.lines.append(line)
        self.on_line(line)

    def stop(self, timeout=10.0):
        """Ctrl+C a todo el grupo (como en la terminal); si no basta, SIGTERM y al final SIGKILL.

        Espera al grupo completo, no solo a ros2 launch: un nodo colgado al cerrar quedaba huérfano
        y seguía publicando en la siguiente sesión (30-nov)."""
        proc = self.proc
        if proc is None:
            return
        pgid = proc.pid
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            if not _group_alive(pgid):
                break
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + wait
            while _group_alive(pgid) and time.monotonic() < deadline:
                time.sleep(0.1)
        try:
            proc.wait(1.0)
        except subprocess.TimeoutExpired:
            pass


def _group_alive(pgid):
    """Queda algún proceso del grupo (sin contar los que ya terminaron y esperan su wait)."""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    for stat in glob.glob('/proc/[0-9]*/stat'):
        try:
            with open(stat) as f:
                fields = f.read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        if int(fields[2]) == pgid and fields[0] != 'Z':
            return True
    return False
