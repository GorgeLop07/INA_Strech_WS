"""Estación: la página de Pequeños muralistas (vista operador y vista niño) y su puente con ROS.

  ros2 launch muralistas_bringup estacion.launch.py        # y abrir http://localhost:8080

Corre en la laptop. Sirve la página y por un WebSocket le manda, en vivo:
  - el robot en 3D: la pose de cada pieza (MuJoCo con /joint_states) y dónde está la base respecto
    al pizarrón (TF board -> base_link),
  - lo que pinta (la punta mientras el marcador está apoyado), el estado del control y del pizarrón,
  - la interacción: /hri/scan_state (modo S) y /hri/ghost_state (joystick), intentos y decisiones,
  - la sesión que arrancó la página (ros2 launch) y su salida.
Y recibe de la página: el switch (espacio, clic o toque), el segundo switch, "elige el adulto",
PARO / reanudar, el teclado como mando (/joy) y arrancar o detener la sesión.

Reemplaza a las pantallas de Tk: las sesiones que arranca van con ui:=false.
"""

import json
import math
import os
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

from muralistas_common.colors import PALETTE, hex_color
from muralistas_common.geometry import make_transform, quat_to_matrix
from muralistas_common.layout import MuralLayout
from muralistas_common.shapes import FREE_DIRECTIONS, SHAPES
from muralistas_hri.keyboard_joy import KEYS_AXES, KEYS_BUTTONS, declare_mapping
from muralistas_interfaces.msg import Attempt, Board, Decision, GhostState, ScanState, SwitchEvent

from .robot_model import RobotModel, default_xml
from .sessions import Session, list_profiles
from .ws_server import WebServer


def _pts(points):
    return [[round(p.x, 4), round(p.y, 4)] for p in points]


def _stamp(t):
    return t.sec + t.nanosec * 1e-9


class EstacionNode(Node):
    def __init__(self):
        super().__init__('estacion')
        p = self.declare_parameter
        self.layout = MuralLayout.from_dict({k: p(f'mural.{k}', v).value for k, v in MuralLayout().__dict__.items()})
        self.board_frame = p('board_frame', 'board').value
        self.base_frame = p('base_frame', 'base_link').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.rate = p('rate', 20.0).value
        self.ink_step = p('ink_step', 0.002).value          # m entre puntos de tinta guardados
        self.mapping = declare_mapping(self)                 # mismo mapeo de /joy que el mando real
        ws = os.environ.get('INA_STRECH_WS', os.getcwd())
        share = self._share()
        self.profile_dirs = [d for d in p('perfiles', [os.path.join(share, 'config', 'perfiles'),
                                                      os.path.join(ws, 'datos')]).value if d]

        # --- Estado que se le manda a la página ---
        self.joints = {}
        self.status = ''
        self.pen = False
        self.tip = None
        self.board = None
        self.scan = None
        self.ghost = None
        self.ink = []                       # trazos: listas de [u, v]
        self.attempts = []
        self.decisions = []
        self.stopped = False
        self.keys = set()
        self.keyjoy = False
        self._keys_time = 0.0
        self._lock = threading.Lock()
        self._log_buffer = []
        self._last_joint_t = 0.0

        # --- Modelo 3D del robot ---
        self.robot = None
        xml = p('model_xml', '').value or default_xml()
        try:
            self.robot = RobotModel(xml, cell=p('mesh_cell', 0.0015).value)
            self.get_logger().info(f'Modelo 3D del Stretch: {len(self.robot.geoms)} piezas, '
                                   f'{self.robot.meta["triangles"]} triángulos ({xml})')
        except Exception as exc:                              # sin mujoco o sin el submódulo
            self.get_logger().warn(f'Sin modelo 3D del robot ({exc}): la vista 3D muestra solo el pizarrón')

        # --- ROS ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20)
        self.create_subscription(String, '/control/status', self._on_status, latched)
        self.create_subscription(Bool, '/control/pen_down', self._on_pen, latched)
        self.create_subscription(PointStamped, '/control/tip_board', self._on_tip, 20)
        self.create_subscription(Board, '/perception/board', self._on_board, latched)
        self.create_subscription(ScanState, '/hri/scan_state', self._on_scan, latched)
        self.create_subscription(GhostState, '/hri/ghost_state', self._on_ghost, latched)
        self.create_subscription(Attempt, '/hri/attempt', self._on_attempt, 10)
        self.create_subscription(Decision, '/hri/decision', self._on_decision, 20)
        self.create_subscription(Bool, '/muralistas/stop', lambda m: setattr(self, 'stopped', m.data), 10)
        self.pub_switch = self.create_publisher(SwitchEvent, '/hri/switch_raw', 10)
        self.pub_adult = self.create_publisher(Empty, '/hri/adult_select', 10)
        self.pub_stop = self.create_publisher(Bool, '/muralistas/stop', 10)
        self.pub_joy = self.create_publisher(Joy, '/joy', 10)

        # --- Sesión y servidor ---
        self.session = Session(on_line=self._on_log_line, on_change=self._on_session_change)
        routes = {f'/aruco/{i}.png': (lambda i=i: (self._aruco_png(i), 'image/png'))
                  for i in self.layout.marker_positions()}
        if self.robot is not None:
            routes['/robot/meta.json'] = lambda: (self.robot.meta_json(), 'application/json')
            routes['/robot/meshes.bin'] = lambda: (self.robot.binary, 'application/octet-stream')
        web_dir = p('web_dir', '').value or os.path.join(self._share('muralistas_web'), 'web')
        self.server = WebServer(web_dir, port=p('port', 8080).value, on_message=self._on_message,
                                on_connect=self._on_connect, routes=routes)
        self.server.start()
        self.create_timer(1.0 / self.rate, self._send_frame)
        self.create_timer(0.02, self._publish_joy)
        self.create_timer(0.3, self._flush_log)
        self.get_logger().info(f'Estación lista: http://localhost:{self.server.port}  (vista operador y niño)')

    @staticmethod
    def _share(package='muralistas_bringup'):
        try:
            from ament_index_python.packages import get_package_share_directory
            return get_package_share_directory(package)
        except Exception:
            return ''

    # --- De ROS a la página ---------------------------------------------------
    def _on_joints(self, msg):
        # Si el tiempo brinca hacia atrás (se reinició la simulación: su reloj vuelve a 0), la TF
        # guardada de la sesión anterior tiene tiempos más grandes y "la más reciente" sería esa:
        # el robot se dibujaba donde estaba antes y la punta del control nuevo quedaba lejos.
        t = _stamp(msg.header.stamp)
        if t + 1.0 < self._last_joint_t:
            self._reset_robot_state('el tiempo de /joint_states volvió atrás (¿se reinició la simulación?)')
        self._last_joint_t = t
        with self._lock:
            for n, q in zip(msg.name, msg.position):
                self.joints[n] = q

    def _reset_robot_state(self, reason):
        self.get_logger().info(f'Limpio la TF y el estado del robot: {reason}')
        self.tf_buffer.clear()
        with self._lock:
            self.joints = {}
        self.tip = None
        self.board = None

    def _on_status(self, msg):
        self.status = msg.data
        self.server.broadcast({'type': 'status', 'status': msg.data})

    def _on_pen(self, msg):
        self.pen = msg.data
        if msg.data:
            with self._lock:
                self.ink.append([])            # cada vez que se apoya empieza un trazo

    def _on_tip(self, msg):
        u, v, w = msg.point.x, msg.point.y, msg.point.z
        self.tip = [round(u, 4), round(v, 4), round(w, 4)]
        if not self.pen:
            return
        with self._lock:
            if not self.ink:
                self.ink.append([])
            stroke = self.ink[-1]
            if stroke and math.dist(stroke[-1], (u, v)) < self.ink_step:
                return
            stroke.append([round(u, 4), round(v, 4)])
            i = len(self.ink) - 1
        self.server.broadcast({'type': 'ink', 'i': i, 'p': [round(u, 4), round(v, 4)]})

    def _on_board(self, msg):
        self.board = {'markers': msg.markers_used, 'fresh': msg.fresh_markers, 'rms_mm': round(msg.rms_error * 1000, 1),
                      'corr_mm': round(msg.correction_mm, 1), 'corr_deg': round(msg.correction_deg, 2)}

    def _on_scan(self, m):
        self.scan = {'mode': m.mode, 'level': m.level, 'stage': m.stage, 'prompt': m.prompt, 'options': list(m.options),
                     'labels': list(m.labels), 'highlighted': m.highlighted, 'busy': m.busy,
                     'summary': m.selection_summary, 'hint': m.target_hint, 't': time.time()}
        self.server.broadcast({'type': 'scan', 'scan': self.scan})

    def _on_ghost(self, m):
        self.ghost = {'interaction': m.interaction, 'mode': m.mode, 'stage': m.stage, 'prompt': m.prompt,
                      'menu': m.menu_highlight, 'pen_down': m.pen_down, 'cursor': [round(m.cursor.x, 4),
                                                                                    round(m.cursor.y, 4)],
                      'ghost': _pts(m.ghost), 'template': _pts(m.template_points), 'dwell': round(m.dwell_progress, 2),
                      'stars': m.stars, 'score': m.score_text, 'level': m.level_text, 't': time.time()}
        self.server.broadcast({'type': 'ghost', 'ghost': self.ghost})

    def _on_attempt(self, m):
        a = {'t': _stamp(m.stamp), 'interaction': m.interaction, 'stage': m.stage, 'template': m.template_name,
             'assistance': m.assistance, 'stars': m.stars, 'error_cm': round(m.mean_error * 100, 2),
             'coverage': round(m.coverage * 100), 'duration': round(m.duration, 1),
             'ldlj': None if math.isnan(m.ldlj) else round(m.ldlj, 2),
             'sparc': None if math.isnan(m.sparc) else round(m.sparc, 2), 'progression': m.progression}
        self.attempts = (self.attempts + [a])[-30:]
        self.server.broadcast({'type': 'attempt', 'attempt': a})

    def _on_decision(self, m):
        d = {'t': _stamp(m.stamp), 'stage': m.stage, 'choice': m.choice, 'source': m.source,
             'rt': round(m.response_time, 2), 'cycles': m.scan_cycles}
        self.decisions = (self.decisions + [d])[-40:]
        self.server.broadcast({'type': 'decision', 'decision': d})

    def _robot_transform(self):
        """(marco, matriz 4x4 en lista) de base_link en el pizarrón, o en odom si aún no hay pizarrón."""
        for frame in (self.board_frame, self.odom_frame):
            try:
                t = self.tf_buffer.lookup_transform(frame, self.base_frame, Time(), Duration(seconds=0.05))
            except Exception:
                continue
            tr, q = t.transform.translation, t.transform.rotation
            T = make_transform(quat_to_matrix((q.x, q.y, q.z, q.w)), [tr.x, tr.y, tr.z])
            return frame, np.round(T, 4).reshape(-1).tolist()
        return None, None

    def _send_frame(self):
        if not self.server.has_clients():
            return
        frame, T = self._robot_transform()
        msg = {'type': 'frame', 'status': self.status, 'pen': self.pen, 'tip': self.tip, 'board': self.board,
               'stopped': self.stopped, 'frame': frame, 'T': T}
        self.server.broadcast(msg, view='nino')
        if self.robot is not None:
            with self._lock:
                joints = dict(self.joints)
            msg['poses'] = self.robot.poses(joints)          # sin /joint_states: el robot en reposo
            msg['live'] = bool(joints)
            msg['joints'] = {k: round(v, 3) for k, v in joints.items()
                             if k in ('joint_lift', 'wrist_extension', 'joint_head_pan', 'joint_head_tilt',
                                      'joint_wrist_yaw', 'joint_wrist_pitch')}
        self.server.broadcast(msg, view='operador')

    def _hello(self):
        L = self.layout
        cells = [[list(L.cell_rect(r, c)) for c in range(L.cols)] for r in range(L.rows)]
        with self._lock:
            ink = [list(s) for s in self.ink]
        return {
            'type': 'hello',
            'layout': {'width': L.width, 'height': L.height, 'bottom': L.bottom_height, 'margin': L.margin,
                       'marker_size': L.marker_size, 'markers': {str(k): v for k, v in L.marker_positions().items()},
                       'work': list(L.work_rect()), 'rows': L.rows, 'cols': L.cols, 'cells': cells},
            'shapes': {k: v for k, v in SHAPES.items()}, 'directions': FREE_DIRECTIONS,
            'palette': {k: hex_color(k) for k in PALETTE}, 'robot': self.robot is not None,
            'profiles': list_profiles(self.profile_dirs), 'session': self.session.status(),
            'log': list(self.session.lines)[-200:], 'ink': ink, 'attempts': self.attempts,
            'decisions': self.decisions, 'scan': self.scan, 'ghost': self.ghost, 'status': self.status,
            'keyjoy': self.keyjoy,
        }

    def _on_connect(self, client):
        client.send(_json(self._hello()))

    def _on_log_line(self, line):
        with self._lock:
            self._log_buffer.append(line)

    def _flush_log(self):
        with self._lock:
            lines, self._log_buffer = self._log_buffer, []
        if lines:
            self.server.broadcast({'type': 'log', 'lines': lines}, view='operador')

    def _on_session_change(self, status):
        cfg = status.get('cfg') or {}
        if status['running']:
            self.keyjoy = cfg.get('mando') == 'teclado'
        self.server.broadcast({'type': 'session', 'session': status, 'keyjoy': self.keyjoy})

    # --- De la página a ROS ---------------------------------------------------
    def _on_message(self, client, m):
        kind = m.get('type')
        if kind == 'view':
            client.view = 'nino' if m.get('view') == 'nino' else 'operador'
        elif kind == 'switch':
            ev = SwitchEvent()
            ev.stamp = self.get_clock().now().to_msg()
            ev.switch_id = 1 if m.get('id') == 1 else 0
            ev.pressed = bool(m.get('pressed'))
            ev.hold_duration = float(m.get('hold', 0.0))
            self.pub_switch.publish(ev)
        elif kind == 'adult':
            self.pub_adult.publish(Empty())
        elif kind == 'stop':
            self.pub_stop.publish(Bool(data=bool(m.get('on', True))))
        elif kind == 'keys':
            self.keys = {k for k in m.get('down', []) if k in KEYS_AXES or k in KEYS_BUTTONS}
            self._keys_time = time.monotonic()
        elif kind == 'keyjoy':
            self.keyjoy = bool(m.get('enabled'))
            self.server.broadcast({'type': 'keyjoy', 'keyjoy': self.keyjoy})
        elif kind == 'ink_clear':
            with self._lock:
                self.ink = []
            self.server.broadcast({'type': 'ink_clear'})
        elif kind == 'profiles':
            client.send(_json({'type': 'profiles', 'profiles': list_profiles(self.profile_dirs)}))
        elif kind == 'session_start':
            try:
                self.session.start(m.get('cfg') or {})
                self._reset_robot_state('sesión nueva')
                self._last_joint_t = 0.0
            except (ValueError, RuntimeError, OSError) as exc:
                client.send(_json({'type': 'error', 'text': str(exc)}))
        elif kind == 'session_stop':
            threading.Thread(target=self.session.stop, daemon=True).start()

    def _publish_joy(self):
        """El teclado de la página como mando (mismo mapeo que KeyboardJoy de la pantalla de Tk)."""
        if not self.keyjoy:
            return
        keys = self.keys if time.monotonic() - self._keys_time < 1.0 else set()   # página cerrada: suelta
        x = float(sum(KEYS_AXES[k][0] for k in keys if k in KEYS_AXES))
        y = float(sum(KEYS_AXES[k][1] for k in keys if k in KEYS_AXES))
        m = self.mapping
        axes, buttons = [0.0] * 6, [0] * 14
        axes[m['x']] = -x if m['x_inv'] else x
        axes[m['y']] = -y if m['y_inv'] else y
        for key, name in KEYS_BUTTONS.items():
            if key in keys:
                buttons[m[name]] = 1
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes, msg.buttons = axes, buttons
        self.pub_joy.publish(msg)

    def _aruco_png(self, marker_id):
        img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), marker_id, 240)
        return cv2.imencode('.png', img)[1].tobytes()

    def shutdown(self):
        self.session.stop()
        self.server.stop()


def _json(message):
    return json.dumps(message, separators=(',', ':'))


def main():
    rclpy.init()
    node = EstacionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
