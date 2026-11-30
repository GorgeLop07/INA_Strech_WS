import math

import numpy as np

from muralistas_common.head_scan import head_scan_for, marker_columns
from muralistas_common.layout import MuralLayout
from muralistas_common.metrics import (Progression, coverage_tolerance, is_keyboard, ldlj, movement_smoothness, msj,
                                      sparc, speed_segments, stop_stars, trace_metrics, trace_stars)
from muralistas_common.templates import (STAGES, TEMPLATES, direction_name, nearest_on_polyline, resample,
                                         segments, stage_template, template_in_zone)

FS = 100.0


def _min_jerk(T=1.0, A=0.5):
    t = np.arange(0, T + 1e-9, 1 / FS) / T
    s = A * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5)
    return np.c_[s, np.zeros_like(s)]


def test_ldlj_de_minimo_jerk_y_no_depende_de_tamano_ni_duracion():
    a = ldlj(_min_jerk(1.0, 0.5), FS)
    assert -6.0 < a < -4.8                                    # teórico: -ln(204.8) = -5.32
    assert abs(ldlj(_min_jerk(2.0, 0.2), FS) - a) < 0.3
    assert msj(_min_jerk(2.0, 0.2), FS) < msj(_min_jerk(1.0, 0.5), FS)   # el MSJ sí cambia


def test_movimiento_con_submovimientos_es_menos_suave():
    smooth = _min_jerk(1.0, 0.5)
    jerky = smooth.copy()
    jerky[:, 0] += 0.02 * np.sin(2 * np.pi * 4 * np.arange(len(jerky)) / FS)   # 4 Hz encima
    assert ldlj(jerky, FS) < ldlj(smooth, FS)
    assert sparc(jerky, FS) < sparc(smooth, FS)


def test_suavidad_por_movimiento_no_depende_de_pausas_ni_de_sostener():
    # Con el intento entero, 5 s quieto o sostener el joystick hundían el LDLJ (-5.3 -> -12): medía la
    # duración. Por movimiento, cada empujar o soltar se mide de quieto a quieto.
    u = _min_jerk(1.0, 1.0)
    still = lambda n, v: np.tile([v, 0.0], (int(n * FS), 1))          # noqa: E731
    base = movement_smoothness(u, FS)
    padded = movement_smoothness(np.r_[still(5, 0.0), u, still(5, 1.0)], FS)
    there_and_back = movement_smoothness(np.r_[u, still(5, 1.0), u[::-1]], FS)
    assert base['movimientos'] == padded['movimientos'] == 1 and there_and_back['movimientos'] == 2
    for r in (base, padded, there_and_back):
        assert -5.6 < r['ldlj'] < -5.0 and -1.6 < r['sparc'] < -1.3
    assert ldlj(np.r_[still(5, 0.0), u, still(5, 1.0)], FS) < -11      # el intento entero, para comparar


def test_suavidad_por_movimiento_detecta_lento_y_chico_y_castiga_el_temblor():
    slow = _min_jerk(2.0, 0.2)                                            # 0.2 de deflexión en 2 s
    r = movement_smoothness(slow, FS)
    assert r['movimientos'] == 1 and -5.6 < r['ldlj'] < -5.0
    tremor = _min_jerk(1.0, 1.0).copy()
    tremor[:, 0] += 0.03 * np.sin(2 * np.pi * 6 * np.arange(len(tremor)) / FS)
    assert movement_smoothness(tremor, FS)['ldlj'] < r['ldlj'] - 3
    assert speed_segments(np.zeros((300, 2)), FS) == []                   # quieto: ningún movimiento


def test_teclado_se_reconoce():
    keys = np.r_[np.zeros((50, 2)), np.tile([1.0, 0.0], (80, 1)), np.tile([1.0, -1.0], (40, 1))]
    assert is_keyboard(keys) and not is_keyboard(_min_jerk())


def test_cobertura_escalada_sin_escalon():
    # Plantilla de 40 cm: tolerancia 4 cm. Antes (1.5 cm fija) 1.4 cm daba ★★ y 1.6 cm daba 0 estrellas.
    tmpl = [(0.0, 0.0), (0.4, 0.0)]
    tol = coverage_tolerance(0.40)
    assert math.isclose(tol, 0.04)
    stars = []
    for off in (0.005, 0.014, 0.016, 0.025, 0.035, 0.05):
        err, cov = trace_metrics([(x / 100, off) for x in range(41)], tmpl, tol=tol)
        stars.append(trace_stars(err, cov, 0.40))
    assert stars == [3, 2, 2, 2, 1, 0]


def test_layout_seis_marcadores_y_zona_de_trabajo():
    L = MuralLayout()
    pos = L.marker_positions()
    assert set(pos) == {0, 1, 2, 3, 4, 5}
    assert math.isclose(pos[1][0], L.width / 2) and math.isclose(pos[4][0], L.width / 2)   # los del centro
    assert L.marker_names()[1] == 'abajo-centro' and L.marker_names()[5] == 'arriba-izquierda'
    assert set(MuralLayout(markers='esquinas').marker_positions()) == {0, 1, 2, 3}
    u0, v0, u1, v1 = L.work_rect()                                       # pizarrón de 209.5 x 118
    assert math.isclose(u1 - u0, 0.80) and math.isclose(v1 - v0, 0.60)
    assert math.isclose((u0 + u1) / 2, L.width / 2)
    assert math.isclose(L.bottom_height + v0, 0.45) and math.isclose(L.bottom_height + v1, 1.05)   # del piso
    a, b, c, d = L.cell_rect(0, 0)
    assert math.isclose(c - a, 0.20) and math.isclose(d - b, 0.20)       # casillas de 20 cm
    # La zona nunca se sale del margen, aunque el pizarrón esté muy alto
    assert MuralLayout(bottom_height=0.9).work_rect()[1] == MuralLayout().margin
    assert L.work_to_board(*L.board_to_work(0.9, 0.4)) == (0.9, 0.4)
    assert len(MuralLayout(markers='franjas', width=3.0).marker_positions()) == 14   # la simulación vieja


def test_plantillas_de_switch_solo_usan_las_8_direcciones():
    for name in ('linea', 'linea_vertical', 'cuadrado', 'octagono', 'casa'):
        for a, b in segments(TEMPLATES[name]):
            ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 45.0
            assert min(ang, 45.0 - ang) < 1e-6, name
    assert stage_template(2, 0, switch=True) == 'octagono' and stage_template(2, 0) == 'circulo'
    assert [stage_template(0, i) for i in range(2)] == STAGES[0]
    assert direction_name((0, 0), (1, 1)) == 'arriba-derecha'


def test_plantilla_centrada_en_la_zona():
    L = MuralLayout()
    pts = template_in_zone('cuadrado', L)
    us, vs = [p[0] for p in pts], [p[1] for p in pts]
    assert math.isclose(max(us) - min(us), L.template_size) and math.isclose((max(us) + min(us)) / 2, L.width / 2)


def test_resample_y_punto_mas_cercano():
    pts = resample([(0, 0), (1, 0)], 0.1)
    assert len(pts) == 11 and pts[-1] == (1, 0)
    q, d = nearest_on_polyline((0.5, 0.2), [(0, 0), (1, 0)])
    assert q == (0.5, 0.0) and math.isclose(d, 0.2)


def test_calificacion_del_trazo_y_del_paro():
    tmpl = [(0.0, 0.0), (0.3, 0.0)]
    err, cov = trace_metrics([(x / 100, 0.01) for x in range(31)], tmpl)
    assert abs(err - 0.01) < 1e-3 and cov == 1.0
    assert trace_stars(err, cov) in (2, 3)
    err, cov = trace_metrics([(x / 100, 0.0) for x in range(15)], tmpl)        # solo la mitad
    assert cov < 0.6 and trace_stars(err, cov) == 0
    assert stop_stars(0.005) == 3 and stop_stars(0.025) == 1 and stop_stars(0.05) == 0


def test_progresion_5_de_8():
    p = Progression(stage=0, level='alta')
    changes = [p.update(2) for _ in range(8)]
    assert changes[-1] == 'baja_asistencia' and p.level == 'media'
    for s in [2, 2, 0, 2, 0, 2, 0, 2]:
        change = p.update(s)
    assert change == 'baja_asistencia' and p.level == 'baja'
    for _ in range(8):
        change = p.update(3)
    assert change == 'sube_etapa' and p.stage == 1 and p.level == 'alta'
    p.level = 'media'
    for _ in range(3):
        change = p.update(0, coverage=0.3)
    assert change == 'sube_asistencia' and p.level == 'alta'


def _seen(layout, poses, half_fov=(21.0, 34.0), wall=0.75, cam=1.30):
    """IDs que caen dentro de la imagen en alguna pose."""
    seen = set()
    for marker_id, (u, v) in layout.marker_positions().items():
        left = layout.width / 2 - u
        pan = -math.pi / 2 + math.atan2(left, wall)
        tilt = -math.atan2(cam - layout.bottom_height - v, math.hypot(left, wall))
        for p, q in poses:
            if abs(pan - p) < math.radians(half_fov[0]) and abs(tilt - q) < math.radians(half_fov[1]):
                seen.add(marker_id)
    return seen


def test_head_scan_ve_todos_los_marcadores():
    for layout in (MuralLayout(),                                                       # 209.5 x 118
                   MuralLayout(width=2.40),                                             # 240 x 118
                   MuralLayout(width=1.5, height=1.0, margin=0.14, marker_size=0.10),   # el de antes
                   MuralLayout(width=2.0, height=1.5, bottom_height=0.10)):
        poses = head_scan_for(layout)
        assert _seen(layout, poses) == set(layout.marker_positions())
        assert all(-math.pi < p < 0 and -1.5 < q < 0.7 for p, q in poses)              # límites de la cabeza
        assert [p for p, _ in poses] == sorted((p for p, _ in poses), reverse=True)     # izquierda a derecha


def test_columna_de_arucos_evita_la_que_tapa_el_brazo():
    L = MuralLayout(width=2.095, height=1.01, bottom_height=0.1925, marker_size=0.155)
    cols = marker_columns(L, u_head=1.2)                                   # sin trazo: la más cercana
    assert math.isclose(cols[0][0], 1.0475) and np.allclose(cols[0][1], [0.1, 0.91]) and not cols[0][2]
    cols = marker_columns(L, u_head=1.2, target_uv=(1.12, 0.24))           # el sol, junto al ArUco 1
    assert np.allclose([c[0] for c in cols], [1.995, 0.1, 1.0475])         # la tapada, al final
    assert [c[2] for c in cols] == [False, False, True]
