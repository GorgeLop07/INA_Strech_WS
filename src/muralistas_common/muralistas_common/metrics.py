"""Métricas de motricidad y calificación de intentos (sin ROS, para poder probarlas).

Suavidad, sobre la deflexión cruda del joystick (la mano del niño, no el cursor ni el robot):
  - MSJ: promedio del jerk al cuadrado. Crece con el tamaño (al cuadrado) y baja con la duración
    (a la sexta): un niño lento o que se mueve poco parece "más suave". Solo como suplementaria y
    entre intentos del mismo tamaño; sus unidades (deflexión²/s⁶) no se comparan con otros trabajos.
  - LDLJ: jerk adimensional en logaritmo, versión de velocidad (Balasubramanian et al. 2015). No
    depende de la duración ni del tamaño de UN movimiento. Más cerca de cero = más suave; un
    movimiento de mínimo jerk da unos -5.3.
  - SPARC: longitud de arco del espectro de la velocidad (Balasubramanian et al. 2015). Menos
    sensible al ruido; un movimiento de mínimo jerk da unos -1.4.
Antes de derivar se filtra con un Butterworth de 2.º orden ida y vuelta (sin desfase).

Las tres están definidas para un movimiento: de quieto a quieto. Calcularlas sobre un intento
entero (pausas, sostener el joystick, varios movimientos) las hunde: con el intento completo el
LDLJ tenía r = -0.99 con el logaritmo de la duración (25 intentos, 21-nov). Por eso
movement_smoothness() parte la señal en movimientos por la VELOCIDAD de la deflexión (empujar y
soltar son movimientos distintos; mantenerlo quieto en un lado no es movimiento) y da la mediana.

Calificación: error medio y cobertura del trazo del niño (el cursor, antes de que el robot pinte)
contra la plantilla, error de paro (switch), estrellas y la regla de progresión (5 de los últimos 8).
"""

import math
from dataclasses import dataclass, field

import numpy as np

from .templates import nearest_on_polyline, resample

LEVELS = ['alta', 'media', 'baja']   # asistencia, de más a menos


# --- Señal ---------------------------------------------------------------------
def lowpass(x, fs, fc=8.0, order=2):
    """Butterworth ida y vuelta por columna. Si la señal es muy corta, la regresa igual."""
    from scipy.signal import butter, filtfilt
    x = np.asarray(x, dtype=float)
    if fc >= fs / 2.0:
        return x
    b, a = butter(order, fc / (fs / 2.0))
    if x.shape[0] <= 3 * max(len(a), len(b)):
        return x
    return filtfilt(b, a, x, axis=0)


def _derivatives(pos, fs, fc):
    pos = np.asarray(pos, dtype=float)
    if pos.ndim == 1:
        pos = pos[:, None]
    p = lowpass(pos, fs, fc)
    dt = 1.0 / fs
    v = np.gradient(p, dt, axis=0)
    a = np.gradient(v, dt, axis=0)
    j = np.gradient(a, dt, axis=0)
    return v, a, j


def msj(pos, fs, fc=8.0):
    """Mean squared jerk (unidades de la señal² / s⁶)."""
    if len(pos) < 4:
        return float('nan')
    _, _, j = _derivatives(pos, fs, fc)
    return float(np.mean(np.sum(j * j, axis=1)))


def ldlj(pos, fs, fc=8.0):
    """Log dimensionless jerk (versión de velocidad)."""
    if len(pos) < 4:
        return float('nan')
    v, _, j = _derivatives(pos, fs, fc)
    speed = np.linalg.norm(v, axis=1)
    v_peak = speed.max()
    if v_peak <= 0:
        return float('nan')
    T = (len(pos) - 1) / fs
    integral = np.sum(np.sum(j * j, axis=1)) / fs
    return float(-math.log(T ** 3 / v_peak ** 2 * integral))


def sparc(pos, fs, fc=10.0, amp_th=0.05, padlevel=4, filter_fc=8.0):
    """Spectral arc length (Balasubramanian et al. 2015). Más cerca de cero = más suave."""
    if len(pos) < 4:
        return float('nan')
    v, _, _ = _derivatives(pos, fs, filter_fc)
    speed = np.linalg.norm(v, axis=1)
    nfft = int(2 ** (math.ceil(math.log2(len(speed))) + padlevel))
    f = np.arange(0, fs, fs / nfft)
    Mf = np.abs(np.fft.fft(speed, nfft))
    if Mf.max() <= 0:
        return float('nan')
    Mf = Mf / Mf.max()
    sel = f <= fc
    f, Mf = f[sel], Mf[sel]
    above = np.nonzero(Mf >= amp_th)[0]
    f, Mf = f[above[0]:above[-1] + 1], Mf[above[0]:above[-1] + 1]
    df = np.diff(f) / (f[-1] - f[0]) if f[-1] > f[0] else np.diff(f)
    return float(-np.sum(np.sqrt(df ** 2 + np.diff(Mf) ** 2)))


def segment_by_radius(xy, radius, min_samples=10):
    """Movimientos de un joystick: desde que sale de la zona `radius` hasta que regresa.

    Devuelve [(i0, i1), ...] con i1 exclusivo.
    """
    r = np.linalg.norm(np.asarray(xy, dtype=float), axis=1)
    out, start = [], None
    for i, ri in enumerate(r):
        if ri > radius and start is None:
            start = i
        elif ri <= radius and start is not None:
            if i - start >= min_samples:
                out.append((start, i))
            start = None
    if start is not None and len(r) - start >= min_samples:
        out.append((start, len(r)))
    return out


def smoothness(xy, fs):
    """Las tres métricas de un movimiento."""
    return {'ldlj': ldlj(xy, fs), 'sparc': sparc(xy, fs), 'msj': msj(xy, fs)}


def speed_segments(xy, fs, v_min=0.1, frac=0.05, gap=0.1, min_duration=0.15, fc=8.0, edge=0.02):
    """Movimientos de la deflexión: tramos donde su velocidad pasa de max(v_min, frac·pico).

    Unidades: deflexión/s (v_min = 0.1 detecta mover el joystick 0.2 en 2 s). Junta tramos separados
    por menos de `gap` s y quita los más cortos que `min_duration` s. Devuelve [(i0, i1), ...] con i1
    exclusivo.
    """
    xy = np.asarray(xy, dtype=float)
    if len(xy) < 4:
        return []
    v, _, _ = _derivatives(xy, fs, fc)
    speed = np.linalg.norm(v, axis=1)
    on = speed > max(v_min, frac * float(speed.max()))
    segs, start = [], None
    for i, s in enumerate(on):
        if s and start is None:
            start = i
        elif not s and start is not None:
            segs.append([start, i])
            start = None
    if start is not None:
        segs.append([start, len(on)])
    merged = []
    for a, b in segs:
        if merged and (a - merged[-1][1]) / fs < gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    # El umbral corta las orillas, donde la velocidad apenas sube: se extiende cada movimiento hacia
    # afuera mientras la velocidad siga bajando y pase de `edge` de su pico, sin pisar al vecino. Si no,
    # un movimiento chico y lento sale "más suave" de lo que es; sin el límite se comería lo quieto.
    out = []
    for n, (a, b) in enumerate(merged):
        lo = out[-1][1] if out else 0
        hi = merged[n + 1][0] if n + 1 < len(merged) else len(speed)
        floor = edge * float(speed[a:b].max())
        while a > lo and floor < speed[a - 1] < speed[a]:
            a -= 1
        while b < hi and floor < speed[b] < speed[b - 1]:
            b += 1
        out.append((a, b))
    return [(a, b) for a, b in out if (b - a) / fs >= min_duration]


def movement_smoothness(xy, fs, pad=0.05):
    """Suavidad de una señal con varios movimientos: la mediana de cada métrica sobre sus movimientos.

    A cada movimiento se le deja `pad` s de cada lado, para que la velocidad empiece y acabe cerca
    de cero. Devuelve las medianas, cuántos movimientos hubo y los valores de cada uno.
    """
    segs = speed_segments(xy, fs)
    xy = np.asarray(xy, dtype=float)
    k = int(round(pad * fs))
    moves = [smoothness(xy[max(0, a - k):min(len(xy), b + k)], fs) for a, b in segs]

    def med(key):
        vals = [m[key] for m in moves if not math.isnan(m[key])]
        return float(np.median(vals)) if vals else float('nan')

    return {'ldlj': med('ldlj'), 'sparc': med('sparc'), 'msj': med('msj'), 'movimientos': len(moves),
            'por_movimiento': [{k2: (None if math.isnan(v) else round(v, 3)) for k2, v in m.items()} for m in moves]}


def is_keyboard(xy, tol=1e-6):
    """La deflexión es de teclado (todo o nada: solo -1, 0 y 1 por eje). Su suavidad no dice nada."""
    xy = np.asarray(xy, dtype=float)
    if len(xy) == 0:
        return False
    return bool(np.all(np.min(np.abs(xy[..., None] - np.array([-1.0, 0.0, 1.0])), axis=-1) < tol))


def coverage_tolerance(size=0.30):
    """Distancia a la que un punto de la plantilla cuenta como cubierto: 3 cm por cada 30 cm.

    Igual al límite de ★ (y del error de paro en S): un trazo parejo a 2 cm de la plantilla cubre
    todo y saca ★★, en vez de caer a 0% de cobertura y 0 estrellas por pasar de 1.5 cm (21-nov).
    """
    return 0.03 * size / 0.30


# --- Calificación ----------------------------------------------------------------
def trace_metrics(path, template, tol=0.03, step=0.005):
    """Error medio (m) del trazo a la plantilla y cobertura (fracción de la plantilla a menos de tol).

    tol: usar coverage_tolerance(tamaño de la plantilla)."""
    if len(path) < 2:
        return float('nan'), 0.0
    path_rs = resample(list(path), step)
    err = float(np.mean([nearest_on_polyline(p, template)[1] for p in path_rs]))
    tmpl_rs = resample(list(template), step)
    covered = sum(1 for q in tmpl_rs if nearest_on_polyline(q, path_rs)[1] <= tol)
    return err, covered / len(tmpl_rs)


def trace_stars(mean_error, coverage, size=0.30):
    """★ cobertura ≥ 80% (a coverage_tolerance: 3 cm); ★★ además error ≤ 2 cm; ★★★ error ≤ 1 cm.

    Todo escalado al tamaño de la plantilla, base 30 cm."""
    s = size / 0.30
    if coverage < 0.8 or math.isnan(mean_error):
        return 0
    if mean_error <= 0.01 * s:
        return 3
    if mean_error <= 0.02 * s:
        return 2
    return 1


def stop_stars(mean_abs_error, size=0.30):
    """Modo S: ★ error de paro ≤ 3 cm, ★★ ≤ 2 cm, ★★★ ≤ 1 cm (escalado al tamaño)."""
    s = size / 0.30
    for stars, limit in ((3, 0.01), (2, 0.02), (1, 0.03)):
        if mean_abs_error <= limit * s:
            return stars
    return 0


@dataclass
class Progression:
    """Regla de progresión: 8 intentos por decisión, se avanza con 5 de 8 en ★★ o más.

    Avanzar = bajar la asistencia (alta -> media -> baja); ya en baja, pasar a la siguiente etapa
    con asistencia alta. Si 3 intentos seguidos tienen cobertura menor a 50%, se sube la asistencia.
    """
    stage: int = 0
    level: str = 'media'
    last_stage: int = 3
    window: int = 8
    needed: int = 5
    history: list = field(default_factory=list)
    misses: int = 0

    def update(self, stars, coverage=1.0):
        """Registra un intento. Devuelve el cambio ('baja_asistencia', 'sube_etapa', 'sube_asistencia',
        'completo') o None."""
        self.history.append(stars)
        self.misses = self.misses + 1 if coverage < 0.5 else 0
        if self.misses >= 3:
            self.misses = 0
            self.history.clear()
            i = LEVELS.index(self.level)
            if i > 0:
                self.level = LEVELS[i - 1]
                return 'sube_asistencia'
            return None
        recent = self.history[-self.window:]
        if len(recent) < self.window or sum(1 for s in recent if s >= 2) < self.needed:
            return None
        self.history.clear()
        i = LEVELS.index(self.level)
        if i < len(LEVELS) - 1:
            self.level = LEVELS[i + 1]
            return 'baja_asistencia'
        if self.stage < self.last_stage:
            self.stage += 1
            self.level = LEVELS[0]
            return 'sube_etapa'
        return 'completo'
