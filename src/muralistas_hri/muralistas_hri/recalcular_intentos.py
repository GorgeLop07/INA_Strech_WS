"""Recalcula las métricas de los intentos con joystick ya guardados en datos/, con las métricas nuevas.

  ros2 run muralistas_hri recalcular_intentos                 # datos/ del workspace
  ros2 run muralistas_hri recalcular_intentos --datos /ruta/a/datos

No toca los archivos originales: escribe datos/recalculo/intentos_recalculados_<fecha>.csv con los
valores de antes y los nuevos lado a lado, y muestra un resumen.

Qué cambió (21-nov):
  - Suavidad (LDLJ, SPARC, MSJ) por movimiento (metrics.movement_smoothness) sobre la deflexión
    cruda de joystick_*.csv a 100 Hz, en la ventana del intento [tiempo - duración, tiempo]. Antes:
    sobre el intento entero, con pausas, y medía sobre todo la duración.
  - Cobertura con tolerancia escalada a la plantilla (metrics.coverage_tolerance) y estrellas con eso.
  - Teclado (todo o nada) marcado: su suavidad queda vacía.

La plantilla se reconstruye con su forma y su tamaño, puesta donde empezó el trazo: en rehabilitación
el cursor arranca en el inicio de la plantilla, y así no importa que la zona de trabajo se haya movido
entre sesiones. Si los relojes del intento y del joystick no coinciden (en simulación el fantasma usa
el reloj simulado), la suavidad queda vacía con la nota "sin señal cruda".
"""

import argparse
import csv
import glob
import json
import math
import os
from datetime import datetime

import numpy as np

from muralistas_common.metrics import (coverage_tolerance, is_keyboard, movement_smoothness, trace_metrics,
                                       trace_stars)
from muralistas_common.templates import TEMPLATES

TEMPLATE_SIDE = 0.40      # m: template_size desde el 15-nov (zona de 80 x 60 cm)
FS = 100.0                # Hz de joystick_*.csv
COLUMNS = ['sesion', 'tiempo', 'interaccion', 'etapa', 'plantilla', 'asistencia', 'entrada', 'duracion_s',
           'error_antes_m', 'error_m', 'cobertura_antes', 'cobertura', 'estrellas_antes', 'estrellas',
           'ldlj_antes', 'ldlj', 'sparc_antes', 'sparc', 'msj_antes', 'msj', 'movimientos', 'nota']


def _num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def template_at(name, start, side=TEMPLATE_SIDE):
    """Plantilla `name` de lado `side`, trasladada para que empiece en `start`."""
    pts = [(x * side, y * side) for x, y in TEMPLATES[name]]
    du, dv = start[0] - pts[0][0], start[1] - pts[0][1]
    return [(u + du, v + dv) for u, v in pts]


def load_joystick(path):
    if not os.path.exists(path):
        return None
    a = np.genfromtxt(path, delimiter=',', skip_header=1, usecols=(0, 1, 2))
    return a.reshape(-1, 3) if a.size else None


def load_traces(path):
    out = []
    if os.path.exists(path):
        with open(path) as f:
            for line in f:
                d = json.loads(line)
                if d.get('tipo') == 'intento':
                    out.append(d)
    return out


def recalc_session(prefix, session):
    """Filas recalculadas de una sesión (archivos datos/*_<usuario>_<sesion>.*)."""
    rows = []
    joy = load_joystick(f'{prefix}joystick_{session}.csv')
    traces = load_traces(f'{prefix}trazos_{session}.jsonl')
    with open(f'{prefix}intentos_{session}.csv') as f:
        attempts = [r for r in csv.DictReader(f) if r['interaccion'] != 'S']
    for r in attempts:
        t1, dur = _num(r['tiempo']), _num(r['duracion_s'])
        trace = min(traces, key=lambda d: abs(d['tiempo'] - t1), default=None)
        notes = []
        out = {'sesion': session, 'tiempo': r['tiempo'], 'interaccion': r['interaccion'], 'etapa': r['etapa'],
               'plantilla': r['plantilla'], 'asistencia': r['asistencia'], 'duracion_s': r['duracion_s'],
               'error_antes_m': r['error_medio_m'], 'cobertura_antes': r['cobertura'],
               'estrellas_antes': r['estrellas'], 'ldlj_antes': r['ldlj'], 'sparc_antes': r['sparc'],
               'msj_antes': r['msj']}
        # Error, cobertura y estrellas con la tolerancia escalada
        if trace is not None and abs(trace['tiempo'] - t1) < 0.5 and trace.get('crudo') and r['plantilla'] in TEMPLATES:
            path = [tuple(p) for p in trace['crudo']]
            tmpl = template_at(r['plantilla'], path[0])
            err, cov = trace_metrics(path, tmpl, tol=coverage_tolerance(TEMPLATE_SIDE))
            out.update(error_m=round(err, 4), cobertura=round(cov, 3), estrellas=trace_stars(err, cov, TEMPLATE_SIDE))
        else:
            notes.append('sin trazo')
        # Suavidad por movimiento con la señal cruda a 100 Hz
        entrada = ''
        if joy is not None:
            sel = (joy[:, 0] >= t1 - dur) & (joy[:, 0] <= t1)
            xy = joy[sel, 1:3]
            if len(xy) >= 0.5 * dur * FS and len(xy) > 10:
                entrada = 'teclado' if is_keyboard(xy) else 'joystick'
                if entrada == 'joystick':
                    sm = movement_smoothness(xy, FS)
                    out.update(ldlj=round(sm['ldlj'], 3), sparc=round(sm['sparc'], 3), msj=f"{sm['msj']:.4g}",
                               movimientos=sm['movimientos'])
                else:
                    notes.append('teclado: sin suavidad')
            else:
                notes.append('sin señal cruda (relojes distintos o sin joystick)')
        else:
            notes.append('sin joystick_*.csv')
        out['entrada'] = entrada
        out['nota'] = '; '.join(notes)
        rows.append(out)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ws = os.environ.get('INA_STRECH_WS', os.getcwd())
    ap.add_argument('--datos', default=os.path.join(ws, 'datos'))
    args = ap.parse_args(argv)
    prefix_dir = args.datos
    rows = []
    for path in sorted(glob.glob(os.path.join(prefix_dir, 'intentos_*.csv'))):
        base = os.path.basename(path)[len('intentos_'):-len('.csv')]
        rows += recalc_session(os.path.join(prefix_dir, ''), base)
    if not rows:
        print(f'No hay intentos con joystick en {prefix_dir}')
        return 1
    out_dir = os.path.join(prefix_dir, 'recalculo')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f'intentos_recalculados_{datetime.now():%Y%m%d_%H%M%S}.csv')
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, '') for k in COLUMNS})
    summarize(rows)
    print(f'\nEscrito: {out}  (los originales no se tocaron)')
    return 0


def summarize(rows):
    stick = [r for r in rows if r.get('entrada') == 'joystick' and not math.isnan(_num(r.get('ldlj')))]
    kb = [r for r in rows if r.get('entrada') == 'teclado']
    print(f'Intentos con joystick: {len(rows)} ({len(stick)} con joystick y suavidad, {len(kb)} con teclado, '
          f'{len(rows) - len(stick) - len(kb)} sin señal cruda)')
    if len(stick) >= 3:
        ld = np.log([_num(r['duracion_s']) for r in stick])
        for name, before, after in (('LDLJ', 'ldlj_antes', 'ldlj'), ('SPARC', 'sparc_antes', 'sparc')):
            b = np.corrcoef(ld, [_num(r[before]) for r in stick])[0, 1]
            a = np.corrcoef(ld, [_num(r[after]) for r in stick])[0, 1]
            print(f'  {name}: correlación con log(duración) antes {b:+.2f} -> ahora {a:+.2f}')
        ldlj = [_num(r['ldlj']) for r in stick]
        print(f'  LDLJ por movimiento: mediana {np.median(ldlj):.2f} (mínimo jerk: -5.3); '
              f'movimientos por intento: mediana {np.median([r["movimientos"] for r in stick]):.0f}')
    changed = [r for r in rows if str(r.get('estrellas', '')) not in ('', r['estrellas_antes'])]
    print(f'  Estrellas que cambian con la tolerancia escalada: {len(changed)} de {len(rows)}')


if __name__ == '__main__':
    raise SystemExit(main())
