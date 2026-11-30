// Lo que ve y usa el niño: el menú de barrido (modo S) o el lienzo del fantasma (joystick).
// La misma vista se dibuja grande en la vista niño y chica en el panel del operador.

import { drawBoard } from './dibujo.js';

const NS = 'http://www.w3.org/2000/svg';

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

function svg(viewBox) {
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', viewBox);
  return s;
}

// Figura en un cuadro 0..1 (y hacia arriba), como muralistas_common/shapes.py
function shapeSvg(strokes) {
  const s = svg('-0.08 -0.08 1.16 1.16');
  for (const stroke of strokes) {
    if (stroke.length === 1) {
      const c = document.createElementNS(NS, 'circle');
      c.setAttribute('cx', stroke[0][0]); c.setAttribute('cy', 1 - stroke[0][1]); c.setAttribute('r', 0.05);
      c.setAttribute('fill', 'currentColor');
      s.appendChild(c);
      continue;
    }
    const p = document.createElementNS(NS, 'polyline');
    p.setAttribute('points', stroke.map(([u, v]) => `${u},${1 - v}`).join(' '));
    p.setAttribute('fill', 'none'); p.setAttribute('stroke', 'currentColor');
    p.setAttribute('stroke-width', 0.07); p.setAttribute('stroke-linecap', 'round'); p.setAttribute('stroke-linejoin', 'round');
    s.appendChild(p);
  }
  return s;
}

function arrowSvg(deg) {
  const s = svg('-1 -1 2 2');
  const g = document.createElementNS(NS, 'g');
  g.setAttribute('transform', `rotate(${-deg})`);
  g.innerHTML = '<line x1="-0.7" y1="0" x2="0.45" y2="0" stroke="currentColor" stroke-width="0.18" stroke-linecap="round"/>' +
    '<polygon points="0.8,0 0.3,-0.38 0.3,0.38" fill="currentColor"/>';
  s.appendChild(g);
  return s;
}

// Lo que dice el control (/control/status), en palabras para el niño
export const FRIENDLY = {
  esperando: 'Preparando el robot…', 'pose inicial': 'Preparando el robot…', 'buscando el mural': 'El robot busca el pizarrón…',
  'calibrando pincel': 'Preparando el marcador…', listo: '¡Listo!', ubicar: 'El robot se acomoda…', acercar: 'El robot va a pintar',
  apoyar: 'El robot va a pintar', pintar: 'El robot está pintando', desplazar: 'El robot se mueve', levantar: 'El robot levanta el marcador',
  paro: 'Pausa', 'sin mural': 'Un momento… (avisa al adulto)', error: 'Un momento… (avisa al adulto)',
};

const STARS = (n) => '★'.repeat(Math.max(0, n)) + '☆'.repeat(Math.max(0, 3 - n));

export class InteractionView {
  constructor(container, app, { big = false } = {}) {
    this.root = el('div', 'inter');
    container.appendChild(this.root);
    this.app = app;
    this.big = big;
    this.kind = null;
  }

  render() {
    const s = this.app.state;
    const scanT = s.scan ? s.scan.t : -1;
    const ghostT = s.ghost ? s.ghost.t : -1;
    if (scanT < 0 && ghostT < 0) return this._empty();
    if (scanT >= ghostT) this._scan(s.scan); else this._ghost(s.ghost);
  }

  _empty() {
    if (this.kind === 'vacia') return;
    this.kind = 'vacia';
    this.root.replaceChildren(el('div', 'vacia', this.big ? '¡Hola! En un momento empezamos.'
      : 'Sin interacción todavía. Inicia una sesión (panel Sesión) o lanza una desde la terminal con ui:=false.'));
  }

  // --- Modo S: menú de barrido ---
  _scan(sc) {
    const app = this.app;
    this.kind = 'scan';
    const kids = [];
    kids.push(el('div', 'pregunta', sc.prompt));
    if (sc.hint) kids.push(el('div', 'pista', sc.hint));
    const grid = el('div', 'opciones');
    if (sc.stage === 'fila' || sc.stage === 'columna') {
      this._cells(grid, sc);
    } else if (sc.options.length) {
      const n = sc.options.length;
      const cols = n <= 4 ? n : Math.ceil(n / 2);
      grid.style.gridTemplateColumns = `repeat(${cols}, 1fr)`;
      sc.options.forEach((key, i) => {
        const tile = el('div', 'opcion' + (i === sc.highlighted ? ' luz' : ''));
        const label = sc.labels[i] || key;
        if (sc.stage === 'figura' && app.shapes[key]) {
          tile.append(shapeSvg(app.shapes[key]), el('div', 'etiqueta', label));
        } else if (sc.stage === 'direccion' && key in app.directions) {
          tile.append(arrowSvg(app.directions[key]), el('div', 'etiqueta', label));
        } else if (sc.stage === 'color' && app.palette[key]) {
          const c = svg('-1 -1 2 2');
          c.innerHTML = `<circle r="0.8" fill="${app.palette[key]}"/>`;
          tile.append(c, el('div', 'etiqueta', label));
        } else {
          tile.append(el('div', 'texto', label));
        }
        grid.appendChild(tile);
      });
    }
    kids.push(grid);
    kids.push(el('div', 'resumen-eleccion', sc.summary || ''));
    if (sc.busy) {
      const busy = el('div', 'ocupado');
      busy.append(el('div', 'pincel-animado'), el('div', '', FRIENDLY[app.state.status] || 'El robot está trabajando'));
      kids.push(busy);
    }
    this.root.replaceChildren(...kids);
  }

  _cells(grid, sc) {
    const L = this.app.layout;
    grid.style.gridTemplateColumns = `repeat(${L.cols}, 1fr)`;
    let selRow = -1;
    const m = /fila (\d+)/.exec(sc.summary || '');
    if (sc.stage === 'columna' && m) selRow = Number(m[1]) - 1;
    for (let r = 0; r < L.rows; r++) {
      for (let c = 0; c < L.cols; c++) {
        const lit = (sc.stage === 'fila' && r === sc.highlighted) || (sc.stage === 'columna' && r === selRow && c === sc.highlighted);
        const dim = sc.stage === 'columna' && r !== selRow;
        const tile = el('div', 'opcion' + (lit ? ' luz' : '') + (dim ? ' apagada' : ''));
        if (sc.stage === 'columna' && r === selRow) tile.append(el('div', 'texto', String(c + 1)));
        grid.appendChild(tile);
      }
    }
  }

  // --- Joystick: el fantasma sobre la zona de trabajo ---
  _ghost(g) {
    if (this.kind !== 'ghost') {
      this.kind = 'ghost';
      this.prompt = el('div', 'pregunta');
      this.level = el('div', 'resumen-eleccion');
      this.canvasBox = el('div', 'lienzo');
      this.canvas = el('canvas');
      this.canvasBox.appendChild(this.canvas);
      this.menu = el('div', 'menu-pincel');
      this.up = el('div', '', 'Levantado');
      this.down = el('div', '', 'Pegado');
      this.menu.append(this.up, this.down);
      this.score = el('div', 'calificacion');
      this.root.replaceChildren(this.prompt, this.level, this.canvasBox, this.menu, this.score);
    }
    this.prompt.textContent = g.prompt;
    this.level.textContent = g.level || `${g.interaction} · ${g.mode}`;
    this.menu.classList.toggle('oculto', g.stage !== 'menu');
    this.up.classList.toggle('luz', g.menu === 'levantado');
    this.down.classList.toggle('luz', g.menu === 'pegado');
    if (g.stars >= 0) {
      this.score.innerHTML = `<span class="estrellas-grandes">${STARS(g.stars)}</span><br>${g.score || ''}`;
    } else {
      this.score.textContent = '';
    }
    drawBoard(this.canvas, this.app, { zone: true, ghost: g, light: this.big });
  }
}
