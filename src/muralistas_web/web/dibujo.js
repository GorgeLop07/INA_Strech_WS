// El pizarrón en 2D: marcadores, zona de trabajo, lo que pintó el robot, el fantasma y la punta.
// Todo en el marco del pizarrón (m): u a la derecha, v hacia arriba.

const INK_WIDTH = 0.005;   // m: ancho con el que se dibuja la tinta

function fitCanvas(canvas) {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(r.width * dpr));
  const h = Math.max(1, Math.round(r.height * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  return [w, h, dpr];
}

export function drawBoard(canvas, app, { zone = false, ghost = null, light = false } = {}) {
  const L = app.layout;
  if (!L) return;
  const [W, H, dpr] = fitCanvas(canvas);
  const ctx = canvas.getContext('2d');
  const [u0, v0, u1, v1] = zone ? padRect(L.work, 0.05) : [-0.05, -0.05, L.width + 0.05, L.height + 0.05];
  const s = Math.min(W / (u1 - u0), H / (v1 - v0));
  const ox = (W - s * (u1 - u0)) / 2 - s * u0;
  const oy = (H + s * (v1 - v0)) / 2 + s * v0;
  const X = (u) => ox + s * u;
  const Y = (v) => oy - s * v;
  const C = light
    ? { bg: '#ece6da', board: '#f4f8fc', edge: '#c9d3e1', zone: '#f7b500', cell: '#e3e9f2', mk: '#1c1f26', text: '#60708f' }
    : { bg: '#141a24', board: '#dfe7f1', edge: '#5b6880', zone: '#ffd23f', cell: '#c5d0df', mk: '#151820', text: '#7d889c' };

  ctx.fillStyle = C.bg;
  ctx.fillRect(0, 0, W, H);
  // Pizarrón y celdas
  ctx.fillStyle = C.board;
  ctx.fillRect(X(0), Y(L.height), s * L.width, s * L.height);
  ctx.strokeStyle = C.edge;
  ctx.lineWidth = 1 * dpr;
  ctx.strokeRect(X(0), Y(L.height), s * L.width, s * L.height);
  ctx.strokeStyle = C.cell;
  for (const row of L.cells) for (const [a, b, c, d] of row) ctx.strokeRect(X(a), Y(d), s * (c - a), s * (d - b));
  // Zona de trabajo
  const [w0, wv0, w1, wv1] = L.work;
  ctx.setLineDash([8 * dpr, 6 * dpr]);
  ctx.strokeStyle = C.zone;
  ctx.lineWidth = 2 * dpr;
  ctx.strokeRect(X(w0), Y(wv1), s * (w1 - w0), s * (wv1 - wv0));
  ctx.setLineDash([]);
  // ArUco (en la vista de la zona no: quedan cortados en la orilla y distraen)
  const half = L.marker_size / 2;
  if (!zone) {
    ctx.font = `${Math.max(10, 12 * dpr)}px Ubuntu, sans-serif`;
    for (const [id, [u, v]] of Object.entries(L.markers)) {
      ctx.fillStyle = C.mk;
      ctx.fillRect(X(u - half), Y(v + half), s * L.marker_size, s * L.marker_size);
      ctx.fillStyle = '#ffffff';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(id, X(u), Y(v));
    }
  }
  // Plantilla (rehabilitación con joystick)
  if (ghost && ghost.template && ghost.template.length > 1) {
    poly(ctx, ghost.template, X, Y);
    ctx.setLineDash([10 * dpr, 8 * dpr]);
    ctx.strokeStyle = '#9aa3b2';
    ctx.lineWidth = Math.max(3 * dpr, s * 0.012);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  // Tinta: lo que pintó el robot
  ctx.strokeStyle = '#1a4dd9';
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.lineWidth = Math.max((light ? 5 : 2) * dpr, s * INK_WIDTH * (light ? 2 : 1));
  for (const stroke of app.state.ink) {
    if (stroke.length === 0) continue;
    if (stroke.length === 1) {
      ctx.beginPath();
      ctx.arc(X(stroke[0][0]), Y(stroke[0][1]), ctx.lineWidth / 2, 0, 2 * Math.PI);
      ctx.fillStyle = '#1a4dd9';
      ctx.fill();
      continue;
    }
    poly(ctx, stroke, X, Y);
    ctx.stroke();
  }
  // Fantasma y cursor
  if (ghost) {
    if (ghost.ghost && ghost.ghost.length > 1) {
      poly(ctx, ghost.ghost, X, Y);
      ctx.strokeStyle = ghost.pen_down ? 'rgba(47, 107, 255, 0.55)' : '#7c8bb0';
      ctx.setLineDash(ghost.pen_down ? [] : [6 * dpr, 6 * dpr]);
      ctx.lineWidth = Math.max(3 * dpr, s * 0.008);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    const [cu, cv] = ghost.cursor;
    const r = Math.max(9 * dpr, s * 0.018);
    ctx.beginPath();
    ctx.arc(X(cu), Y(cv), r, 0, 2 * Math.PI);
    ctx.fillStyle = ghost.pen_down ? '#2f6bff' : '#ffffff';
    ctx.fill();
    ctx.lineWidth = 3 * dpr;
    ctx.strokeStyle = '#23314d';
    ctx.stroke();
    if (ghost.dwell > 0) {
      ctx.beginPath();
      ctx.arc(X(cu), Y(cv), r + 7 * dpr, -Math.PI / 2, -Math.PI / 2 + 2 * Math.PI * ghost.dwell);
      ctx.strokeStyle = '#ffb700';
      ctx.lineWidth = 5 * dpr;
      ctx.stroke();
    }
  }
  // Punta del marcador
  const tip = app.state.tip;
  if (tip) {
    ctx.beginPath();
    ctx.arc(X(tip[0]), Y(tip[1]), Math.max(4 * dpr, s * 0.006), 0, 2 * Math.PI);
    ctx.fillStyle = app.state.pen ? '#ff5a5f' : 'rgba(120, 130, 150, 0.9)';
    ctx.fill();
  }
}

function padRect([a, b, c, d], m) {
  return [a - m, b - m, c + m, d + m];
}

function poly(ctx, pts, X, Y) {
  ctx.beginPath();
  ctx.moveTo(X(pts[0][0]), Y(pts[0][1]));
  for (let i = 1; i < pts.length; i++) ctx.lineTo(X(pts[i][0]), Y(pts[i][1]));
}
