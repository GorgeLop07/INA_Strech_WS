// Pequeños muralistas · estación. Une la página con el nodo de la estación (WebSocket /ws).

import { drawBoard } from './dibujo.js';
import { FRIENDLY, InteractionView } from './interaccion.js';
import { Robot3D } from './robot3d.js';

const $ = (id) => document.getElementById(id);

const app = {
  layout: null, shapes: {}, directions: {}, palette: {},
  state: { ink: [], scan: null, ghost: null, tip: null, pen: false, status: '', board: null, stopped: false },
  attempts: [], decisions: [], profiles: [], session: null, keyjoy: false,
  // ?vista=nino en la URL (p. ej. el marcador de la tablet) gana a la última vista usada
  view: (new URLSearchParams(location.search).get('vista') || localStorage.getItem('vista')) === 'nino' ? 'nino' : 'operador',
  zoomDibujo: true,
};
let ws = null;
let robot3d = null;
let interOperador = null;
let interNino = null;
let dirty = true;

// ---------- Conexión ----------
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => {
    setChip('chip-conexion', 'conectado', 'ok');
    send({ type: 'view', view: app.view });
  };
  ws.onclose = () => {
    setChip('chip-conexion', 'sin conexión', 'mal');
    setTimeout(connect, 1500);
  };
  ws.onmessage = (ev) => handle(JSON.parse(ev.data));
}

function send(msg) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
}

function handle(m) {
  const s = app.state;
  switch (m.type) {
    case 'hello':
      Object.assign(app, { layout: m.layout, shapes: m.shapes, directions: m.directions, palette: m.palette,
        attempts: m.attempts, decisions: m.decisions, profiles: m.profiles, keyjoy: m.keyjoy });
      Object.assign(s, { ink: m.ink, scan: m.scan, ghost: m.ghost, status: m.status });
      robot3d.setLayout(m.layout);
      robot3d.setInk(s.ink);
      if (m.robot && !robot3d.parts.length) {
        robot3d.loadRobot().then((meta) => { $('aviso-3d').textContent = ''; $('pie-robot').dataset.tri = meta.triangles; })
          .catch((e) => { $('aviso-3d').textContent = `No pude cargar el modelo del robot: ${e}`; });
      } else if (!m.robot) {
        $('aviso-3d').textContent = 'Sin modelo 3D del robot (la estación no encontró mujoco o stretch_mujoco).';
      }
      fillProfiles();
      showSession(m.session);
      $('log').textContent = '';
      appendLog(m.log);
      renderRegistro();
      break;
    case 'frame':
      Object.assign(s, { tip: m.tip, pen: m.pen, status: m.status, board: m.board, stopped: m.stopped, frame: m.frame, T: m.T });
      robot3d.update(m);
      updateChips(m);
      if (robot3d.parts.length) {
        $('aviso-3d').textContent = [
          m.frame !== 'board' ? 'Pizarrón sin ubicar: el robot se dibuja en su lugar nominal (falta parte:=robot o la simulación).' : '',
          m.live === false ? 'Sin /joint_states: el robot en reposo.' : '',
        ].filter(Boolean).join(' ');
      }
      break;
    case 'status': s.status = m.status; break;
    case 'scan': s.scan = m.scan; break;
    case 'ghost': s.ghost = m.ghost; break;
    case 'ink': {
      while (s.ink.length <= m.i) s.ink.push([]);
      s.ink[m.i].push(m.p);
      robot3d.updateStroke(m.i, s.ink[m.i]);
      break;
    }
    case 'ink_clear': s.ink = []; robot3d.setInk([]); break;
    case 'attempt': app.attempts.push(m.attempt); renderRegistro(); break;
    case 'decision': app.decisions.push(m.decision); renderRegistro(); break;
    case 'profiles': app.profiles = m.profiles; fillProfiles(); break;
    case 'session': showSession(m.session); app.keyjoy = m.keyjoy; $('f-keyjoy').checked = m.keyjoy; break;
    case 'keyjoy': app.keyjoy = m.keyjoy; $('f-keyjoy').checked = m.keyjoy; break;
    case 'log': appendLog(m.lines); break;
    case 'error': toast(m.text); break;
    default: break;
  }
  dirty = true;
}

// ---------- Dibujo de las vistas (a lo más ~30 veces por segundo) ----------
function draw() {
  requestAnimationFrame(draw);
  if (!dirty || !app.layout) return;
  dirty = false;
  const s = app.state;
  const ghost = s.ghost && (!s.scan || s.ghost.t > s.scan.t) ? s.ghost : null;
  if (app.view === 'operador') {
    interOperador.render();
    drawBoard($('dibujo'), app, { zone: app.zoomDibujo, ghost });
    const tip = s.tip ? `punta u ${s.tip[0].toFixed(3)} · v ${s.tip[1].toFixed(3)} · a ${(s.tip[2] * 1000).toFixed(0)} mm del pizarrón` : 'sin punta';
    $('pie-dibujo').textContent = `${tip}${s.pen ? ' · apoyado' : ''} · ${s.ink.length} trazos`;
  } else {
    // Con joystick el lienzo de la interacción ya muestra el dibujo: el panel de la derecha sobra.
    // Antes de dibujar, para que el lienzo se mida ya con el ancho nuevo.
    $('nino').classList.toggle('con-joystick', !!ghost);
    interNino.render();
    if (!ghost) drawBoard($('dibujo-nino'), app, { zone: true, light: true });
    $('nino-estado').textContent = s.stopped ? 'Pausa' : (FRIENDLY[s.status] || '');
    document.body.classList.toggle('paro-activo', !!s.stopped);
  }
}

function updateChips(m) {
  const st = m.status || '—';
  setChip('chip-robot', `robot: ${st}`, st === 'listo' ? 'ok' : (['error', 'sin mural', 'paro'].includes(st) ? 'mal' : 'aviso'));
  if (m.board) {
    const b = m.board;
    setChip('chip-pizarron', `pizarrón: ${b.markers} ArUco · ${b.fresh} recientes · corr ${b.corr_mm} mm`,
      b.markers >= 6 ? 'ok' : 'aviso');
  } else {
    setChip('chip-pizarron', m.frame === 'odom' ? 'pizarrón: sin ubicar' : 'pizarrón: —', 'aviso');
  }
  if (m.tip) {
    const mm = m.tip[2] * 1000;
    setChip('chip-pincel', `marcador: ${m.pen ? 'apoyado' : 'arriba'} · ${mm.toFixed(0)} mm`, m.pen ? (mm < -6 ? 'mal' : 'ok') : '');
  }
  const j = m.joints || {};
  const fmt = (k, f = 1, d = 2, u = '') => (k in j ? `${(j[k] * f).toFixed(d)}${u}` : '—');
  $('pie-robot').textContent = `elevador ${fmt('joint_lift')} m · brazo ${fmt('wrist_extension')} m · muñeca yaw ${fmt('joint_wrist_yaw', 57.3, 0, '°')} ` +
    `pitch ${fmt('joint_wrist_pitch', 57.3, 0, '°')} · ${m.frame === 'board' ? 'en el pizarrón' : (m.frame === 'odom' ? 'en odom (sin pizarrón)' : 'sin TF')}`;
  document.body.classList.toggle('paro-activo', !!m.stopped);
}

function setChip(id, text, kind) {
  const c = $(id);
  c.textContent = text;
  c.className = 'chip' + (kind ? ` ${kind}` : '');
}

// ---------- Registro ----------
function renderRegistro() {
  const tb = document.querySelector('#tabla-intentos tbody');
  tb.replaceChildren(...app.attempts.slice(-15).reverse().map((a) => {
    const tr = document.createElement('tr');
    const hora = new Date(a.t * 1000).toLocaleTimeString('es-MX', { hour: '2-digit', minute: '2-digit', second: '2-digit' });
    tr.innerHTML = `<td>${hora}</td><td>${a.template} · ${a.interaction} · ${a.assistance}</td>` +
      `<td class="estrellas">${'★'.repeat(a.stars)}${'☆'.repeat(Math.max(0, 3 - a.stars))}</td>` +
      `<td>${a.error_cm.toFixed(1)} cm</td><td>${a.coverage}%</td><td>${a.ldlj ?? '—'}</td>`;
    return tr;
  }));
  const d = app.decisions;
  const own = d.filter((x) => x.source === 'nino').length;
  const rt = d.filter((x) => x.source === 'nino').map((x) => x.rt);
  const med = rt.length ? rt.sort((a, b) => a - b)[Math.floor(rt.length / 2)] : null;
  const stars = app.attempts.map((a) => a.stars);
  $('resumen-decisiones').innerHTML =
    `<div class="dato"><b>${d.length ? Math.round((100 * own) / d.length) : '—'}%</b>decisiones propias (${own}/${d.length})</div>` +
    `<div class="dato"><b>${med !== null ? med.toFixed(1) + ' s' : '—'}</b>respuesta (mediana)</div>` +
    `<div class="dato"><b>${app.attempts.length}</b>intentos</div>` +
    `<div class="dato"><b>${stars.length ? (stars.reduce((a, b) => a + b, 0) / stars.length).toFixed(1) : '—'}</b>estrellas (promedio)</div>`;
}

function appendLog(lines) {
  const pre = $('log');
  const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 20;
  for (const line of lines) {
    const span = document.createElement('span');
    span.className = line.startsWith('$ ') ? 'cmd' : (/ERROR|Traceback|died/.test(line) ? 'error' : (/WARN/.test(line) ? 'warn' : ''));
    span.textContent = line + '\n';
    pre.appendChild(span);
  }
  while (pre.childNodes.length > 600) pre.removeChild(pre.firstChild);
  if (atBottom) pre.scrollTop = pre.scrollHeight;
}

// ---------- Sesión ----------
const form = {
  entorno: 'sim',
  get() {
    return {
      entorno: this.entorno, perfil: $('f-perfil').value, interaccion: $('f-interaccion').value, modo: $('f-modo').value,
      // solo lo que aplica al modo: el peldaño es de figuras y la etapa de rehabilitación
      nivel: $('f-modo').value === 'figuras' ? $('f-nivel').value : '', asistencia: $('f-asistencia').value,
      etapa: $('f-modo').value === 'rehabilitacion' ? $('f-etapa').value : '', mando: $('f-mando').value,
      visor: $('f-visor').checked,
    };
  },
};

function fillProfiles() {
  const sel = $('f-perfil');
  const current = sel.value;
  sel.replaceChildren(new Option('Personalizado (sin perfil)', ''));
  for (const p of app.profiles) sel.appendChild(new Option(`${p.name}${p.usuario ? ' · ' + p.usuario : ''}`, p.path));
  sel.value = current;
}

function applyProfile(path) {
  const p = app.profiles.find((x) => x.path === path);
  if (!p) return;
  $('f-interaccion').value = p.interaccion;
  $('f-modo').value = p.modo;
  $('f-asistencia').value = p.asistencia;
  $('f-nivel').value = String(p.nivel);
  $('f-etapa').value = String(p.etapa);
  syncForm();
}

function syncForm() {
  const modo = $('f-modo').value;
  if ($('f-interaccion').value !== 'S' && modo === 'figuras') $('f-modo').value = 'libre';
  document.querySelectorAll('[data-solo]').forEach((row) => {
    const need = row.dataset.solo;
    row.classList.toggle('oculto', need === 'sim' ? form.entorno !== 'sim' : $('f-modo').value !== need);
  });
  $('nota-robot').classList.toggle('oculto', form.entorno !== 'robot');
  $('f-mando').value = $('f-mando').dataset.touched ? $('f-mando').value : (form.entorno === 'sim' ? 'teclado' : 'pro_controller');
}

// El formulario muestra la sesión que está corriendo (al recargar la página o desde otra pestaña)
function fillForm(c) {
  if (c.entorno) {
    form.entorno = c.entorno;
    document.querySelectorAll('#seg-entorno button').forEach((x) => x.classList.toggle('activo', x.dataset.v === c.entorno));
  }
  const fields = { perfil: 'f-perfil', interaccion: 'f-interaccion', modo: 'f-modo', nivel: 'f-nivel', asistencia: 'f-asistencia',
    etapa: 'f-etapa', mando: 'f-mando' };
  for (const [k, id] of Object.entries(fields)) if (c[k] !== undefined && c[k] !== null) $(id).value = String(c[k]);
  $('f-visor').checked = !!c.visor;
  if (c.mando) $('f-mando').dataset.touched = '1';
  syncForm();
}

function showSession(st) {
  app.session = st;
  const box = $('estado-sesion');
  if (st && st.running) {
    const c = st.cfg || {};
    fillForm(c);
    box.textContent = `Corriendo: ${c.entorno === 'robot' ? 'robot real' : 'simulación'} · ${c.interaccion} · ${c.modo}` +
      ` · asistencia ${c.asistencia}${c.perfil ? ' · ' + c.perfil.split('/').pop() : ''}`;
    box.className = 'estado-sesion corriendo';
  } else {
    box.textContent = st && st.exit_code !== null && st.exit_code !== undefined ? `Sin sesión (la última terminó con código ${st.exit_code})` : 'Sin sesión';
    box.className = 'estado-sesion';
  }
  $('btn-iniciar').disabled = !!(st && st.running);
  $('btn-detener').disabled = !(st && st.running);
}

// ---------- Teclado y switch ----------
const joyKeys = new Set(['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Enter', 'Backspace']);
const joyName = { ArrowLeft: 'Left', ArrowRight: 'Right', ArrowUp: 'Up', ArrowDown: 'Down', Enter: 'Return', Backspace: 'BackSpace', ' ': 'space' };
const down = new Set();
const pressedAt = {};

function switchPress(id) {
  pressedAt[id] = performance.now();
  send({ type: 'switch', id, pressed: true });
  if (id === 0) $('btn-switch').classList.add('presionado');
}

function switchRelease(id) {
  const hold = pressedAt[id] ? (performance.now() - pressedAt[id]) / 1000 : 0;
  delete pressedAt[id];
  send({ type: 'switch', id, pressed: false, hold });
  if (id === 0) $('btn-switch').classList.remove('presionado');
}

function sendKeys() {
  send({ type: 'keys', down: [...down].map((k) => joyName[k]).filter(Boolean) });
}

function typing(e) {
  return ['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName) && e.target.type !== 'checkbox';
}

window.addEventListener('keydown', (e) => {
  if (typing(e)) return;
  if (e.key === ' ' || joyKeys.has(e.key)) e.preventDefault();
  if (e.repeat) return;
  if (e.key === ' ') {
    // Con el teclado como mando, el espacio es el ZR del /joy (como en la pantalla de Tk); si no, el switch
    if (app.keyjoy) { down.add(' '); sendKeys(); $('btn-switch').classList.add('presionado'); } else switchPress(0);
  } else if (e.key === 'n') switchPress(1);
  else if (e.key === 'a') send({ type: 'adult' });
  else if (e.key === 'p' || e.key === 'Escape') send({ type: 'stop', on: true });
  else if (e.key === 'r') send({ type: 'stop', on: false });
  else if (e.key === 'O' && e.shiftKey) setView(app.view === 'nino' ? 'operador' : 'nino');
  else if (joyKeys.has(e.key)) { down.add(e.key); sendKeys(); }
});

window.addEventListener('keyup', (e) => {
  if (typing(e)) return;
  if (e.key === ' ') {
    if (down.delete(' ')) { sendKeys(); $('btn-switch').classList.remove('presionado'); } else switchRelease(0);
  } else if (e.key === 'n') switchRelease(1);
  else if (joyKeys.has(e.key)) { down.delete(e.key); sendKeys(); }
});

window.addEventListener('blur', () => {               // ventana sin foco: se suelta todo
  if (down.size) { down.clear(); sendKeys(); }
  for (const id of Object.keys(pressedAt)) switchRelease(Number(id));
});

setInterval(() => { if (down.size) sendKeys(); }, 300);   // la estación suelta las teclas si deja de oírlas 1 s

// ---------- Vistas ----------
function setView(v) {
  app.view = v;
  localStorage.setItem('vista', v);
  document.body.classList.toggle('vista-nino', v === 'nino');
  document.body.classList.toggle('vista-operador', v === 'operador');
  send({ type: 'view', view: v });
  dirty = true;
}

function toast(text) {
  const t = $('toast');
  t.textContent = text;
  t.style.display = 'block';
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { t.style.display = 'none'; }, 5000);
}

function init() {
  window.muralistas = { app, send };                     // para depurar desde la consola del navegador
  robot3d = new Robot3D($('robot3d'), app);
  interOperador = new InteractionView($('interaccion-operador'), app);
  interNino = new InteractionView($('interaccion-nino'), app, { big: true });

  $('btn-paro').onclick = () => send({ type: 'stop', on: true });
  $('btn-reanudar').onclick = () => send({ type: 'stop', on: false });
  $('btn-vista-nino').onclick = () => setView('nino');
  // Volver al operador: mantener presionado el botón 1.5 s (un toque del niño no lo saca), o Shift+O
  let hold = null;
  const salir = $('btn-salir-nino');
  salir.addEventListener('pointerdown', (e) => {
    try { salir.setPointerCapture(e.pointerId); } catch (_) { /* puntero sin captura: igual cuenta */ }
    salir.classList.add('cargando');
    hold = setTimeout(() => { salir.classList.remove('cargando'); setView('operador'); }, 1500);
  });
  const cancel = () => {
    if (salir.classList.contains('cargando')) toast('Mantén presionado 1.5 s para volver al operador (o Shift+O)');
    salir.classList.remove('cargando');
    clearTimeout(hold);
  };
  ['pointerup', 'pointercancel'].forEach((ev) => salir.addEventListener(ev, cancel));
  const sw = $('btn-switch');
  sw.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    try { sw.setPointerCapture(e.pointerId); } catch (_) { /* igual cuenta */ }
    switchPress(0);
  });
  sw.addEventListener('pointerup', () => switchRelease(0));
  sw.addEventListener('pointercancel', () => switchRelease(0));

  document.querySelectorAll('[data-cam]').forEach((b) => { b.onclick = () => robot3d.view(b.dataset.cam); });
  $('btn-zoom-dibujo').onclick = () => {
    app.zoomDibujo = !app.zoomDibujo;
    $('btn-zoom-dibujo').textContent = app.zoomDibujo ? 'Pizarrón completo' : 'Zona de trabajo';
    dirty = true;
  };
  $('btn-borrar-tinta').onclick = () => send({ type: 'ink_clear' });

  document.querySelectorAll('#seg-entorno button').forEach((b) => {
    b.onclick = () => {
      form.entorno = b.dataset.v;
      document.querySelectorAll('#seg-entorno button').forEach((x) => x.classList.toggle('activo', x === b));
      syncForm();
    };
  });
  $('f-perfil').onchange = (e) => applyProfile(e.target.value);
  $('f-perfil').onfocus = () => send({ type: 'profiles' });
  ['f-interaccion', 'f-modo'].forEach((id) => { $(id).onchange = syncForm; });
  $('f-mando').onchange = () => { $('f-mando').dataset.touched = '1'; };
  $('f-keyjoy').onchange = (e) => send({ type: 'keyjoy', enabled: e.target.checked });
  $('form-sesion').onsubmit = (e) => {
    e.preventDefault();
    const cfg = form.get();
    if (cfg.entorno === 'robot' && !confirm('¿Ya están corriendo en el robot el driver, la cámara y parte:=robot?')) return;
    send({ type: 'session_start', cfg });
  };
  $('btn-detener').onclick = () => send({ type: 'session_stop' });
  window.addEventListener('resize', () => { dirty = true; });
  const ro = new ResizeObserver(() => { dirty = true; });   // cambio de vista o de columnas: medir de nuevo
  ['interaccion-nino', 'interaccion-operador', 'dibujo', 'dibujo-nino'].forEach((id) => ro.observe($(id)));

  setView(app.view);
  syncForm();
  connect();
  requestAnimationFrame(draw);
}

init();
