// El robot en 3D, en vivo, frente al pizarrón. Escena en el marco del pizarrón (m): u = x a la
// derecha, v = y hacia arriba, z sale de la pared hacia el robot. Así "arriba" es el +Y de three.js.
// Las piezas del Stretch llegan una vez (/robot/meta.json y /robot/meshes.bin); en cada cuadro la
// estación manda la pose de cada pieza en base_link y la de base_link en el pizarrón.

import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const INK_WIDTH = 0.005;

export class Robot3D {
  constructor(container, app) {
    this.app = app;
    this.container = container;
    // Profundidad logarítmica: con piezas que casi se tocan, la normal "parpadeaba" (z-fighting)
    this.renderer = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true });
    this.renderer.setPixelRatio(window.devicePixelRatio || 1);
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    container.prepend(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#141a24');
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.05, 20);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.scene.add(new THREE.HemisphereLight('#ffffff', '#3a4255', 1.6));
    const sun = new THREE.DirectionalLight('#ffffff', 1.6);
    sun.position.set(1.5, 3, 3);
    this.scene.add(sun);
    this.world = new THREE.Group();
    this.scene.add(this.world);
    this.robot = new THREE.Group();
    this.robot.matrixAutoUpdate = false;
    this.scene.add(this.robot);
    this.parts = [];
    this.inkGroup = new THREE.Group();
    this.scene.add(this.inkGroup);
    this.inkMeshes = [];
    this.inkMaterial = new THREE.MeshBasicMaterial({ color: '#1a4dd9', side: THREE.DoubleSide });
    this.tip = new THREE.Mesh(new THREE.SphereGeometry(0.012, 20, 14), new THREE.MeshStandardMaterial({ color: '#8a93a6' }));
    this.scene.add(this.tip);
    this.follow = false;
    this.robotPos = new THREE.Vector3();
    new ResizeObserver(() => this._resize()).observe(container);
    this._resize();
    this._loop = this._loop.bind(this);
    requestAnimationFrame(this._loop);
  }

  // --- Escena fija: piso, pared, pizarrón, ArUco y zona de trabajo ---
  setLayout(L) {
    this.L = L;
    this.world.clear();
    const floorY = -L.bottom;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(8, 8), new THREE.MeshStandardMaterial({ color: '#2a3140' }));
    floor.rotation.x = -Math.PI / 2;
    floor.position.set(L.width / 2, floorY, 2);
    this.world.add(floor);
    const grid = new THREE.GridHelper(8, 32, '#3b4558', '#323a4b');
    grid.position.set(L.width / 2, floorY + 0.001, 2);
    this.world.add(grid);
    const wall = new THREE.Mesh(new THREE.PlaneGeometry(L.width + 2, 2.6),
      new THREE.MeshStandardMaterial({ color: '#cfd5df' }));
    wall.position.set(L.width / 2, floorY + 1.3, -0.02);
    this.world.add(wall);
    const board = new THREE.Mesh(new THREE.PlaneGeometry(L.width, L.height),
      new THREE.MeshStandardMaterial({ color: '#9fc0e6', transparent: true, opacity: 0.75, roughness: 0.2 }));
    board.position.set(L.width / 2, L.height / 2, -0.004);
    this.world.add(board);
    const loader = new THREE.TextureLoader();
    for (const [id, [u, v]] of Object.entries(L.markers)) {
      const paper = new THREE.Mesh(new THREE.PlaneGeometry(L.marker_size * 1.3, L.marker_size * 1.3),
        new THREE.MeshStandardMaterial({ color: '#ffffff' }));
      paper.position.set(u, v, -0.002);
      this.world.add(paper);
      const tex = loader.load(`aruco/${id}.png`);
      tex.magFilter = THREE.NearestFilter;
      tex.colorSpace = THREE.SRGBColorSpace;
      const mk = new THREE.Mesh(new THREE.PlaneGeometry(L.marker_size, L.marker_size), new THREE.MeshBasicMaterial({ map: tex }));
      mk.position.set(u, v, -0.001);
      this.world.add(mk);
    }
    const [u0, v0, u1, v1] = L.work;
    const zone = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(u0, v0, 0.001), new THREE.Vector3(u1, v0, 0.001),
      new THREE.Vector3(u1, v1, 0.001), new THREE.Vector3(u0, v1, 0.001)]),
    new THREE.LineDashedMaterial({ color: '#ffd23f', dashSize: 0.03, gapSize: 0.02 }));
    zone.computeLineDistances();
    this.world.add(zone);
    const cellPts = [];
    for (const row of L.cells) for (const [a, b, c, d] of row) {
      cellPts.push(a, b, 0.0008, c, b, 0.0008, c, b, 0.0008, c, d, 0.0008, c, d, 0.0008, a, d, 0.0008, a, d, 0.0008, a, b, 0.0008);
    }
    const cg = new THREE.BufferGeometry();
    cg.setAttribute('position', new THREE.Float32BufferAttribute(cellPts, 3));
    this.world.add(new THREE.LineSegments(cg, new THREE.LineBasicMaterial({ color: '#6f86a6', transparent: true, opacity: 0.6 })));
    this.view('frente');
  }

  async loadRobot() {
    const meta = await (await fetch('robot/meta.json')).json();
    const buf = await (await fetch('robot/meshes.bin')).arrayBuffer();
    const positions = new Float32Array(buf, 0, meta.index_byte_offset / 4);
    const indices = new Uint32Array(buf, meta.index_byte_offset);
    const geoms = meta.meshes.map((m) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(positions.slice(m.v * 3, (m.v + m.nv) * 3), 3));
      g.setIndex(new THREE.BufferAttribute(indices.slice(m.i, m.i + m.ni), 1));
      return g;
    });
    const materials = new Map();
    for (const part of meta.geoms) {
      const key = part.rgba.join(',');
      if (!materials.has(key)) {
        const [r, g, b, a] = part.rgba;
        // Sombreado plano y por los dos lados: la malla simplificada tiene normales raras y algún hueco
        materials.set(key, new THREE.MeshStandardMaterial({
          color: new THREE.Color(r, g, b), metalness: 0.1, roughness: 0.65, transparent: a < 1, opacity: a,
          flatShading: true, side: THREE.DoubleSide,
        }));
      }
      const mesh = new THREE.Mesh(geoms[part.mesh], materials.get(key));
      mesh.matrixAutoUpdate = false;
      this.robot.add(mesh);
      this.parts.push(mesh);
    }
    return meta;
  }

  // --- En cada cuadro ---
  update(frame) {
    // Solo con la TF del pizarrón se sabe dónde está el robot. Sin ella (odom tiene z hacia arriba y
    // no está alineado con el pizarrón) se dibuja parado en su lugar nominal: frente a la junta, a
    // scan.wall_distance de la pared y con la pared a su derecha.
    const t = frame.frame === 'board' && frame.T ? frame.T : this._nominal();
    if (t) {
      this.robot.matrix.set(t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8], t[9], t[10], t[11], 0, 0, 0, 1);
      this.robot.matrixWorldNeedsUpdate = true;
      this.robotPos.set(t[3], t[7], t[11]);
    }
    const p = frame.poses;
    if (p && p.length === this.parts.length * 12) {
      for (let i = 0; i < this.parts.length; i++) {
        const k = i * 12;
        this.parts[i].matrix.set(p[k + 3], p[k + 4], p[k + 5], p[k], p[k + 6], p[k + 7], p[k + 8], p[k + 1],
          p[k + 9], p[k + 10], p[k + 11], p[k + 2], 0, 0, 0, 1);
      }
    }
    if (frame.tip) {
      this.tip.position.set(frame.tip[0], frame.tip[1], Math.max(frame.tip[2], 0.005));
      this.tip.material.color.set(frame.pen ? '#ff5a5f' : '#8a93a6');
    }
  }

  _nominal() {
    const L = this.L;
    if (!L) return null;
    // Ejes de base_link en el pizarrón: x (adelante) = -u, y (izquierda) = +z (hacia afuera), z (arriba) = +v
    return [-1, 0, 0, L.width / 2, 0, 0, 1, -L.bottom, 0, 1, 0, 0.75];
  }

  // Tinta: una cinta plana de INK_WIDTH sobre el pizarrón por trazo
  setInk(strokes) {
    for (const m of this.inkMeshes) { m.geometry.dispose(); this.inkGroup.remove(m); }
    this.inkMeshes = [];
    strokes.forEach((s, i) => this.updateStroke(i, s));
  }

  updateStroke(i, pts) {
    while (this.inkMeshes.length <= i) {
      const m = new THREE.Mesh(new THREE.BufferGeometry(), this.inkMaterial);
      this.inkGroup.add(m);
      this.inkMeshes.push(m);
    }
    const mesh = this.inkMeshes[i];
    mesh.geometry.dispose();
    mesh.geometry = ribbon(pts, INK_WIDTH, 0.002);
  }

  view(name) {
    const L = this.L;
    if (!L) return;
    const [u0, v0, u1, v1] = L.work;
    const cu = (u0 + u1) / 2;
    const cv = (v0 + v1) / 2;
    this.follow = name === 'seguir';
    const target = new THREE.Vector3(cu, cv, 0.35);
    const views = {
      frente: [cu - 0.2, cv + 0.55, 2.7],
      lado: [cu + 2.2, cv + 0.7, 1.5],
      arriba: [cu, cv + 3.0, 1.2],
      seguir: [cu + 1.2, cv + 0.9, 2.0],
    };
    this.camera.position.set(...views[name]);
    this.controls.target.copy(target);
    this.controls.update();
  }

  _resize() {
    const r = this.container.getBoundingClientRect();
    if (!r.width || !r.height) return;
    this.renderer.setSize(r.width, r.height, false);
    this.camera.aspect = r.width / r.height;
    this.camera.updateProjectionMatrix();
  }

  _loop() {
    requestAnimationFrame(this._loop);
    if (!this.container.offsetParent) return;          // vista niño: no se dibuja
    if (this.follow && this.robot.visible) {
      const target = new THREE.Vector3(this.robotPos.x, 0.6, this.robotPos.z * 0.5);
      this.controls.target.lerp(target, 0.08);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

function ribbon(pts, width, z) {
  const g = new THREE.BufferGeometry();
  if (pts.length === 0) return g;
  const P = pts.length === 1 ? [pts[0], [pts[0][0] + 1e-4, pts[0][1]]] : pts;
  const pos = [];
  const idx = [];
  const h = width / 2;
  for (let i = 0; i < P.length; i++) {
    const a = P[Math.max(0, i - 1)];
    const b = P[Math.min(P.length - 1, i + 1)];
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    const n = Math.hypot(dx, dy) || 1;
    dx /= n; dy /= n;
    pos.push(P[i][0] - dy * h, P[i][1] + dx * h, z, P[i][0] + dy * h, P[i][1] - dx * h, z);
    if (i > 0) {
      const k = 2 * i;
      idx.push(k - 2, k - 1, k, k - 1, k + 1, k);
    }
  }
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  return g;
}
