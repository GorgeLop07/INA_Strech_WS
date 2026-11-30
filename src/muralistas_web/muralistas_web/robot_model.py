"""Modelo 3D del Stretch para la página, a partir del MJCF de stretch_mujoco.

MuJoCo hace el trabajo pesado: carga el modelo (las mismas mallas que la simulación), y con los
/joint_states calcula dónde queda cada pieza (cinemática directa). La página solo recibe una vez
las mallas y luego, en cada cuadro, la pose de cada pieza en el marco de base_link.

Las mallas visuales tienen ~600 mil vértices (11 MB). Se simplifican juntando los vértices que caen
en la misma celda de `cell` m (agrupamiento por rejilla): con 1.5 mm quedan ~120 mil triángulos
(~1 MB comprimido). Con 4 mm las piezas chicas (pinza, muñeca) se veían rotas.
"""

import json
import os

import numpy as np

# /joint_states (driver real o simulación) -> articulaciones del MJCF que se copian tal cual
SAME_NAME = ['joint_lift', 'joint_arm_l0', 'joint_arm_l1', 'joint_arm_l2', 'joint_arm_l3', 'joint_wrist_yaw',
             'joint_wrist_pitch', 'joint_wrist_roll', 'joint_head_pan', 'joint_head_tilt']
ARM = ['joint_arm_l0', 'joint_arm_l1', 'joint_arm_l2', 'joint_arm_l3']
FINGERS = ['joint_gripper_finger_left_open', 'joint_gripper_finger_right_open']


def decimate(verts, faces, cell):
    """Junta los vértices de cada celda de la rejilla (su promedio) y quita las caras que se degeneran."""
    keys = np.floor(verts / cell).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    n = inverse.max() + 1
    new_verts = np.zeros((n, 3))
    np.add.at(new_verts, inverse, verts)
    new_verts /= np.bincount(inverse, minlength=n)[:, None]
    f = inverse[faces]
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[keep]
    _, first = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
    return new_verts.astype(np.float32), f[np.sort(first)].astype(np.uint32)


class RobotModel:
    def __init__(self, xml_path, cell=0.0015):
        import mujoco                    # solo aquí: el resto del paquete no lo necesita
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_path(xml_path)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.geoms = [g for g in range(m.ngeom)
                      if m.geom_group[g] == 2 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
        self.jnt = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): j for j in range(m.njnt)}
        self.free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        self._build_meshes(cell)

    def _build_meshes(self, cell):
        m = self.m
        mesh_ids = sorted({int(m.geom_dataid[g]) for g in self.geoms})
        index = {}
        meta_meshes, blobs_v, blobs_i = [], [], []
        v_off = i_off = 0
        for mid in mesh_ids:
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            v, f = decimate(m.mesh_vert[va:va + vn].astype(float), m.mesh_face[fa:fa + fn], cell)
            index[mid] = len(meta_meshes)
            meta_meshes.append({'v': v_off, 'nv': int(len(v)), 'i': i_off, 'ni': int(f.size)})
            blobs_v.append(v.reshape(-1))
            blobs_i.append(f.reshape(-1))
            v_off += len(v)
            i_off += f.size
        positions = np.concatenate(blobs_v).astype('<f4')
        indices = np.concatenate(blobs_i).astype('<u4')
        geoms = []
        for g in self.geoms:
            mat = m.geom_matid[g]
            rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
            geoms.append({'mesh': index[int(m.geom_dataid[g])], 'rgba': [round(float(c), 3) for c in rgba]})
        self.binary = positions.tobytes() + indices.tobytes()
        self.meta = {'geoms': geoms, 'meshes': meta_meshes, 'index_byte_offset': positions.nbytes,
                     'vertices': int(v_off), 'triangles': int(i_off // 3)}

    def meta_json(self):
        return json.dumps(self.meta).encode()

    def set_joints(self, joints):
        """joints: {nombre en /joint_states: valor}. Devuelve las articulaciones que se usaron."""
        m, d = self.m, self.d
        used = []
        for j in self.free:                              # la base queda en el origen de base_link
            a = m.jnt_qposadr[j]
            d.qpos[a:a + 7] = [0, 0, 0, 1, 0, 0, 0]

        def put(name, value):
            j = self.jnt.get(name)
            if j is not None:
                d.qpos[m.jnt_qposadr[j]] = value
                used.append(name)

        for name in SAME_NAME:
            if name in joints:
                put(name, joints[name])
        if 'wrist_extension' in joints and not any(a in joints for a in ARM):
            for a in ARM:                                # el telescopio se reparte en sus 4 tramos
                put(a, joints['wrist_extension'] / 4.0)
        finger = joints.get('joint_gripper_finger_left', joints.get('joint_gripper_finger_right'))
        if finger is not None:
            for f in FINGERS:
                put(f, finger)
        return used

    def poses(self, joints):
        """Pose de cada pieza en base_link: lista plana, 12 números por pieza (posición y rotación 3x3)."""
        self.set_joints(joints)
        self.mj.mj_kinematics(self.m, self.d)
        out = np.hstack([self.d.geom_xpos[self.geoms], self.d.geom_xmat[self.geoms]])
        return np.round(out, 4).reshape(-1).tolist()


def default_xml():
    """stretch.xml del submódulo third_party/stretch_mujoco, buscando desde el workspace."""
    candidates = []
    ws = os.environ.get('INA_STRECH_WS')
    if ws:
        candidates.append(ws)
    here = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        candidates.append(here)
        here = os.path.dirname(here)
    for base in candidates:
        path = os.path.join(base, 'third_party', 'stretch_mujoco', 'stretch_mujoco', 'models', 'stretch.xml')
        if os.path.exists(path):
            return path
    return ''
