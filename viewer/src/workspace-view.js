/**
 * Deux volumes, et l'écart entre les deux.
 *
 *   - le **cylindre déclaré** dans la configuration (`workspace`), celui
 *     dans lequel on s'autorise à travailler et que `delta check`
 *     vérifie entièrement atteignable ;
 *   - l'**enveloppe réellement atteignable**, calculée par le serveur
 *     (`kinematics/workspace.py::reach_envelope`) par dichotomie sur le
 *     rayon, azimut par azimut.
 *
 * Les montrer ensemble n'est pas décoratif : l'enveloppe d'un delta
 * n'est pas un cylindre — les trois bras à 120° lui donnent trois lobes
 * — et le cylindre déclaré est la plus grosse boîte conservatrice qu'on
 * y a inscrite. Voir l'écart, c'est voir ce qu'on s'interdit, et donc
 * savoir si `workspace.radius` mérite d'être rediscuté.
 */

import * as THREE from 'three';

const COL_CYLINDER = 0x4fa3ff;
const COL_ENVELOPE = 0x54607a;

export class WorkspaceView {
  constructor() {
    this.group = new THREE.Group();
    this.cylinder = null;
    this.envelope = null;
  }

  update(msg) {
    this._replace('cylinder', this._buildCylinder(msg.cylinder));
    this._replace('envelope', this._buildEnvelope(msg.envelope));
  }

  _replace(field, object) {
    if (this[field]) {
      this.group.remove(this[field]);
      this[field].geometry.dispose();
      this[field].material.dispose();
    }
    this[field] = object;
    if (object) this.group.add(object);
  }

  /** Le cylindre autorisé : deux cercles et quelques génératrices. */
  _buildCylinder(ws) {
    if (!ws) return null;
    const pts = [];
    const N = 72;
    for (const z of [ws.z_min, ws.z_max]) {
      for (let i = 0; i < N; i++) {
        const a = (2 * Math.PI * i) / N;
        const b = (2 * Math.PI * (i + 1)) / N;
        pts.push(ws.radius * Math.cos(a), ws.radius * Math.sin(a), z);
        pts.push(ws.radius * Math.cos(b), ws.radius * Math.sin(b), z);
      }
    }
    for (let i = 0; i < 12; i++) {
      const a = (2 * Math.PI * i) / 12;
      const x = ws.radius * Math.cos(a);
      const y = ws.radius * Math.sin(a);
      pts.push(x, y, ws.z_min, x, y, ws.z_max);
    }
    return lines(pts, COL_CYLINDER, 0.5);
  }

  /**
   * L'enveloppe : les parallèles (une par hauteur) et quelques
   * méridiens. Une surface pleine cacherait le robot ; un grillage se
   * lit aussi bien et laisse voir à travers.
   */
  _buildEnvelope(env) {
    if (!env) return null;
    const { z, theta_deg: theta, radius } = env;
    const nz = z.length;
    const nt = theta.length;
    const rad = theta.map((d) => (d * Math.PI) / 180);
    const pts = [];

    const at = (i, j) => {
      const r = radius[i][j];
      if (r === null || !Number.isFinite(r)) return null;
      return [r * Math.cos(rad[j]), r * Math.sin(rad[j]), z[i]];
    };

    for (let i = 0; i < nz; i++) {
      for (let j = 0; j < nt; j++) {
        const a = at(i, j);
        const b = at(i, (j + 1) % nt);
        if (a && b) pts.push(...a, ...b);
      }
    }
    const step = Math.max(1, Math.round(nt / 12));
    for (let j = 0; j < nt; j += step) {
      for (let i = 0; i + 1 < nz; i++) {
        const a = at(i, j);
        const b = at(i + 1, j);
        if (a && b) pts.push(...a, ...b);
      }
    }
    return lines(pts, COL_ENVELOPE, 0.35);
  }
}

function lines(positions, color, opacity) {
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
  return new THREE.LineSegments(geom, mat);
}
