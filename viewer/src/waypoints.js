/**
 * Les points de passage : le tableau de saisie et les repères 3D.
 *
 * Phase 1 de la doc 04 — saisie **numérique**. Le placement à la souris
 * (`TransformControls`) est l'étape 6 du plan de migration ; il viendra
 * se brancher sur exactement le même état, sans rien changer d'autre.
 *
 * Deux choses valent d'être notées :
 *
 * 1. **La validation est immédiate et locale.** Elle passe par le port
 *    JS de la cinématique (`kinematics-preview.js`), pas par un
 *    aller-retour réseau : un champ devient rouge à la frappe, avec la
 *    raison exacte (« l'axe A2 demanderait −24,7°, butée à −20° »).
 *    Python reste seul juge de ce qui sera exécuté ; le JS ne fait que
 *    le dire plus tôt. Un test de parité interdit aux deux de diverger
 *    (`tools/check_js_parity.py`).
 *
 * 2. **L'option « arrêt » n'est pas cosmétique.** Elle distingue un
 *    point de dépose — où il faut vraiment s'arrêter à l'endroit exact
 *    — d'un point de passage, que le planificateur a le droit
 *    d'arrondir pour ne pas perdre de temps.
 */

import * as THREE from 'three';

const COL_OK = 0x4fa3ff;
const COL_BAD = 0xf87171;
const COL_STOP = 0xfbbf24;

export class Waypoints {
  constructor({ tbody, onChange }) {
    this.tbody = tbody;
    this.onChange = onChange;
    this.list = [];
    this.kin = null;
    this.serverError = null; // { index, message } venu du plan
    this.group = new THREE.Group();
    this._markers = [];
    this._geom = new THREE.SphereGeometry(6, 18, 12);
  }

  setKinematics(kin) {
    this.kin = kin;
    this.refresh();
  }

  setList(list) {
    const sameCount = list.length === this.list.length;
    this.list = list.map((w) => ({ x: w.x, y: w.y, z: w.z, stop: !!w.stop }));
    // Ne reconstruire le tableau que si le nombre de lignes change :
    // sinon on arracherait le curseur du champ en cours de frappe à
    // chaque replanification.
    if (sameCount && this.tbody.children.length === list.length) this.refresh();
    else this.render();
  }

  setServerError(err) {
    this.serverError = err;
    this.refresh();
  }

  render() {
    this.tbody.textContent = '';
    this.list.forEach((wp, i) => {
      const tr = document.createElement('tr');
      tr.dataset.index = String(i);

      const idx = document.createElement('td');
      idx.className = 'idx';
      idx.textContent = String(i + 1);
      tr.append(idx);

      for (const axis of ['x', 'y', 'z']) {
        const td = document.createElement('td');
        const input = document.createElement('input');
        input.type = 'number';
        input.step = '1';
        input.value = String(wp[axis]);
        input.dataset.axis = axis;
        input.addEventListener('input', () => {
          const v = parseFloat(input.value);
          if (!Number.isFinite(v)) return;
          wp[axis] = v;
          this.refresh();
          this.onChange();
        });
        input.addEventListener('focus', () => this._select(i));
        input.addEventListener('blur', () => this._select(-1));
        td.append(input);
        tr.append(td);
      }

      const tdStop = document.createElement('td');
      const stop = document.createElement('input');
      stop.type = 'checkbox';
      stop.checked = wp.stop;
      stop.title = "arrêt franc sur ce point, au lieu d'un arrondi de coin";
      stop.addEventListener('change', () => {
        wp.stop = stop.checked;
        this.onChange();
      });
      tdStop.append(stop);
      tr.append(tdStop);

      const tdDel = document.createElement('td');
      tdDel.className = 'del';
      const del = document.createElement('button');
      del.textContent = '×';
      del.title = 'supprimer ce point';
      del.addEventListener('click', () => {
        if (this.list.length <= 2) return; // le planificateur en exige deux
        this.list.splice(i, 1);
        this.render();
        this.onChange();
      });
      tdDel.append(del);
      tr.append(tdDel);

      this.tbody.append(tr);
    });
    this.refresh();
  }

  add() {
    const last = this.list[this.list.length - 1] || { x: 0, y: 0, z: -280 };
    this.list.push({ x: last.x, y: last.y, z: last.z + 20, stop: false });
    this.render();
    this.onChange();
  }

  /** Revalide chaque point et remet les repères 3D en place. */
  refresh() {
    this._syncMarkers();
    const rows = [...this.tbody.children];

    this.list.forEach((wp, i) => {
      const row = rows[i];
      let ok = true;
      let reason = '';

      if (this.kin) {
        const verdict = this.kin.check([wp.x, wp.y, wp.z]);
        ok = verdict.reachable;
        reason = verdict.reachable
          ? `marge ${verdict.margin.toFixed(1)}° · angles ${verdict.thetasDeg.map((d) => d.toFixed(1)).join(' / ')}°`
          : verdict.reason;
      }
      if (this.serverError && this.serverError.index === i) {
        ok = false;
        reason = this.serverError.message;
      }

      if (row) {
        row.classList.toggle('bad', !ok);
        row.title = reason;
      }
      const marker = this._markers[i];
      if (marker) {
        marker.position.set(wp.x, wp.y, wp.z);
        marker.material.color.setHex(!ok ? COL_BAD : wp.stop ? COL_STOP : COL_OK);
        marker.scale.setScalar(wp.stop ? 1.35 : 1);
      }
    });
  }

  _syncMarkers() {
    while (this._markers.length > this.list.length) {
      const m = this._markers.pop();
      this.group.remove(m);
      m.material.dispose();
    }
    while (this._markers.length < this.list.length) {
      const m = new THREE.Mesh(
        this._geom,
        new THREE.MeshStandardMaterial({ color: COL_OK, emissive: 0x0a1a2a, roughness: 0.4 }),
      );
      this._markers.push(m);
      this.group.add(m);
    }
  }

  _select(index) {
    [...this.tbody.children].forEach((row, i) => row.classList.toggle('sel', i === index));
    this._markers.forEach((m, i) => m.scale.setScalar(i === index ? 1.8 : this.list[i].stop ? 1.35 : 1));
  }

  toJSON() {
    return JSON.stringify({ waypoints: this.list }, null, 2);
  }

  fromJSON(text) {
    const data = JSON.parse(text);
    const raw = Array.isArray(data) ? data : data.waypoints;
    if (!Array.isArray(raw) || raw.length < 2) {
      throw new Error('fichier attendu : { "waypoints": [ {x, y, z, stop}, … ] }, deux points au moins');
    }
    this.list = raw.map((w) => ({
      x: Number(w.x), y: Number(w.y), z: Number(w.z), stop: !!w.stop,
    }));
    if (this.list.some((w) => !Number.isFinite(w.x) || !Number.isFinite(w.y) || !Number.isFinite(w.z))) {
      throw new Error('coordonnées non numériques dans le fichier');
    }
    this.render();
    this.onChange();
  }
}
