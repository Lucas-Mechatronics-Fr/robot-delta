/**
 * Le robot, dessiné à partir de sa géométrie — mode « procédural ».
 *
 * Règle d'or de la doc 04 : **le modèle 3D est décoratif, il ne
 * participe à aucun calcul**. Ce fichier est le corollaire utile de
 * cette règle : le viewer sait toujours dessiner le robot sans CAO, à
 * partir des seules cotes de la configuration. Un modèle absent, en
 * retard ou faux n'empêche donc jamais de travailler — et quand les
 * .glb arriveront (phase 4), ils viendront se poser exactement aux
 * mêmes endroits, ce qui rendra toute divergence VISIBLE au lieu d'être
 * silencieuse.
 *
 * Les avant-bras sont dessinés comme de vrais parallélogrammes (deux
 * tiges parallèles) et non comme un trait unique : c'est ce qui montre
 * d'un coup d'œil pourquoi le plateau reste parallèle à la base, et
 * c'est aussi ce qui donnera le débattement des rotules à surveiller
 * (note 4.1, marge de 5,6° au pire coin).
 */

import * as THREE from 'three';
import { Segment } from './scene.js';

const COL_ARM = 0x7f8ea3;
const COL_ARM_BIND = 0xffb020;   // le bras qui bride le mouvement
const COL_FOREARM = 0x5b6675;
const COL_FIXED = 0x39414d;
const COL_PLATFORM = 0x9fb3c8;

// Écartement des deux tiges d'un parallélogramme, en mm. Cote d'aspect
// uniquement : aucun calcul n'en dépend.
const PARALLEL_SPACING = 22;

export class RobotModel {
  constructor(kin) {
    this.kin = kin; // DeltaPreview : sert à placer coudes et attaches
    this.group = new THREE.Group();

    this.arms = [];
    this.forearms = [];
    for (let i = 0; i < 3; i++) {
      const arm = new Segment(7, COL_ARM);
      this.arms.push(arm);
      this.group.add(arm.mesh);
      const pair = [new Segment(2.6, COL_FOREARM), new Segment(2.6, COL_FOREARM)];
      this.forearms.push(pair);
      pair.forEach((s) => this.group.add(s.mesh));
    }

    this.group.add(this._base(kin));

    // Plateau mobile : un disque fin, à plat (le cylindre de Three.js
    // est selon +Y, d'où la rotation d'un quart de tour).
    const plate = new THREE.Mesh(
      new THREE.CylinderGeometry(kin.Re + 12, kin.Re + 12, 6, 32),
      new THREE.MeshStandardMaterial({ color: COL_PLATFORM, roughness: 0.4, metalness: 0.3 }),
    );
    plate.rotation.x = Math.PI / 2;
    this.platform = plate;
    this.group.add(plate);

    const tip = new THREE.Mesh(
      new THREE.SphereGeometry(7, 20, 12),
      new THREE.MeshStandardMaterial({ color: 0x4fa3ff, emissive: 0x123a5c }),
    );
    this.tip = tip;
    this.group.add(tip);

    // Pose d'attente, le temps que la première trajectoire arrive.
    this.setPose([0, 0, -0.7 * (kin.L1 + kin.L2)]);
  }

  /** Bâti : l'anneau de base et les trois axes moteur. */
  _base(kin) {
    const base = new THREE.Group();
    const mat = new THREE.MeshStandardMaterial({ color: COL_FIXED, roughness: 0.8 });

    const ring = new THREE.Mesh(new THREE.TorusGeometry(kin.Rb, 6, 10, 60), mat);
    base.add(ring); // TorusGeometry est déjà dans le plan XY

    for (const s of kin.shoulders()) {
      const hub = new THREE.Mesh(new THREE.CylinderGeometry(12, 12, 34, 18), mat);
      // L'axe moteur est tangent au cercle de base : il pointe selon la
      // perpendiculaire au rayon, dans le plan horizontal.
      hub.position.set(s[0], s[1], s[2]);
      hub.quaternion.setFromUnitVectors(
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(-s[1], s[0], 0).normalize(),
      );
      base.add(hub);
    }
    return base;
  }

  /**
   * Place le robot pour une pose de l'effecteur.
   * @param {number[]} point    [x, y, z] en mm
   * @param {number[]=} thetas  angles moteur (rad) ; recalculés si absents
   */
  setPose(point, thetas = null) {
    const kin = this.kin;
    const th = thetas || kin.inverse(point);
    if (!th.every(Number.isFinite)) return false;

    const elbows = kin.elbows(th);
    const attaches = kin.attaches(point);
    const shoulders = kin.shoulders();

    for (let i = 0; i < 3; i++) {
      this.arms[i].set(shoulders[i], elbows[i]);

      // Les deux tiges du parallélogramme sont écartées le long de la
      // tangente au cercle de base — la direction que l'articulation
      // laisse libre.
      const t = [-Math.sin(kin.phi[i]), Math.cos(kin.phi[i]), 0];
      const half = PARALLEL_SPACING / 2;
      for (const [k, sign] of [[0, -1], [1, 1]]) {
        const a = elbows[i].map((v, d) => v + sign * half * t[d]);
        const b = attaches[i].map((v, d) => v + sign * half * t[d]);
        this.forearms[i][k].set(a, b);
      }
    }

    this.platform.position.set(point[0], point[1], point[2]);
    this.tip.position.set(point[0], point[1], point[2]);
    return true;
  }

  /**
   * Met en évidence le bras qui bride le mouvement à cet instant.
   * @param {number} axis  index 0..2, ou -1 si ce n'est pas un moteur
   *                       qui bride (plafond cartésien, courbure…)
   */
  highlight(axis) {
    for (let i = 0; i < 3; i++) {
      this.arms[i].setColor(i === axis ? COL_ARM_BIND : COL_ARM);
    }
  }
}
