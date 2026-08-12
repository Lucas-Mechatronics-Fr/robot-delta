/**
 * La scène : caméra, lumières, sol, et la boucle de rendu.
 *
 * Convention du projet, tenue ici et partout ailleurs : **Z vers le
 * haut**, millimètres, origine au centre du plateau fixe. Three.js est
 * Y-vers-le-haut par défaut ; plutôt que de convertir chaque coordonnée
 * (et d'oublier un jour de le faire), on redresse la caméra une bonne
 * fois — `camera.up = +Z` — et tout le code du viewer parle ensuite la
 * même langue que Python.
 *
 * La rotation de −90° autour de X mentionnée dans la doc 04 reste à
 * appliquer, mais à sa vraie place : sur la racine des modèles GLTF
 * importés (convention glTF = Y en haut, mètres), quand la CAO
 * existera. Pas sur la scène entière.
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

export class Stage {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setClearColor(0x14171c);

    this.scene = new THREE.Scene();
    this.scene.fog = new THREE.Fog(0x14171c, 900, 2200);

    this.camera = new THREE.PerspectiveCamera(45, 1, 1, 6000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(420, -520, 120);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.set(0, 0, -280);

    this.scene.add(new THREE.HemisphereLight(0xbcd4ff, 0x20242c, 1.5));
    const key = new THREE.DirectionalLight(0xffffff, 2.0);
    key.position.set(300, -400, 600);
    this.scene.add(key);
    const fill = new THREE.DirectionalLight(0x88a0c0, 0.7);
    fill.position.set(-400, 300, -200);
    this.scene.add(fill);

    this.scene.add(this._floor());
    this.scene.add(this._axes());

    this._onFrame = [];
    window.addEventListener('resize', () => this.resize());
    this.resize();
    this.renderer.setAnimationLoop(() => this._tick());
  }

  /** Grille horizontale, placée sous l'espace de travail. */
  _floor() {
    const grid = new THREE.GridHelper(1200, 24, 0x3a424e, 0x252a33);
    grid.rotation.x = Math.PI / 2; // GridHelper naît dans le plan XZ
    grid.position.z = -420;
    grid.material.transparent = true;
    grid.material.opacity = 0.55;
    return grid;
  }

  /** Petit trièdre à l'origine : sans lui, on perd le nord en orbitant. */
  _axes() {
    const axes = new THREE.AxesHelper(90);
    axes.material.depthTest = false;
    axes.renderOrder = 2;
    return axes;
  }

  add(object) {
    this.scene.add(object);
    return object;
  }

  onFrame(fn) {
    this._onFrame.push(fn);
  }

  resize() {
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  _tick() {
    // La taille du canevas suit une grille CSS : un changement de
    // largeur du panneau latéral ne déclenche pas d'événement resize.
    if (this.canvas.width !== Math.round(this.canvas.clientWidth * this.renderer.getPixelRatio())) {
      this.resize();
    }
    const now = performance.now();
    for (const fn of this._onFrame) fn(now);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

/**
 * Un segment cylindrique repositionnable entre deux points.
 *
 * Reconstruire une géométrie à chaque image coûterait cher pour rien :
 * on crée le cylindre une fois, et on ne touche ensuite qu'à sa
 * position, son orientation et sa longueur.
 */
export class Segment {
  constructor(radius, color, opacity = 1) {
    const geom = new THREE.CylinderGeometry(radius, radius, 1, 14);
    // Le cylindre de Three.js est centré et orienté selon +Y ; on le
    // décale pour que son origine soit une extrémité, ce qui rend le
    // positionnement trivial.
    geom.translate(0, 0.5, 0);
    this.material = new THREE.MeshStandardMaterial({
      color, roughness: 0.55, metalness: 0.1,
      transparent: opacity < 1, opacity,
    });
    this.mesh = new THREE.Mesh(geom, this.material);
    this._dir = new THREE.Vector3();
    this._up = new THREE.Vector3(0, 1, 0);
  }

  set(a, b) {
    this._dir.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    const len = this._dir.length();
    this.mesh.position.set(a[0], a[1], a[2]);
    if (len < 1e-9) {
      this.mesh.scale.set(1, 1e-6, 1);
      return;
    }
    this.mesh.quaternion.setFromUnitVectors(this._up, this._dir.divideScalar(len));
    this.mesh.scale.set(1, len, 1);
  }

  setColor(hex) {
    this.material.color.setHex(hex);
  }
}
