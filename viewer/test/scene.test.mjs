/**
 * Le robot est-il dessine au bon endroit ?
 *
 * Ce test ne juge pas le rendu -- ca se regarde a l'oeil -- mais la
 * GEOMETRIE de la scene, qui elle est verifiable : les bras doivent
 * relier l'epaule au coude calcule par la cinematique, les avant-bras
 * relier le coude a l'attache, le plateau suivre l'effecteur. Une
 * erreur la-dedans donne une image plausible mais fausse, et c'est la
 * pire espece : on croit voir le robot alors qu'on voit un mensonge.
 *
 * Three.js tourne ici sans WebGL (aucun renderer n'est construit) : la
 * construction des geometries est du calcul pur.
 *
 * Lance par tests/test_viewer_js.py, ou a la main :
 *     node viewer/test/scene.test.mjs
 */

import assert from 'node:assert/strict';
import * as THREE from 'three';
import { DeltaPreview } from '../src/kinematics-preview.js';
import { RobotModel } from '../src/robot-model.js';
import { PathTube, speedColor } from '../src/path-tube.js';
import { WorkspaceView } from '../src/workspace-view.js';
import { Segment } from '../src/scene.js';

// Les cotes figees le 2026-08-10 (Q8), cf. configs/delta_v1.yaml.
const GEOMETRY = {
  base_radius: 150,
  effector_radius: 50,
  upper_arm: 120,
  forearm: 300,
  arm_angles: [0, 120, 240],
};
const AXES = [
  { name: 'A1', angle_min: -20, angle_max: 90 },
  { name: 'A2', angle_min: -20, angle_max: 90 },
  { name: 'A3', angle_min: -20, angle_max: 90 },
];

const tests = [];
const test = (name, fn) => tests.push([name, fn]);

/** Position monde de l'extremite libre d'un Segment. */
function segmentEnd(seg) {
  return seg.mesh.localToWorld(new THREE.Vector3(0, 1, 0));
}

test('un segment relie exactement ses deux extremites', () => {
  const seg = new Segment(3, 0xffffff);
  seg.set([10, -20, 30], [40, 5, -60]);
  const start = seg.mesh.position;
  assert.ok(start.distanceTo(new THREE.Vector3(10, -20, 30)) < 1e-6);
  seg.mesh.updateMatrixWorld(true);
  assert.ok(segmentEnd(seg).distanceTo(new THREE.Vector3(40, 5, -60)) < 1e-4);
});

test('les bras vont de l’epaule au coude calcule par la cinematique', () => {
  const kin = new DeltaPreview(GEOMETRY, AXES, 3);
  const robot = new RobotModel(kin);
  const point = [40, -30, -280];
  assert.equal(robot.setPose(point), true);
  robot.group.updateMatrixWorld(true);

  const thetas = kin.inverse(point);
  const elbows = kin.elbows(thetas);
  const shoulders = kin.shoulders();

  for (let i = 0; i < 3; i++) {
    const a = robot.arms[i].mesh.position;
    assert.ok(a.distanceTo(new THREE.Vector3(...shoulders[i])) < 1e-6, `epaule ${i}`);
    assert.ok(segmentEnd(robot.arms[i]).distanceTo(new THREE.Vector3(...elbows[i])) < 1e-3, `coude ${i}`);
  }
});

test('les avant-bras ont la longueur L2 et forment un parallelogramme', () => {
  const kin = new DeltaPreview(GEOMETRY, AXES, 3);
  const robot = new RobotModel(kin);
  robot.setPose([0, 0, -290]);
  robot.group.updateMatrixWorld(true);

  for (let i = 0; i < 3; i++) {
    const [left, right] = robot.forearms[i];
    // Les deux tiges sont decalees d'un ecartement constant, donc de
    // meme longueur -- et cette longueur est L2, celle de la
    // configuration : c'est ce qui rend l'image comparable a la CAO.
    const lenL = segmentEnd(left).distanceTo(left.mesh.position);
    const lenR = segmentEnd(right).distanceTo(right.mesh.position);
    assert.ok(Math.abs(lenL - GEOMETRY.forearm) < 1e-3, `tige gauche ${i} : ${lenL}`);
    assert.ok(Math.abs(lenR - lenL) < 1e-6, `parallelogramme ${i}`);
  }
});

test('le plateau et la pointe suivent l’effecteur', () => {
  const kin = new DeltaPreview(GEOMETRY, AXES, 3);
  const robot = new RobotModel(kin);
  const point = [-50, 20, -300];
  robot.setPose(point);
  assert.ok(robot.platform.position.distanceTo(new THREE.Vector3(...point)) < 1e-9);
  assert.ok(robot.tip.position.distanceTo(new THREE.Vector3(...point)) < 1e-9);
});

test('une pose hors d’atteinte ne deplace rien', () => {
  const kin = new DeltaPreview(GEOMETRY, AXES, 3);
  const robot = new RobotModel(kin);
  robot.setPose([0, 0, -290]);
  const before = robot.tip.position.clone();
  assert.equal(robot.setPose([900, 0, -290]), false);
  assert.ok(robot.tip.position.equals(before), 'le robot a bouge sur une pose invalide');
});

test('le bras qui bride change de couleur, et lui seul', () => {
  const kin = new DeltaPreview(GEOMETRY, AXES, 3);
  const robot = new RobotModel(kin);
  robot.highlight(1);
  const colors = robot.arms.map((a) => a.material.color.getHex());
  assert.notEqual(colors[1], colors[0]);
  assert.equal(colors[0], colors[2]);
  robot.highlight(-1);
  const plain = robot.arms.map((a) => a.material.color.getHex());
  assert.equal(plain[0], plain[1]);
});

test('le tube porte une couleur par echantillon, du bleu au rouge', () => {
  const slow = speedColor(0);
  const fast = speedColor(1);
  assert.ok(slow[2] > slow[0], 'lent = bleu domine');
  assert.ok(fast[0] > fast[2], 'rapide = rouge domine');
  // Bornes : au-dela du plafond, on sature au lieu de sortir du domaine.
  assert.deepEqual(speedColor(3), speedColor(1));

  const tube = new PathTube();
  const n = 12;
  const points = [];
  const speeds = [];
  for (let i = 0; i < n; i++) {
    points.push([i * 10, 0, -280]);
    speeds.push((i / (n - 1)) * 500);
  }
  tube.update(points, speeds, 500);
  const attr = tube.mesh.geometry.getAttribute('color');
  assert.equal(attr.count, tube.mesh.geometry.getAttribute('position').count);
  for (let i = 0; i < attr.count; i++) {
    for (const v of [attr.getX(i), attr.getY(i), attr.getZ(i)]) {
      assert.ok(v >= 0 && v <= 1, `composante hors [0,1] : ${v}`);
    }
  }
  // Premier anneau bleu, dernier rouge.
  assert.ok(attr.getZ(0) > attr.getX(0));
  assert.ok(attr.getX(attr.count - 1) > attr.getZ(attr.count - 1));
});

test('un arret franc (deux echantillons confondus) ne casse pas le tube', () => {
  const tube = new PathTube();
  const points = [[0, 0, -280], [10, 0, -280], [10, 0, -280], [20, 0, -280]];
  tube.update(points, [100, 0, 0, 100], 500);
  const pos = tube.mesh.geometry.getAttribute('position');
  for (let i = 0; i < pos.count; i++) {
    assert.ok(Number.isFinite(pos.getX(i)) && Number.isFinite(pos.getY(i)) && Number.isFinite(pos.getZ(i)),
      'sommet non fini : repere degenere sur un point double');
  }
});

test('l’enveloppe saute les hauteurs inatteignables au lieu de les dessiner a zero', () => {
  const view = new WorkspaceView();
  view.update({
    cylinder: { radius: 120, z_min: -315, z_max: -250 },
    envelope: {
      z: [-350, -300, -250],
      theta_deg: [0, 90, 180, 270],
      radius: [[null, null, null, null], [150, 150, 150, 150], [130, 130, 130, 130]],
    },
  });
  const pos = view.envelope.geometry.getAttribute('position');
  for (let i = 0; i < pos.count; i++) {
    assert.ok(pos.getZ(i) > -350 + 1e-9, 'une ligne a ete tracee sur une hauteur vide');
    assert.ok(Number.isFinite(pos.getX(i)));
  }
  assert.ok(view.cylinder.geometry.getAttribute('position').count > 0);
});

let failed = 0;
for (const [name, fn] of tests) {
  try {
    fn();
    console.log(`  ok   ${name}`);
  } catch (err) {
    failed++;
    console.error(`  ECHEC ${name}\n        ${err.message}`);
  }
}
console.log(`${tests.length - failed}/${tests.length} tests JS passes`);
process.exit(failed ? 1 : 0);
