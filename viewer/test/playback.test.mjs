/**
 * Le seul morceau de JavaScript du viewer qui porte une promesse
 * verifiable sans navigateur : la lecture a l'horloge murale.
 *
 * L'existant animait par indice d'image ; on affirme ici que la duree
 * vue a l'ecran est celle de la trajectoire, et que la pose est
 * interpolee entre deux echantillons. Un bug ici ferait mentir
 * l'animation sur la vitesse du robot -- exactement ce que l'etape 5
 * doit interdire.
 *
 * Lance par tests/test_viewer_js.py, ou a la main :
 *     node viewer/test/playback.test.mjs
 */

import assert from 'node:assert/strict';
import { Playback } from '../src/playback.js';

/** Trajectoire jouet : 5 echantillons a 250 ms, une droite en X. */
function fakeTrajectory() {
  const times = [0, 0.25, 0.5, 0.75, 1.0];
  return {
    duration: 1.0,
    times,
    points: times.map((t) => [100 * t, 0, -280]),
    thetas_deg: times.map((t) => [10 * t, 20 * t, 30 * t]),
    speeds: times.map(() => 200),
    joint_speeds_deg: times.map(() => [1, 2, 3]),
    limits: {
      s: [0, 50, 100],
      // Le premier tiers est bride par l'axe 0, le reste par le
      // plafond cartesien (code -1).
      binding: [0, -1, -1],
    },
  };
}

const tests = [];
const test = (name, fn) => tests.push([name, fn]);

test('un echantillon exact est rendu tel quel', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  const s = pb.sampleAt(0.5);
  assert.deepEqual(s.point, [50, 0, -280]);
});

test('entre deux echantillons, la pose est interpolee', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  const s = pb.sampleAt(0.375); // pile entre 0,25 et 0,5
  assert.ok(Math.abs(s.point[0] - 37.5) < 1e-9, `x = ${s.point[0]}`);
  // Les angles aussi : c'est eux qui bougent les bras a l'ecran.
  assert.ok(Math.abs(s.thetas[0] - (3.75 * Math.PI) / 180) < 1e-12);
});

test('la lecture suit l’horloge murale, pas le nombre d’images', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  pb.play();
  const t0 = performance.now();
  // Une seule « image » qui saute 400 ms : le temps de lecture doit
  // avancer de 400 ms, pas d'un echantillon.
  pb.update(t0 + 400);
  assert.ok(Math.abs(pb.t - 0.4) < 0.01, `t = ${pb.t}`);
});

test('la reglette de vitesse ralentit l’observation, pas les donnees', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  pb.play();
  pb.setScale(0.5);
  const t0 = performance.now();
  pb.update(t0 + 400);
  assert.ok(Math.abs(pb.t - 0.2) < 0.01, `t = ${pb.t}`);
  assert.equal(pb.duration, 1.0, 'la duree de la trajectoire ne change pas');
});

test('la lecture boucle sans depasser la duree', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  pb.play();
  const t0 = performance.now();
  pb.update(t0 + 1400);
  assert.ok(pb.t >= 0 && pb.t < 1.0, `t = ${pb.t}`);
  assert.ok(Math.abs(pb.t - 0.4) < 0.01, `t = ${pb.t}`);
});

test('replanifier a duree egale ne ramene pas au debut', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  pb.seek(0.6);
  pb.setTrajectory(fakeTrajectory());
  assert.ok(Math.abs(pb.t - 0.6) < 1e-9, `t = ${pb.t}`);
});

test('l’axe qui bride est retrouve a partir de l’abscisse curviligne', () => {
  const pb = new Playback();
  pb.setTrajectory(fakeTrajectory());
  // Au depart (s = 0) c'est l'axe 0 ; a mi-parcours (s = 50 mm sur 100)
  // c'est le plafond cartesien.
  assert.equal(pb.sampleAt(0).bindingAxis, 0);
  assert.equal(pb.sampleAt(1.0).bindingAxis, -1);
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
