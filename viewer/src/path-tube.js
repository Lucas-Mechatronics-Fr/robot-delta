/**
 * Le chemin, en tube coloré par la vitesse.
 *
 * C'est l'affichage qui rend le plus service : il montre d'un coup
 * d'œil *où* le mouvement est bridé, donc quel point de passage
 * déplacer pour gagner du temps de cycle. Aucun tableau de chiffres ne
 * donne cette information aussi vite.
 *
 * L'échelle est fixe et absolue : 0 → `cartesian_speed_max`. Pas de
 * normalisation sur le maximum de la trajectoire courante, qui ferait
 * paraître « rapide » un cycle entièrement lent et rendrait deux
 * captures incomparables.
 *
 * Le tube est construit à la main plutôt qu'avec `TubeGeometry` : cette
 * dernière reparamètre la courbe par longueur d'arc, si bien qu'on ne
 * sait plus quel échantillon — donc quelle vitesse — correspond à quel
 * anneau. Ici, un anneau = un échantillon, et la couleur est exacte.
 */

import * as THREE from 'three';

const RADIAL = 8;
const RADIUS = 2.4;

// Mêmes arrêts que le dégradé de la légende, dans index.html.
const STOPS = [
  [0.0, 0x2b, 0x6c, 0xff],
  [0.25, 0x21, 0xd0, 0xd0],
  [0.5, 0x46, 0xd1, 0x60],
  [0.75, 0xf5, 0xd0, 0x20],
  [1.0, 0xff, 0x4d, 0x3d],
];

/** Bleu (lent) → rouge (à la limite). u dans [0, 1]. */
export function speedColor(u) {
  const t = Math.min(1, Math.max(0, u));
  for (let i = 0; i + 1 < STOPS.length; i++) {
    const [a, ar, ag, ab] = STOPS[i];
    const [b, br, bg, bb] = STOPS[i + 1];
    if (t <= b) {
      const k = (t - a) / (b - a);
      return [
        (ar + (br - ar) * k) / 255,
        (ag + (bg - ag) * k) / 255,
        (ab + (bb - ab) * k) / 255,
      ];
    }
  }
  return [1, 0.3, 0.24];
}

export class PathTube {
  constructor() {
    this.group = new THREE.Group();
    this.mesh = null;
    this.material = new THREE.MeshBasicMaterial({ vertexColors: true });
    // Volontairement non éclairé : la couleur doit se lire comme une
    // vitesse. Avec un matériau éclairé, la face à l'ombre paraîtrait
    // plus lente que la face au soleil.
  }

  update(points, speeds, vmax) {
    if (this.mesh) {
      this.group.remove(this.mesh);
      this.mesh.geometry.dispose();
      this.mesh = null;
    }
    if (!points || points.length < 2) return;

    const geom = buildTube(points, speeds, vmax || 1);
    this.mesh = new THREE.Mesh(geom, this.material);
    this.group.add(this.mesh);
  }
}

function buildTube(points, speeds, vmax) {
  const n = points.length;
  const tangents = new Array(n);
  for (let i = 0; i < n; i++) {
    const a = points[Math.max(0, i - 1)];
    const b = points[Math.min(n - 1, i + 1)];
    let t = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = Math.hypot(t[0], t[1], t[2]);
    if (len < 1e-9) {
      // Deux échantillons confondus (arrêt franc sur un point) : on
      // reconduit la direction précédente plutôt que de produire un
      // repère dégénéré.
      t = tangents[i - 1] || [0, 0, 1];
      len = 1;
    }
    tangents[i] = [t[0] / len, t[1] / len, t[2] / len];
  }

  // Transport parallèle : le repère est reconduit d'un anneau au
  // suivant sans tourner autour de la tangente. C'est ce qui évite la
  // torsion visible qu'on obtient en recalculant une normale « vers le
  // haut » à chaque anneau.
  let normal = orthogonalTo(tangents[0]);
  const positions = [];
  const colors = [];

  for (let i = 0; i < n; i++) {
    const t = tangents[i];
    const dot = normal[0] * t[0] + normal[1] * t[1] + normal[2] * t[2];
    normal = normalize([
      normal[0] - dot * t[0],
      normal[1] - dot * t[1],
      normal[2] - dot * t[2],
    ]) || orthogonalTo(t);

    const bino = [
      t[1] * normal[2] - t[2] * normal[1],
      t[2] * normal[0] - t[0] * normal[2],
      t[0] * normal[1] - t[1] * normal[0],
    ];
    const [r, g, b] = speedColor((speeds[i] || 0) / vmax);

    for (let k = 0; k <= RADIAL; k++) {
      const a = (2 * Math.PI * k) / RADIAL;
      const ca = Math.cos(a) * RADIUS;
      const sa = Math.sin(a) * RADIUS;
      positions.push(
        points[i][0] + ca * normal[0] + sa * bino[0],
        points[i][1] + ca * normal[1] + sa * bino[1],
        points[i][2] + ca * normal[2] + sa * bino[2],
      );
      colors.push(r, g, b);
    }
  }

  const index = [];
  const ring = RADIAL + 1;
  for (let i = 0; i + 1 < n; i++) {
    for (let k = 0; k < RADIAL; k++) {
      const a = i * ring + k;
      const b = a + ring;
      index.push(a, b, a + 1, a + 1, b, b + 1);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  geom.setIndex(index);
  geom.computeVertexNormals();
  return geom;
}

function normalize(v) {
  const len = Math.hypot(v[0], v[1], v[2]);
  if (len < 1e-9) return null;
  return [v[0] / len, v[1] / len, v[2] / len];
}

function orthogonalTo(t) {
  const guess = Math.abs(t[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const cross = [
    t[1] * guess[2] - t[2] * guess[1],
    t[2] * guess[0] - t[0] * guess[2],
    t[0] * guess[1] - t[1] * guess[0],
  ];
  return normalize(cross) || [1, 0, 0];
}
