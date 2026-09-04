/**
 * La lecture à l'horloge murale — la promesse du projet.
 *
 * L'existant (`animate_trajectory()`) animait **par indice d'image** :
 * une trajectoire de 80 échantillons s'affichait en 80 images, que le
 * mouvement dure une demi-seconde ou dix. C'est précisément ce qu'il ne
 * faut pas faire ici.
 *
 * Le temps affiché vient donc de `performance.now()`, jamais du numéro
 * d'image, et la pose est **interpolée** entre deux échantillons — le
 * rendu tourne à 60 im/s, les données sont à 200 Hz (`sample_period_ms:
 * 5`). Conséquence : si l'animation dure 1,019 s à l'écran, le robot
 * mettra 1,019 s. C'est vérifiable, et c'est vérifié
 * (`tests/test_server.py`, côté données).
 *
 * La réglette de vitesse est un facteur d'observation, jamais un
 * réglage machine : elle change la durée à l'écran et l'affiche en
 * clair, pour qu'on ne confonde jamais un ralenti avec la réalité.
 */

export class Playback {
  constructor() {
    this.traj = null;
    this.playing = false;
    this.loop = true;
    this.scale = 1;
    this.t = 0;
    this._anchorWall = 0;
    this._anchorT = 0;
  }

  get duration() {
    return this.traj ? this.traj.duration : 0;
  }

  setTrajectory(msg) {
    const keep = this.traj && Math.abs(msg.duration - this.traj.duration) < 1e-9;
    this.traj = {
      duration: msg.duration,
      times: msg.times,
      points: msg.points,
      thetas: msg.thetas_deg.map((row) => row.map((d) => (d * Math.PI) / 180)),
      thetasDeg: msg.thetas_deg,
      speeds: msg.speeds,
      jointSpeedsDeg: msg.joint_speeds_deg,
      bindingAxis: bindingPerSample(msg),
    };
    // Replanifier pendant qu'on regarde ne doit pas ramener au début si
    // la durée n'a pas changé : on reste là où l'œil était.
    this.t = keep ? Math.min(this.t, msg.duration) : 0;
    this._reanchor();
  }

  play() {
    if (!this.traj) return;
    if (this.t >= this.duration - 1e-9) this.t = 0;
    this.playing = true;
    this._reanchor();
  }

  pause() {
    this.playing = false;
  }

  toggle() {
    if (this.playing) this.pause();
    else this.play();
  }

  seek(t) {
    this.t = Math.min(Math.max(t, 0), this.duration);
    this._reanchor();
  }

  /**
   * Recale la tête de lecture sur une horloge extérieure, sans arrêter
   * la lecture — c'est ce qui permet de suivre le robot.
   *
   * Pourquoi recaler plutôt que d'afficher directement la valeur reçue :
   * le serveur en envoie quinze par seconde, le rendu en fait soixante.
   * Poser la valeur telle quelle ferait avancer le robot par saccades de
   * 66 ms. On s'en sert donc comme d'un point d'ancrage, et l'horloge du
   * navigateur remplit les trois images suivantes.
   *
   * Aucun lissage entre deux recalages : ils viennent de l'horloge qui
   * alimente le port série, donc ils ne dérivent pas l'un par rapport à
   * l'autre. Lisser masquerait un vrai décrochage le jour où il y en
   * aurait un.
   */
  follow(t) {
    if (!this.traj) return;
    this.t = Math.min(Math.max(t, 0), this.duration);
    this.playing = true;
    this._reanchor();
  }

  setScale(scale) {
    this.scale = scale;
    this._reanchor(); // sinon le changement de facteur ferait un saut
  }

  _reanchor() {
    this._anchorWall = performance.now();
    this._anchorT = this.t;
  }

  /** À appeler une fois par image, avec l'horloge du navigateur. */
  update(nowMs) {
    if (!this.playing || !this.traj) return;
    const elapsed = ((nowMs - this._anchorWall) / 1000) * this.scale;
    let t = this._anchorT + elapsed;
    if (t >= this.duration) {
      if (this.loop) {
        t = t % this.duration;
        this._anchorWall = nowMs;
        this._anchorT = t;
      } else {
        t = this.duration;
        this.playing = false;
      }
    }
    this.t = t;
  }

  /** Pose interpolée à l'instant t (s). */
  sampleAt(t) {
    const tr = this.traj;
    if (!tr) return null;
    const times = tr.times;
    const n = times.length;
    if (n === 1) {
      return {
        point: tr.points[0], thetas: tr.thetas[0], speed: tr.speeds[0],
        bindingAxis: tr.bindingAxis[0], index: 0,
      };
    }

    const i = upperBound(times, Math.min(Math.max(t, times[0]), times[n - 1]));
    const i0 = Math.max(0, i - 1);
    const i1 = Math.min(n - 1, i);
    const span = times[i1] - times[i0];
    const k = span > 1e-12 ? (t - times[i0]) / span : 0;

    return {
      point: lerp3(tr.points[i0], tr.points[i1], k),
      thetas: lerp3(tr.thetas[i0], tr.thetas[i1], k),
      speed: tr.speeds[i0] + (tr.speeds[i1] - tr.speeds[i0]) * k,
      bindingAxis: tr.bindingAxis[k < 0.5 ? i0 : i1],
      index: k < 0.5 ? i0 : i1,
    };
  }
}

function lerp3(a, b, k) {
  return [
    a[0] + (b[0] - a[0]) * k,
    a[1] + (b[1] - a[1]) * k,
    a[2] + (b[2] - a[2]) * k,
  ];
}

function upperBound(arr, value) {
  let lo = 0;
  let hi = arr.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (arr[mid] < value) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

/**
 * Quel axe bride, à chaque échantillon ?
 *
 * La courbe des limites est indexée par l'abscisse curviligne s, la
 * trajectoire par le temps : on relie les deux en cumulant les
 * distances entre échantillons. Approximation assumée (la corde au lieu
 * de l'arc, sur 5 ms de mouvement) — c'est un indicateur visuel, pas
 * une grandeur de calcul.
 */
function bindingPerSample(msg) {
  const pts = msg.points;
  const sLim = msg.limits.s;
  const binding = msg.limits.binding;
  const out = new Array(pts.length).fill(-1);

  let s = 0;
  let j = 0;
  for (let i = 0; i < pts.length; i++) {
    if (i > 0) {
      s += Math.hypot(
        pts[i][0] - pts[i - 1][0],
        pts[i][1] - pts[i - 1][1],
        pts[i][2] - pts[i - 1][2],
      );
    }
    while (j + 1 < sLim.length && sLim[j + 1] < s) j++;
    out[i] = binding[j];
  }
  return out;
}
