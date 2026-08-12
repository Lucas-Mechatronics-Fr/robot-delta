/**
 * Cinematique inverse, en JavaScript — POUR L'AFFICHAGE UNIQUEMENT.
 *
 * L'autorite est `delta/kinematics/delta.py`. Ce fichier en est un
 * portage litteral, et il n'a le droit d'exister que sous surveillance :
 * `tools/check_js_parity.py` compare les deux implementations sur une
 * grille de points et echoue si elles divergent de plus d'un micron.
 * Deux copies d'une meme formule finissent toujours par diverger ; ici,
 * la divergence casse un test.
 *
 * Ce qu'il sert a faire, et rien d'autre :
 *   - dire « ce point est-il atteignable ? » a la frappe, sans
 *     aller-retour reseau ;
 *   - positionner les bras pour une pose que le serveur n'a pas encore
 *     planifiee (survol, saisie en cours).
 *
 * Ce qui est envoye au robot ne passe JAMAIS par ici.
 *
 * Conventions, identiques a Python : origine au centre du plateau fixe,
 * Z vers le haut, espace de travail a Z negatif, theta positif vers le
 * bas, angles en RADIANS dans ce fichier.
 */

const DEG = Math.PI / 180;

export class DeltaPreview {
  /**
   * @param {{base_radius:number, effector_radius:number, upper_arm:number,
   *          forearm:number, arm_angles:number[]}} geometry
   * @param {{name:string, angle_min:number, angle_max:number}[]} axes
   * @param {number} angleMargin  marge conservee sous les butees, en degres
   */
  constructor(geometry, axes = [], angleMargin = 0) {
    this.Rb = geometry.base_radius;
    this.Re = geometry.effector_radius;
    this.L1 = geometry.upper_arm;
    this.L2 = geometry.forearm;
    this.phi = geometry.arm_angles.map((a) => a * DEG);
    this.cos = this.phi.map(Math.cos);
    this.sin = this.phi.map(Math.sin);
    this.axes = axes;
    this.angleMargin = angleMargin;
  }

  /** Angles moteur (rad) pour la pose p = [x, y, z]. NaN si hors d'atteinte. */
  inverse(p) {
    const [x, y, z] = p;
    const out = [NaN, NaN, NaN];
    for (let i = 0; i < 3; i++) {
      const c = this.cos[i];
      const s = this.sin[i];
      const radial = x * c + y * s;
      const tangent = -x * s + y * c;

      const y0 = radial + this.Re - this.Rb;
      const z0 = z;

      // La composante tangentielle est absorbee par l'avant-bras : il
      // n'en reste que la projection dans le plan du bras.
      const l2effSq = this.L2 * this.L2 - tangent * tangent;
      if (l2effSq < 0) continue;

      const C = (y0 * y0 + z0 * z0 + this.L1 * this.L1 - l2effSq) / (2 * this.L1);
      const R = Math.hypot(y0, z0);
      if (R === 0) continue;
      const ratio = C / R;
      if (Math.abs(ratio) > 1) continue;

      out[i] = Math.atan2(-z0, y0) - Math.acos(ratio);
    }
    return out;
  }

  /** Position des 3 axes d'articulation moteur. */
  shoulders() {
    return [0, 1, 2].map((i) => [this.Rb * this.cos[i], this.Rb * this.sin[i], 0]);
  }

  /** Position des 3 coudes, pour des angles en radians. */
  elbows(thetas) {
    return [0, 1, 2].map((i) => {
      const r = this.Rb + this.L1 * Math.cos(thetas[i]);
      return [r * this.cos[i], r * this.sin[i], -this.L1 * Math.sin(thetas[i])];
    });
  }

  /** Points d'attache des avant-bras sur le plateau mobile. */
  attaches(p) {
    return [0, 1, 2].map((i) => [
      p[0] + this.Re * this.cos[i],
      p[1] + this.Re * this.sin[i],
      p[2],
    ]);
  }

  /**
   * Verdict complet sur un point, avec la RAISON du refus.
   *
   * Meme logique que `kinematics/workspace.py::check_point`, y compris
   * la marge angulaire : un point accepte ici doit l'etre par le
   * serveur, sinon le retour visuel ment.
   */
  check(p) {
    const thetas = this.inverse(p);
    const deg = thetas.map((t) => t * (180 / Math.PI));

    const missing = [0, 1, 2].filter((i) => !Number.isFinite(thetas[i]));
    if (missing.length) {
      return {
        reachable: false,
        thetas,
        thetasDeg: deg,
        margin: -Infinity,
        worstAxis: missing[0],
        reason: `hors d'atteinte géométrique — l'avant-bras ${missing[0] + 1} ne peut pas relier le coude au plateau`,
      };
    }

    let worst = 0;
    let worstMargin = Infinity;
    for (let i = 0; i < 3; i++) {
      const ax = this.axes[i] || { angle_min: -Infinity, angle_max: Infinity, name: `A${i + 1}` };
      const lo = ax.angle_min + this.angleMargin;
      const hi = ax.angle_max - this.angleMargin;
      const m = Math.min(deg[i] - lo, hi - deg[i]);
      if (m < worstMargin) {
        worstMargin = m;
        worst = i;
      }
    }

    if (worstMargin < 0) {
      const ax = this.axes[worst];
      const lo = ax.angle_min + this.angleMargin;
      const hi = ax.angle_max - this.angleMargin;
      return {
        reachable: false,
        thetas,
        thetasDeg: deg,
        margin: worstMargin,
        worstAxis: worst,
        reason: `l'axe ${ax.name} demanderait ${deg[worst].toFixed(1)}°, hors de la plage utile [${lo.toFixed(1)} ; ${hi.toFixed(1)}]`,
      };
    }

    return {
      reachable: true,
      thetas,
      thetasDeg: deg,
      margin: worstMargin,
      worstAxis: worst,
      reason: 'ok',
    };
  }
}
