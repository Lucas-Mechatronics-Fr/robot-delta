/**
 * Les graphes d'angles et de vitesses articulaires, en canvas 2D.
 *
 * Pas de bibliothèque : trois courbes, deux pointillés de butée et une
 * tête de lecture ne justifient pas une dépendance de plus dans un
 * projet qui a délibérément retiré scipy.
 *
 * Écart assumé avec la doc 04, qui décrit un graphe « défilant » : le
 * cycle entier est tracé d'un coup, avec une tête de lecture qui le
 * balaie. Sur un cycle d'une seconde, un défilement ne montrerait
 * jamais qu'une fenêtre glissante, alors que la question qu'on se pose
 * en regardant ces courbes — « à quel moment un axe s'approche-t-il de
 * sa butée ? » — se lit sur la forme complète.
 */

const COLORS = ['#ff6b6b', '#4ade80', '#60a5fa'];

export class Chart {
  /**
   * @param {HTMLCanvasElement} canvas
   * @param {{unit:string, symmetric?:boolean}} options
   */
  constructor(canvas, options = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.unit = options.unit || '';
    this.times = null;
    this.series = [];
    this.guides = [];
    this.playhead = 0;
    this._resize();
    window.addEventListener('resize', () => this.draw());
  }

  /**
   * @param {number[]} times      abscisses, en secondes
   * @param {number[][]} series   une entrée par axe, même longueur que times
   * @param {{value:number,label:string}[]} guides  limites en pointillés
   */
  setData(times, series, guides = []) {
    this.times = times;
    this.series = series;
    this.guides = guides;
    this.draw();
  }

  setPlayhead(t) {
    this.playhead = t;
    this.draw();
  }

  _resize() {
    const dpr = Math.min(window.devicePixelRatio, 2);
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (!w || !h) return false;
    if (this.canvas.width !== Math.round(w * dpr) || this.canvas.height !== Math.round(h * dpr)) {
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
    }
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.w = w;
    this.h = h;
    return true;
  }

  draw() {
    if (!this._resize()) return;
    const ctx = this.ctx;
    const { w, h } = this;
    ctx.clearRect(0, 0, w, h);
    if (!this.times || !this.times.length) return;

    const padL = 46;
    const padR = 10;
    const padT = 24;
    const padB = 18;

    let lo = Infinity;
    let hi = -Infinity;
    for (const serie of this.series) {
      for (const v of serie) {
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    for (const g of this.guides) {
      lo = Math.min(lo, g.value);
      hi = Math.max(hi, g.value);
    }
    if (!Number.isFinite(lo)) return;
    const pad = (hi - lo) * 0.08 || 1;
    lo -= pad;
    hi += pad;

    const tMax = this.times[this.times.length - 1] || 1;
    const X = (t) => padL + (t / tMax) * (w - padL - padR);
    const Y = (v) => h - padB - ((v - lo) / (hi - lo)) * (h - padT - padB);

    // Cadre et zéro
    ctx.strokeStyle = '#2b313b';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, padT - 6);
    ctx.lineTo(padL, h - padB);
    ctx.lineTo(w - padR, h - padB);
    ctx.stroke();

    ctx.fillStyle = '#8c95a4';
    ctx.font = '10px "Segoe UI", system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText(fmt(hi), padL - 5, Y(hi) + 8);
    ctx.fillText(fmt(lo), padL - 5, Y(lo));
    ctx.textAlign = 'left';
    ctx.fillText(`${tMax.toFixed(2)} s`, w - padR - 34, h - 5);

    // Limites en pointillés : ce sont elles qui donnent son sens au
    // graphe (« combien de marge reste-t-il ? »).
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = '#7a5f22';
    ctx.fillStyle = '#a98436';
    for (const g of this.guides) {
      const y = Y(g.value);
      if (y < padT - 8 || y > h - padB + 2) continue;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(g.label, padL + 4, y - 3);
    }
    ctx.restore();

    ctx.lineWidth = 1.6;
    this.series.forEach((serie, k) => {
      ctx.strokeStyle = COLORS[k % COLORS.length];
      ctx.beginPath();
      for (let i = 0; i < serie.length; i++) {
        const x = X(this.times[i]);
        const y = Y(serie[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    });

    const x = X(Math.min(this.playhead, tMax));
    ctx.strokeStyle = '#dfe4ec';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x, padT - 6);
    ctx.lineTo(x, h - padB);
    ctx.stroke();
  }
}

function fmt(v) {
  const a = Math.abs(v);
  if (a >= 1000) return v.toFixed(0);
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  return v.toFixed(2);
}

export function legend(names) {
  return names
    .map((n, i) => `<i style="color:${COLORS[i % COLORS.length]}">${n}</i>`)
    .join('');
}
