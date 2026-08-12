/**
 * Le panneau de droite : ce que la planification répond, et les
 * réglages qu'on peut tâtonner en direct.
 *
 * Ce qui est affiché sous « Résultat » est exactement ce que `delta
 * plan` imprime dans le terminal — même temps de cycle, même cause de
 * bridage, mêmes pourcentages. Deux affichages d'une même vérité qui ne
 * concordent pas, c'est une demi-journée perdue un jour ou l'autre.
 *
 * Les réglages en direct sont **volatils** : ils ne touchent pas au
 * fichier YAML. C'est écrit dans le panneau, parce que l'erreur
 * inverse — croire qu'on a modifié la configuration du robot — coûte
 * cher.
 */

const PARAMS = [
  { path: 'limits.cartesian_speed_max', label: 'plafond vitesse', unit: 'mm/s', step: 10 },
  { path: 'limits.cartesian_accel_max', label: 'plafond accél.', unit: 'mm/s²', step: 100 },
  { path: 'planner.corner_tolerance', label: 'arrondi des coins', unit: 'mm', step: 0.5 },
  { path: 'limits.safety_factor', label: 'facteur de sécurité', unit: '', step: 0.05 },
  { path: 'geometry.upper_arm', label: 'bras L1', unit: 'mm', step: 5 },
  { path: 'geometry.forearm', label: 'avant-bras L2', unit: 'mm', step: 5 },
];

export class Readout {
  constructor({ root, params, message, onParam }) {
    this.root = root;
    this.params = params;
    this.message = message;
    this.onParam = onParam;
    this._built = false;
    this.cfg = null;
  }

  setConfig(cfg) {
    this.cfg = cfg;
    if (!this._built) this._buildParams();
    else this._syncParams();
  }

  _buildParams() {
    this.params.textContent = '';
    for (const p of PARAMS) {
      const label = document.createElement('label');
      const name = document.createElement('span');
      name.className = 'name';
      name.textContent = p.unit ? `${p.label} (${p.unit})` : p.label;
      const input = document.createElement('input');
      input.type = 'number';
      input.step = String(p.step);
      input.dataset.path = p.path;
      // Sur « change » et non « input » : on ne replanifie pas à chaque
      // chiffre tapé dans une longueur de bras.
      input.addEventListener('change', () => {
        const v = parseFloat(input.value);
        if (Number.isFinite(v)) this.onParam(p.path, v);
      });
      label.append(name, input);
      this.params.append(label);
    }

    const note = document.createElement('div');
    note.style.cssText = 'color:#8c95a4;font-size:11px;margin-top:8px';
    note.textContent = "Volatil : rien n'est écrit dans le fichier YAML.";
    this.params.append(note);

    this._built = true;
    this._syncParams();
  }

  _syncParams() {
    if (!this.cfg) return;
    for (const input of this.params.querySelectorAll('input')) {
      const [section, field] = input.dataset.path.split('.');
      const value = this.cfg[section] && this.cfg[section][field];
      if (value !== undefined && document.activeElement !== input) {
        input.value = String(value);
      }
    }
  }

  /** Remplit le bloc « Résultat » à partir d'un message trajectory. */
  setPlan(msg) {
    const rows = [];
    const kv = (k, v, title = '') =>
      rows.push(`<div class="kv" title="${title}"><span class="k">${k}</span><span class="v">${v}</span></div>`);

    kv('temps de cycle', `<b>${msg.duration.toFixed(3)} s</b>`);
    kv('cadence', `${(60 / msg.duration).toFixed(1)} / min`);
    kv('longueur', `${msg.path.length.toFixed(1)} mm`);
    kv('vitesse de pointe', `${msg.peak.cartesian_speed.toFixed(0)} mm/s`);
    kv('vitesse moyenne', `${msg.peak.mean_speed.toFixed(0)} mm/s`);
    kv('échantillons', `${msg.n_samples} à ${(msg.sample_period * 1000).toFixed(0)} ms`);

    rows.push(bar('vitesse articulaire',
      `${msg.peak.joint_speed_deg.toFixed(1)} °/s`, msg.peak.joint_speed_percent));
    rows.push(bar('accélération articulaire',
      `${msg.peak.joint_accel_deg.toFixed(0)} °/s²`, msg.peak.joint_accel_percent));

    rows.push('<div class="kv" style="margin-top:8px"><span class="k">ce qui bride</span></div>');
    for (const s of msg.binding.share) {
      rows.push(`<div class="kv"><span class="k">&nbsp;&nbsp;${s.label}</span><span class="v">${s.percent.toFixed(1)} %</span></div>`);
    }
    rows.push(`<div class="kv"><span class="k">&nbsp;&nbsp;point le plus bridant</span><span class="v">s = ${msg.binding.worst.s.toFixed(0)} mm → ${msg.binding.worst.sigma.toFixed(0)} mm/s</span></div>`);

    this.root.innerHTML = rows.join('');
    this.clearMessage();
  }

  setError(text) {
    this.root.innerHTML = '<div class="kv"><span class="k">aucune trajectoire</span></div>';
    this.showMessage('err', text);
  }

  showMessage(level, text) {
    this.message.className = level;
    this.message.textContent = text;
  }

  clearMessage() {
    this.message.className = '';
    this.message.textContent = '';
  }
}

function bar(label, value, percent) {
  const p = Math.min(100, Math.max(0, percent));
  const color = p > 90 ? 'var(--bad)' : p > 70 ? 'var(--warn)' : 'var(--accent)';
  return (
    `<div class="kv"><span class="k">${label}</span>` +
    `<span class="v">${value} · ${percent.toFixed(0)} %</span></div>` +
    `<div class="bar"><i style="width:${p}%;background:${color}"></i></div>`
  );
}
