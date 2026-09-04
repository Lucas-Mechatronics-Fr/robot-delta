/**
 * Le panneau « Robot » : de la souris jusqu'aux impulsions STEP/DIR.
 *
 * L'ORDRE DES BOUTONS EST L'ORDRE DE LA MISE EN SERVICE
 *
 * Il n'y a pas de fins de course sur cette machine (Q9). Le seul chemin
 * vers l'état READY, celui qui autorise une trajectoire, est donc :
 *
 *     connecter → moteurs ON → jog jusqu'aux repères → déclarer
 *     l'origine → envoyer
 *
 * et il doit tenir dans UNE SEULE ouverture de port, parce que rouvrir
 * le port redémarre l'Uno et efface l'origine posée. C'est pourquoi le
 * jog vit ici plutôt que dans un terminal à côté : sortir du navigateur
 * pour parquer les bras coûterait le zéro qu'on vient de poser.
 *
 * POURQUOI IL N'Y A PAS DE BOUTON PAUSE
 *
 * `HOLD` et `ABORT` s'arrêtent tous les deux à la fin du segment
 * courant, et si ce segment portait plus de 627 pas/s le firmware passe
 * en ALARM : des pas sont perdus, la position devient inconnue
 * (`segment_3axes.ino`, `finishRun`). Une trajectoire en régime tourne
 * à ~13 900 pas/s. Un bouton « pause » serait donc un bouton « perds
 * ton origine » qui ment sur son nom. Il n'y a qu'un ARRÊT, rouge, et
 * le panneau écrit ce qu'il coûte.
 *
 * Le viewer n'envoie jamais de pas, ici non plus : « envoyer » est une
 * intention. C'est Python qui convertit la trajectoire AFFICHÉE.
 */

const $ = (id) => document.getElementById(id);

/** Vitesse de départ d'une session. Volontairement basse et non mémorisée. */
export const DEFAULT_SPEED = 0.2;

export class RobotPanel {
  /**
   * @param {(msg:object) => void} send  envoi d'un message robot_cmd
   * @param {(level:string, text:string) => void} notify
   */
  constructor(send, notify) {
    this.send = send;
    this.notify = notify;
    this.state = null;
    this.canPlan = false;

    $('rbRefresh').addEventListener('click', () => this.cmd('list_ports'));
    $('rbConnect').addEventListener('click', () => this.connect());
    $('rbDisconnect').addEventListener('click', () => this.disconnect());
    $('rbMotorsOn').addEventListener('click', () => this.cmd('motors', { on: true }));
    $('rbMotorsOff').addEventListener('click', () => this.motorsOff());
    $('rbMinus').addEventListener('click', () => this.jog(-1));
    $('rbPlus').addEventListener('click', () => this.jog(+1));
    $('rbZero').addEventListener('click', () => this.zero());
    $('rbRun').addEventListener('click', () => this.run());
    $('rbAbort').addEventListener('click', () => this.cmd('abort'));

    for (const b of document.querySelectorAll('#robot button.ax')) {
      b.addEventListener('click', () => this.setAxis(Number(b.dataset.axis)));
    }
    $('rbSpeed').addEventListener('input', () => this.showSpeed());

    this.axis = 0;
    this.setAxis(0);
    $('rbSpeed').value = String(DEFAULT_SPEED);
    this.showSpeed();
    this.cmd('list_ports');
  }

  cmd(command, extra = {}) {
    this.send({ type: 'robot_cmd', command, ...extra });
  }

  // -------------------------------------------------------------- saisie

  setAxis(i) {
    this.axis = i;
    for (const b of document.querySelectorAll('#robot button.ax')) {
      b.classList.toggle('primary', Number(b.dataset.axis) === i);
    }
  }

  showSpeed() {
    const v = Number($('rbSpeed').value);
    $('rbSpeedLabel').textContent = `${v.toFixed(1).replace('.', ',')} ×`;
  }

  connect() {
    const fake = $('rbFake').checked;
    const port = $('rbPort').value;
    if (!fake && !port) {
      this.notify('warn', 'choisis un port, ou coche « faux robot »');
      return;
    }
    this.cmd('connect', { port, fake });
  }

  disconnect() {
    // Le prix est réel et n'est pas deviné par tout le monde : couper le
    // port relâche les moteurs, les bras descendent, et l'origine posée
    // à la main est perdue pour de bon.
    if (!confirm(
      'Déconnecter ?\n\nLes moteurs seront relâchés (les bras vont descendre) '
      + "et l'origine posée sera perdue : rouvrir le port redémarre la carte.",
    )) return;
    this.cmd('disconnect');
  }

  motorsOff() {
    if (!confirm('Relâcher les moteurs ? Les bras ne se tiendront plus.')) return;
    this.cmd('motors', { on: false });
  }

  jog(sign) {
    const steps = Math.round(Number($('rbIncr').value)) * sign;
    const rate = Math.round(Number($('rbRate').value));
    if (!steps || !(rate > 0)) return;
    this.cmd('jog', { axis: this.axis, steps, rate });
  }

  zero() {
    const deg = Number($('rbZeroDeg').value) || 0;
    if (!confirm(
      `Déclarer la position actuelle des TROIS axes comme ${deg.toFixed(2)}° ?\n\n`
      + 'À ne faire que si les trois bras sont physiquement sur leurs repères. '
      + "Tout ce qui suit compte des pas depuis ce zéro : s'il est faux, "
      + 'la garde de butées raisonne dans un repère faux.',
    )) return;
    this.cmd('zero', { deg });
  }

  run() {
    if (!this.canPlan) {
      this.notify('err', "aucune trajectoire valide : corrige les points d'abord");
      return;
    }
    const speed = Number($('rbSpeed').value);
    const d = this.duration ? (this.duration / speed).toFixed(2) : '?';
    if (!confirm(
      `Envoyer la trajectoire affichée au robot à la vitesse ${speed} ?\n\n`
      + `Durée attendue : ${d} s.\n`
      + 'Si le robot n\'est pas au point de départ, une approche synchronisée '
      + "l'y amènera d'abord.\n\nDégage la zone de travail.",
    )) return;
    this.cmd('run', { speed });
  }

  // -------------------------------------------------------------- affichage

  /** Le plan courant : ce qu'on enverra, et sa durée à l'échelle 1. */
  setPlan(msg) {
    this.canPlan = msg !== null;
    this.duration = msg ? msg.duration : null;
    this.refresh();
  }

  setPorts(msg) {
    const select = $('rbPort');
    const previous = select.value;
    select.textContent = '';
    const empty = document.createElement('option');
    empty.value = '';
    empty.textContent = msg.ports.length ? '— choisir un port —' : '— aucun port —';
    select.append(empty);
    for (const p of msg.ports) {
      const opt = document.createElement('option');
      opt.value = p.device;
      opt.textContent = p.label;
      select.append(opt);
    }
    select.value = previous;
  }

  setState(msg) {
    this.state = msg;
    this.refresh();
  }

  refresh() {
    const s = this.state;
    const badge = $('rbState');
    const live = $('rbLive');

    if (!s || !s.connected) {
      badge.textContent = s && s.busy ? s.busy : 'hors ligne';
      badge.className = 'badge off';
      $('rbDescr').textContent = '';
      live.disabled = true;
      // Fermé pendant la connexion : l'Uno met deux secondes à
      // redémarrer, et un deuxième clic pendant ce temps ouvrirait un
      // SECOND port — le pilote ne le voit pas encore comme connecté.
      $('rbConnect').disabled = Boolean(s && s.busy);
      $('rbProgress').hidden = true;
      return;
    }

    badge.textContent = s.busy ? `${s.state} · ${s.busy}` : s.state;
    // READY est le seul état d'où part une trajectoire ; ALARM veut dire
    // que la position n'est plus connue et qu'il faut reposer l'origine.
    badge.className = 'badge '
      + (s.state === 'ALARM' ? 'bad' : s.state === 'READY' ? 'ok' : 'warn');
    $('rbDescr').textContent = s.descr
      + (s.firmware ? ` · firmware ${s.firmware}` : '');

    live.disabled = false;
    $('rbConnect').disabled = true;
    $('rbPos').textContent = s.position.length ? `${s.position.join(' ; ')} pas` : '—';
    $('rbDeg').textContent = s.degrees.length
      ? s.degrees.map((d) => `${d.toFixed(2)}°`).join(' ; ')
      : '—';
    $('rbMotors').textContent = s.motors ? 'sous tension' : 'relâchés';
    $('rbMotors').className = s.motors ? 'v ok' : 'v dim';

    const moving = Boolean(s.busy);
    for (const el of document.querySelectorAll('#robot .idleOnly')) {
      el.disabled = moving;
    }
    // Après la boucle : `can_run` est plus exigeant que « au repos »
    // (il demande READY, donc une origine posée), et la boucle
    // rouvrirait le bouton dès que le robot s'arrête, READY ou pas.
    $('rbRun').disabled = !s.can_run || !this.canPlan;
    if (!moving) $('rbProgress').hidden = true;
  }

  setProgress(msg) {
    const bar = $('rbProgress');
    bar.hidden = false;
    const pct = msg.total ? (100 * msg.sent) / msg.total : 0;
    bar.innerHTML =
      `<div class="kv"><span class="k">${msg.phase}</span>`
      + `<span class="v">${msg.sent} / ${msg.total} segments</span></div>`
      + `<div class="bar"><i style="width:${pct.toFixed(1)}%"></i></div>`;
  }

  setReport(msg) {
    $('rbProgress').hidden = true;
    const rows = [];
    const kv = (k, v, cls = '') =>
      rows.push(`<div class="kv"><span class="k">${k}</span><span class="v ${cls}">${v}</span></div>`);

    kv(msg.aborted ? 'ARRÊTÉ' : 'terminé', `${msg.segments} segments`,
      msg.aborted ? 'bad' : 'ok');
    kv('durée réelle', `${msg.wall_duration.toFixed(3)} s`);
    kv('écart sur l\'annonce', `${msg.timing_error_ms >= 0 ? '+' : ''}${msg.timing_error_ms} ms`);
    kv('buffer, au plus creux', `${(100 * msg.min_occupancy).toFixed(0)} %`,
      msg.min_occupancy < 0.5 ? 'warn' : '');
    if (msg.crc_errors) kv('erreurs de CRC', String(msg.crc_errors), 'bad');
    kv('état', msg.end_state, msg.end_state === 'ALARM' ? 'bad' : '');
    if (msg.expected) {
      kv('position', msg.conforme ? 'conforme à la commande' : 'ÉCART',
        msg.conforme ? 'ok' : 'bad');
    }
    // En boucle ouverte, « conforme » ne veut dire que « le firmware a
    // compté ce qu'on lui a demandé ». Personne ne mesure l'arbre.
    rows.push('<div class="note">Position COMMANDÉE : en boucle ouverte, seul '
      + "un retour au repère dira si les moteurs ont vraiment suivi.</div>");

    $('rbReport').innerHTML = rows.join('');
  }
}
