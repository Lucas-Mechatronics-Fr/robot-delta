/**
 * Le point d'entrée du viewer : il branche les modules les uns aux
 * autres et ne calcule rien lui-même.
 *
 * Le sens de circulation, qui est celui de toute l'architecture :
 *
 *     saisie → set_waypoints → Python planifie → trajectory → écran
 *
 * Le viewer n'envoie jamais de trajectoire, seulement des intentions
 * (doc 04). Tout ce qui s'affiche ici — pose, vitesse, temps de cycle,
 * cause du bridage — vient du même objet `Trajectory` que
 * `motion/stepgen.py` convertira en pas moteur. C'est ce qui donne son
 * sens à « ce que tu vois est ce que le robot fera ».
 *
 * Depuis la tâche 14.6 la phrase se termine sur la machine : le panneau
 * robot envoie `robot_cmd` et le serveur convertit la DERNIÈRE
 * trajectoire affichée. Pas de second chemin, pas de recalcul au clic —
 * l'écran et l'axe moteur partent du même objet.
 */

import { Stage } from './scene.js';
import { Link, debounce } from './ws.js';
import { DeltaPreview } from './kinematics-preview.js';
import { RobotModel } from './robot-model.js';
import { WorkspaceView } from './workspace-view.js';
import { PathTube } from './path-tube.js';
import { Playback } from './playback.js';
import { Waypoints } from './waypoints.js';
import { Readout } from './readout.js';
import { RobotPanel } from './robot-panel.js';
import { Chart, legend } from './charts.js';

const $ = (id) => document.getElementById(id);

const stage = new Stage($('view'));
const workspaceView = new WorkspaceView();
const tube = new PathTube();
const playback = new Playback();

stage.add(workspaceView.group);
stage.add(tube.group);

let config = null;
let preview = null;
let robot = null;
let scrubbing = false;

// Le mouvement du robot réel, quand il y en a un.
//
// `live` ne sert QUE pour l'approche : elle n'est pas à l'écran, le
// serveur en envoie donc le chemin. La trajectoire, elle, est déjà
// affichée — on la rejoue avec `playback`, et le serveur ne donne que
// le tempo. C'est la même règle que partout ici : un seul objet entre
// le plan et l'écran, sinon les deux finissent par diverger.
let live = null;
let following = null;
let userScale = 1;

const link = new Link(onMessage, (up) => {
  const el = $('link');
  el.className = up ? 'up' : 'down';
  el.textContent = up ? 'serveur connecté' : 'serveur perdu — reconnexion…';
});

const pushWaypoints = debounce(() => {
  link.send({ type: 'set_waypoints', waypoints: waypoints.list });
}, 220);

const waypoints = new Waypoints({ tbody: $('wpBody'), onChange: pushWaypoints });
stage.add(waypoints.group);

const readout = new Readout({
  root: $('readout'),
  params: $('params'),
  message: $('msg'),
  onParam: (path, value) => link.send({ type: 'set_param', path, value }),
});

const robotPanel = new RobotPanel(
  (msg) => link.send(msg),
  (level, text) => readout.showMessage(level, text),
);

const chartAngles = new Chart($('chartAngles'), { unit: '°' });
const chartSpeeds = new Chart($('chartSpeeds'), { unit: '°/s' });

// ---------------------------------------------------------------- messages

function onMessage(msg) {
  switch (msg.type) {
    case 'config': return onConfig(msg);
    case 'workspace': return workspaceView.update(msg);
    case 'assets': return onAssets(msg);
    case 'trajectory': return onTrajectory(msg);
    case 'plan_error': return onPlanError(msg);
    case 'notice': return readout.showMessage(
      msg.level === 'error' ? 'err' : msg.level === 'warn' ? 'warn' : 'info',
      msg.message,
    );
    case 'robot_state': return robotPanel.setState(msg);
    case 'robot_motion': return onMotion(msg);
    case 'robot_playhead': return (live || playback).follow(msg.t);
    case 'robot_motion_end': return onMotionEnd(msg);
    case 'robot_ports': return robotPanel.setPorts(msg);
    case 'robot_progress': return robotPanel.setProgress(msg);
    case 'robot_report': return robotPanel.setReport(msg);
    default: console.warn('message inconnu', msg);
  }
}

function onConfig(msg) {
  const geometryChanged = !config
    || JSON.stringify(config.geometry) !== JSON.stringify(msg.geometry)
    || JSON.stringify(config.axes) !== JSON.stringify(msg.axes)
    || config.workspace.angle_margin !== msg.workspace.angle_margin;

  config = msg;
  $('robotName').textContent = msg.name;
  $('robotRev').textContent = `révision ${msg.revision} · ${msg.axes.map((a) => a.name).join(' · ')}`;
  $('legendText').textContent = `0 → ${msg.limits.cartesian_speed_max.toFixed(0)} mm/s (plafond cartésien)`;
  $('keysAngles').innerHTML = legend(msg.axes.map((a) => a.name));
  $('keysSpeeds').innerHTML = legend(msg.axes.map((a) => a.name));

  if (geometryChanged) {
    preview = new DeltaPreview(msg.geometry, msg.axes, msg.workspace.angle_margin);
    if (robot) stage.scene.remove(robot.group);
    robot = new RobotModel(preview);
    stage.add(robot.group);
    waypoints.setKinematics(preview);
  }

  waypoints.setList(msg.waypoints);
  readout.setConfig(msg);
}

function onAssets(msg) {
  if (!msg.enabled) return; // mode procédural : c'est le cas normal aujourd'hui
  readout.showMessage(
    'info',
    `assets.enabled est vrai (${msg.path}), mais le chargement GLTF est l'étape 6 `
    + 'du plan de migration. Le robot reste dessiné en mode procédural.',
  );
}

function onTrajectory(msg) {
  // Replanifier pendant que la machine exécute : l'écran ne montre plus
  // ce qui tourne. Le mouvement n'est pas interrompu pour autant — le
  // robot exécute des pas déjà calculés, que rien ici ne peut changer.
  if (following && Math.abs(msg.duration - playback.duration) > 0.01) {
    readout.showMessage('warn',
      "les points ont changé pendant l'exécution : l'écran ne montre plus "
      + 'la trajectoire que la machine est en train de parcourir.');
  }
  waypoints.setServerError(null);
  readout.setPlan(msg);
  robotPanel.setPlan(msg);
  playback.setTrajectory(msg);

  const vmax = config ? config.limits.cartesian_speed_max : Math.max(...msg.speeds);
  tube.update(msg.points, msg.speeds, vmax);

  const axes = config ? config.axes : [];
  const guides = [];
  if (axes.length) {
    guides.push({ value: axes[0].angle_max, label: `butée ${axes[0].angle_max}°` });
    guides.push({ value: axes[0].angle_min, label: `butée ${axes[0].angle_min}°` });
  }
  chartAngles.setData(msg.times, transpose(msg.thetas_deg), guides);

  const vlim = config ? config.limits.joint_speed_max : null;
  chartSpeeds.setData(
    msg.times,
    transpose(msg.joint_speeds_deg),
    vlim ? [
      { value: vlim, label: `${vlim} °/s` },
      { value: -vlim, label: `−${vlim} °/s` },
    ] : [],
  );
}

function onPlanError(msg) {
  readout.setError(msg.message);
  // Le bouton « envoyer » se ferme en même temps que la trajectoire
  // disparaît de l'écran : il n'y a plus rien à envoyer qui soit
  // affiché, et envoyer ce qui n'est plus montré est exactement la
  // promesse qu'on essaie de tenir.
  robotPanel.setPlan(null);
  waypoints.setServerError(msg.index === null ? null : { index: msg.index, message: msg.message });
}

// ------------------------------------------------------- suivi du robot

/**
 * Un mouvement commence sur la machine : l'écran se met à le suivre.
 *
 * L'horloge de référence est celle du PC, qui est aussi celle qui
 * alimente le port série. Ce n'est donc pas une animation lancée « à
 * peu près en même temps » : c'est la même horloge, recalée quinze fois
 * par seconde. Ce qui sépare encore l'écran du bras, c'est l'exécution
 * dans le firmware — mesurée à la tâche 8.4 : **un décalage FIXE
 * d'environ 62 ms, sans dérive**, de 0,2 à 3,2 s de trajectoire. Soit
 * une image et demie. On ne le corrige pas : compenser un chiffre
 * mesuré une fois sur une seule machine ferait mentir l'affichage le
 * jour où il changerait.
 */
function onMotion(msg) {
  following = msg.phase;
  $('playBtn').disabled = true;
  $('playBtn').textContent = '⏱ suit le robot';
  // La réglette de position aussi : la tirer pendant que la machine
  // bouge mettrait l'écran ailleurs que le bras, ce qui est exactement
  // ce qu'on cherche à éviter.
  $('scrub').disabled = true;

  if (msg.samples) {
    // L'approche : pas à l'écran, donc le serveur l'envoie.
    live = new Playback();
    live.setTrajectory(approachAsTrajectory(msg));
    live.loop = false;
    live.setScale(1);
    live.follow(0);
    return;
  }

  live = null;
  // Garde : l'écran doit montrer CE QUI TOURNE. Le serveur envoie la
  // durée du programme et son échelle ; leur produit doit retomber sur
  // la durée affichée. Si quelqu'un a déplacé un point entre le clic et
  // le départ, l'écran rejouerait autre chose que la machine — mieux
  // vaut le dire que d'animer un mensonge bien synchronisé.
  const attendue = msg.duration * msg.speed;
  if (Math.abs(attendue - playback.duration) > 0.01) {
    readout.showMessage('warn',
      `l'écran montre une trajectoire de ${playback.duration.toFixed(3)} s, la machine `
      + `en exécute une de ${attendue.toFixed(3)} s : l'animation ne représente pas `
      + `ce qui tourne.`);
  }
  playback.loop = false;
  playback.setScale(msg.speed);
  playback.follow(0);
}

function onMotionEnd(msg) {
  if (msg.phase === following) {
    following = null;
    live = null;
    playback.pause();
    playback.loop = true;
    playback.setScale(userScale);
    $('playBtn').disabled = false;
    $('playBtn').textContent = '▶ lecture';
    $('scrub').disabled = false;
  }
}

/** Le chemin d'approche, mis dans la forme qu'attend `Playback`. */
function approachAsTrajectory(msg) {
  const e = msg.samples;
  const zeros = e.times.map(() => 0);
  return {
    duration: msg.duration,
    times: e.times,
    points: e.points,
    thetas_deg: e.thetas_deg,
    speeds: zeros,
    joint_speeds_deg: e.thetas_deg.map(() => [0, 0, 0]),
    // L'approche n'a pas de courbe de limites : rien ne la « bride » au
    // sens du planificateur, c'est un point-à-point articulaire.
    limits: { s: [0], binding: [-1] },
  };
}

// ---------------------------------------------------------------- rendu

let lastChartDraw = 0;

stage.onFrame((now) => {
  // `live` pendant l'approche, `playback` le reste du temps. Sans ça, le
  // robot dessiné sauterait d'un bond au départ de la trajectoire
  // pendant que le vrai bras, lui, y va en une seconde.
  const source = live || playback;
  source.update(now);
  const sample = source.sampleAt(source.t);
  if (!sample || !robot) return;

  robot.setPose(sample.point, sample.thetas);
  robot.highlight(sample.bindingAxis >= 0 ? sample.bindingAxis : -1);

  $('hudTime').textContent = following
    ? `${source.t.toFixed(3)} s · ${following}`
    : `${source.t.toFixed(3)} s`;
  $('hudPose').textContent =
    `${sample.point.map((v) => v.toFixed(1)).join(' ; ')} mm · ${sample.speed.toFixed(0)} mm/s`;
  $('hudBind').textContent = bindingLabel(sample.bindingAxis);
  $('clock').textContent = `${playback.t.toFixed(3)} / ${playback.duration.toFixed(3)} s`;
  if (!scrubbing && playback.duration > 0) {
    $('scrub').value = String(Math.round((playback.t / playback.duration) * 1000));
  }

  // Les graphes n'ont pas besoin de 60 im/s : la tête de lecture est
  // parfaitement lisible à 30, et ça laisse le GPU à la scène 3D.
  if (now - lastChartDraw > 33) {
    lastChartDraw = now;
    chartAngles.setPlayhead(playback.t);
    chartSpeeds.setPlayhead(playback.t);
  }
});

function bindingLabel(code) {
  if (!config) return '';
  if (code >= 0) return `bridé par ${config.axes[code].name}`;
  if (code === -1) return `bridé par le plafond cartésien (${config.limits.cartesian_speed_max.toFixed(0)} mm/s)`;
  if (code === -2) return 'bridé par la courbure (arrondi de coin)';
  if (code === -3) return 'arrêt imposé';
  return '';
}

function transpose(rows) {
  if (!rows.length) return [];
  return rows[0].map((_, k) => rows.map((row) => row[k]));
}

// ---------------------------------------------------------------- commandes

$('playBtn').addEventListener('click', () => {
  playback.toggle();
  $('playBtn').textContent = playback.playing ? '❚❚ pause' : '▶ lecture';
});

$('scrub').addEventListener('pointerdown', () => { scrubbing = true; });
$('scrub').addEventListener('pointerup', () => { scrubbing = false; });
$('scrub').addEventListener('input', (ev) => {
  playback.seek((Number(ev.target.value) / 1000) * playback.duration);
});

$('speedScale').addEventListener('input', (ev) => {
  const v = Number(ev.target.value);
  userScale = v;
  // Pendant un mouvement, l'échelle appartient au robot : la réglette
  // est un facteur d'OBSERVATION, et l'observation doit suivre la
  // machine. Le réglage est mémorisé et reprend à la fin.
  if (!following) playback.setScale(v);
  $('speedLabel').textContent = `${v.toFixed(1).replace('.', ',')}×`;
});

$('addWp').addEventListener('click', () => waypoints.add());

$('exportWp').addEventListener('click', () => {
  const blob = new Blob([waypoints.toJSON()], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'waypoints.json';
  a.click();
  URL.revokeObjectURL(a.href);
});

$('importWp').addEventListener('click', () => $('importFile').click());
$('importFile').addEventListener('change', async (ev) => {
  const file = ev.target.files[0];
  if (!file) return;
  try {
    waypoints.fromJSON(await file.text());
  } catch (err) {
    readout.showMessage('err', `import refusé : ${err.message}`);
  }
  ev.target.value = '';
});

document.addEventListener('keydown', (ev) => {
  if (ev.code === 'Space' && ev.target.tagName !== 'INPUT') {
    ev.preventDefault();
    $('playBtn').click();
  }
});
