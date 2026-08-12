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
  waypoints.setServerError(null);
  readout.setPlan(msg);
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
  waypoints.setServerError(msg.index === null ? null : { index: msg.index, message: msg.message });
}

// ---------------------------------------------------------------- rendu

let lastChartDraw = 0;

stage.onFrame((now) => {
  playback.update(now);
  const sample = playback.sampleAt(playback.t);
  if (!sample || !robot) return;

  robot.setPose(sample.point, sample.thetas);
  robot.highlight(sample.bindingAxis >= 0 ? sample.bindingAxis : -1);

  $('hudTime').textContent = `${playback.t.toFixed(3)} s`;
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
  playback.setScale(v);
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
