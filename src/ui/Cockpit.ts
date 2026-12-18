import type { PadName } from '../sim/config';
import type { FlightEvent } from '../sim/FlightRecorder';
import type { FlightMode } from '../sim/DroneAutopilot';
import type { Simulation } from '../sim/Simulation';
import mujoco from '../../ml/mujoco-results.json';
import training from '../../ml/results.json';
import { AltitudeChart } from '../view/AltitudeChart';
import { MiniMap } from '../view/MiniMap';
import type { SceneView } from '../view/SceneView';
import { FlightGuide } from './FlightGuide';
import { InputController } from './InputController';
import { KEY_GROUPS } from './keymap';

const MODE_NAMES: Record<FlightMode, string> = {
  LANDED: 'On the ground', TAKEOFF: 'Taking off', HOVER: 'Hovering', MANUAL: 'Manual flight', SCANNING: 'Scanning',
  GOTO_TARGET: 'Flying the route', AUTOLAND: 'Landing on the pad', LANDING: 'Landing', MOTORS_CUT: 'Motors off',
};

const PAD_KEYS: Record<string, PadName> = { Digit1: 'Pad 1', Digit2: 'Pad 2', Digit3: 'Pad 3', Digit4: 'Pad 4', Digit5: 'Pad 5', KeyH: 'Home' };
/** Keys that leave a running demo playing. */
const PASSIVE = new Set(['KeyV']);

const $ = <T extends HTMLElement>(selector: string): T => document.querySelector<T>(selector)!;

/** Everything around the 3D view: panels, messages and key handling. */
export class Cockpit {
  readonly input: InputController;
  private readonly guide = new FlightGuide();
  private readonly map: MiniMap;
  private readonly chart = new AltitudeChart($('#chart'));
  private readonly telemetry = new Map<string, HTMLElement>();
  private readonly stackRows = new Map<string, HTMLElement>();
  private litKeys = '';

  constructor(private readonly sim: Simulation, private readonly view: SceneView) {
    this.buildControls();
    this.buildTelemetry();
    this.buildStack();
    this.input = new InputController((code) => this.press(code), (sticks) => {
      if (Object.values(sticks).some(Boolean)) {
        this.takeOver();
        if (sim.autopilot.mode === 'LANDED') this.toast('Press L to take off first.', 'warn');
      }
      sim.autopilot.setInput(sticks);
    });
    document.querySelectorAll<HTMLButtonElement>('button[data-key]').forEach((b) => this.input.bind(b));
    this.map = new MiniMap($('#map'), (pad) => { this.takeOver(); sim.autopilot.cmdGoto(pad); });
    sim.recorder.onEvent((e) => { this.guide.notice(e.event); this.toast(e.message, e.tone); });
    view.onCameraChange = () => this.refresh();
    document.querySelectorAll<HTMLButtonElement>('[data-tab]').forEach((b) => b.addEventListener('click', () => this.openTab(b.dataset.tab!)));
    this.openTab('controls');
    this.showResults();
    this.refresh();
  }

  startDemo(): void {
    this.sim.startDemo();
    this.view.clearTrail();
    this.view.setCamera('Chase');
    $('#toasts').replaceChildren();
  }

  /** Called about ten times a second. */
  refresh(): void {
    const { autopilot: drone, sensors, demo } = this.sim;
    const s = drone.state;
    $('#mode').textContent = demo.running ? `Demo: ${MODE_NAMES[drone.mode].toLowerCase()}` : MODE_NAMES[drone.mode];
    document.body.dataset.mode = drone.mode;

    const advice = this.guide.advise(drone);
    const text = demo.running ? demo.caption : advice.text;
    if ($('#advice').textContent !== text) $('#advice').textContent = text;
    this.light(demo.running ? [] : advice.keys);

    const set = (name: string, value: string) => { this.telemetry.get(name)!.textContent = value; };
    set('Height', `${(drone.mode === 'LANDED' ? 0 : Math.max(0, drone.heightAboveGround)).toFixed(2)} m`);
    set('Speed', `${Math.hypot(s.vx, s.vy).toFixed(1)} m/s`);
    set('Facing', `${((90 - (s.yaw * 180) / Math.PI + 360) % 360).toFixed(0)}°`);
    set('Position', `${s.x.toFixed(1)}, ${s.y.toFixed(1)}`);
    set('Ahead', sensors.frontDistance > 9.5 ? 'clear' : `${sensors.frontDistance.toFixed(1)} m`);
    set('Replans', String(drone.replans));

    $('#explored').textContent = `${Math.round(drone.scanner.exploredFraction * 100)}% seen`;
    const { lastPlan: a, comparison: b } = drone;
    const n = drone.neuralStats;
    const offGoal = drone.decision ? Math.round((Math.abs(Math.atan2(Math.sin(drone.decision.heading - drone.decision.goalBearing), Math.cos(drone.decision.heading - drone.decision.goalBearing))) * 180) / Math.PI) : 0;
    $('#plan').textContent = drone.neuralLeg
      ? `Neural network steering ${offGoal}° off the straight line. ${n.decisions} decisions, ${n.corrections} adjusted by the safety check.`
      : a && b && a.path
      ? `${a.planner} checked ${a.expanded.toLocaleString('en')} cells. ${b.planner} would check ${b.expanded.toLocaleString('en')} for the same route cost.`
      : `Planner: ${drone.planner.name}. Plan a route to see how much of the map it searches.`;

    // A replan takes a single physics step, so keep it on screen long enough to be seen.
    const justRan = drone.behaviors.behaviors.find((b) => {
      const ago = drone.world.time - (drone.behaviors.lastRun.get(b.name) ?? -Infinity);
      return b.priority >= 3 && ago >= 0 && ago < 0.6;
    });
    const shown = (justRan ?? drone.behaviors.active)?.name ?? 'idle';
    this.stackRows.forEach((row, name) => row.classList.toggle('active', name === shown));

    const cm = (v: number) => `${(v * 100).toFixed(1)}`;
    const A = sensors.altitudeError;
    const P = sensors.positionError;
    $('#accuracy tbody').innerHTML =
      `<tr><th>Height, cm</th><td>${cm(A.raw.rmse)}</td><td>${cm(A.ema.rmse)}</td><td>${cm(A.complementary.rmse)}</td><td>${cm(A.kalman.rmse)}</td></tr>`
      + `<tr><th>Position, cm</th><td>${cm(P.raw.rmse)}</td><td>${cm(P.ema.rmse)}</td><td>n/a</td><td>${cm(P.kalman.rmse)}</td></tr>`;

    this.status('KeyR', drone.obstacles.randomSpawning ? 'on' : 'off');
    this.status('KeyP', drone.planner.name);
    this.status('KeyB', drone.pilot === 'neural' ? 'Neural' : 'Route');
    this.status('KeyV', this.view.cameraMode);
    this.map.draw(drone);
    this.chart.draw(sensors.history);
  }

  toast(message: string, tone: FlightEvent['tone']): void {
    const list = $('#toasts');
    if (list.lastElementChild?.textContent === message) list.lastElementChild.remove();
    const item = document.createElement('li');
    item.textContent = message;
    item.dataset.tone = tone;
    list.append(item);
    while (list.children.length > 3) list.firstElementChild!.remove();
    setTimeout(() => item.remove(), 5000);
  }

  private press(code: string): void {
    const drone = this.sim.autopilot;
    if (!PASSIVE.has(code)) this.takeOver();
    if (PAD_KEYS[code]) return drone.cmdGoto(PAD_KEYS[code]);
    switch (code) {
      case 'KeyL': return drone.cmdTakeoffOrLand();
      case 'Space': return drone.cmdStop();
      case 'KeyK': return drone.cmdKill();
      case 'KeyC': return drone.cmdScan();
      case 'KeyS': return drone.cmdToggleRoute();
      case 'KeyO': return drone.cmdSpawnObstacle();
      case 'KeyR': return drone.cmdToggleRandomObstacles();
      case 'KeyP': return drone.cmdTogglePlanner();
      case 'KeyB': return drone.cmdTogglePilot();
      case 'KeyV': return this.view.nextCamera();
      case 'KeyN': return this.startDemo();
      case 'KeyT':
        this.sim.reset();
        this.view.clearTrail();
        this.view.setCamera('Chase');
        return this.toast('Back at the start.', 'info');
    }
  }

  /** Any flight key during the demo gives the visitor control. */
  private takeOver(): void {
    if (!this.sim.demo.running) return;
    this.sim.demo.stop();
    this.toast('Demo stopped. You have control.', 'good');
  }

  private light(keys: string[]): void {
    const signature = keys.join();
    if (signature === this.litKeys) return;
    this.litKeys = signature;
    document.querySelectorAll<HTMLElement>('#controls [data-key]').forEach((b) => b.classList.toggle('next', keys.includes(b.dataset.key!)));
  }

  private status(code: string, text: string): void {
    const el = $(`#controls [data-key="${code}"] .status`);
    if (el.textContent !== text) el.textContent = text;
  }

  private openTab(name: string): void {
    $('#app').dataset.tab = name;
    document.querySelectorAll<HTMLElement>('[data-tab]').forEach((b) => { if (b.tagName === 'BUTTON') b.setAttribute('aria-pressed', String(b.dataset.tab === name)); });
    this.refresh();
  }

  /** Numbers on the About page come straight from the evaluation files, so they cannot go stale. */
  private showResults(): void {
    const percent = (v: number) => `${(v * 100).toFixed(1)}%`;
    const { neural, route } = mujoco;
    $('#ml-results').textContent = `The network has ${training.parameters.toLocaleString('en')} parameters and learned from ${training.training_samples.toLocaleString('en')} decisions on random arenas, never on this one. `
      + `On ${training.test_flights} unseen arenas it finished ${percent(training.neural.success)} of flights with no route to guide it, against ${percent(training.straight_line.success)} for flying straight with the same safety check. `
      + `In this arena, with an obstacle dropped on every route, it reached the pad on ${neural.arrived} of ${neural.routes} routes, and got stuck and handed back to A* on ${neural.routesWithAStarTakeover}. Following the A* route alone reached ${route.arrived} of ${route.routes}. Neither passed over an obstacle.`;
  }

  private buildControls(): void {
    $('#controls').innerHTML = KEY_GROUPS.map((g) => `<section class="${g.layout}"><h2>${g.title}</h2><div>${g.keys.map((key) =>
      `<button type="button" data-key="${key.code}" title="${key.help}" aria-label="${key.label}"><kbd>${key.cap}</kbd><span>${key.label}</span>${['KeyR', 'KeyP', 'KeyB', 'KeyV'].includes(key.code) ? '<em class="status"></em>' : ''}</button>`).join('')}</div></section>`).join('');
    $('#key-table tbody').innerHTML = KEY_GROUPS.flatMap((g) => g.keys).map((key) => `<tr><td><kbd>${key.cap}</kbd></td><td>${key.help}</td></tr>`).join('');
  }

  private buildTelemetry(): void {
    for (const name of ['Height', 'Speed', 'Facing', 'Position', 'Ahead', 'Replans']) {
      const item = document.createElement('div');
      item.innerHTML = `<dt>${name}</dt><dd></dd>`;
      $('#telemetry').append(item);
      this.telemetry.set(name, item.querySelector('dd')!);
    }
  }

  private buildStack(): void {
    const add = (id: string, label: string) => {
      const row = document.createElement('li');
      row.textContent = label;
      $('#stack').append(row);
      this.stackRows.set(id, row);
    };
    this.sim.autopilot.behaviors.behaviors.forEach((b) => add(b.name, b.name));
    add('idle', 'Idle on the ground');
  }
}
