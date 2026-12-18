import { FLIGHT, PADS, clamp, padByName, type PadName } from './config';
import { BehaviorManager } from './behaviors/BehaviorManager';
import { EmergencyLandingBehavior } from './behaviors/EmergencyLandingBehavior';
import { KillSwitchBehavior } from './behaviors/KillSwitchBehavior';
import { ManualControlBehavior } from './behaviors/ManualControlBehavior';
import { NeuralNavigationBehavior } from './behaviors/NeuralNavigationBehavior';
import { NavigationBehavior } from './behaviors/NavigationBehavior';
import { ObstacleAvoidanceBehavior } from './behaviors/ObstacleAvoidanceBehavior';
import { TerrainScanningBehavior } from './behaviors/TerrainScanningBehavior';
import { DronePhysicsController } from './DronePhysicsController';
import { DynamicObstacleManager } from './DynamicObstacleManager';
import type { FlightEvent, FlightRecorder } from './FlightRecorder';
import type { DroneState, MujocoWorld } from './MujocoWorld';
import type { PilotDecision } from './ml/NeuralPilot';
import { OCCUPIED, OccupancyGrid } from './OccupancyGrid';
import { AStarPlanner, DijkstraPlanner, type PathPlanner, type PlanResult } from './PathPlanner';
import { TerrainScanner } from './TerrainScanner';

export type FlightMode =
  | 'LANDED' | 'TAKEOFF' | 'HOVER' | 'MANUAL' | 'SCANNING'
  | 'GOTO_TARGET' | 'AUTOLAND' | 'LANDING' | 'MOTORS_CUT';

/** Stick positions from the pilot, each between -1 and 1. */
export interface ManualInput { forward: number; left: number; up: number; turn: number }

export const NO_INPUT: Readonly<ManualInput> = { forward: 0, left: 0, up: 0, turn: 0 };

/**
 * The flight computer. It owns the state machine, the discovered map, the route planner and the
 * behaviour stack, and exposes one command method per key on the keyboard.
 */
export class DroneAutopilot {
  mode: FlightMode = 'LANDED';
  currentPad: PadName | null = 'Home';
  targetPad: PadName | null = null;
  path: { x: number; y: number }[] = [];
  pathIndex = 0;
  /** True while the route is switched on and the drone may follow it. */
  routeActive = false;
  pathBlocked = false;
  killRequested = false;
  input: ManualInput = { ...NO_INPUT };

  /** Height above the ground the drone is asked to keep. */
  altitude: number = FLIGHT.hoverHeight;
  hold = { x: 0, y: 0, yaw: 0 };
  scanAngle = 0;
  replans = 0;
  lastPlan: PlanResult | null = null;
  comparison: PlanResult | null = null;

  readonly physics: DronePhysicsController;
  readonly truth: OccupancyGrid;
  readonly obstacles: DynamicObstacleManager;
  readonly behaviors: BehaviorManager;
  scanner: TerrainScanner;

  /** Who flies the next leg: the planned A* or Dijkstra route, or the trained network. */
  pilot: 'route' | 'neural' = 'route';
  /** True while the network is flying the current leg. */
  neuralLeg = false;
  decision: PilotDecision | null = null;
  neuralStats = { decisions: 0, corrections: 0, takeovers: 0 };
  touchdownAt: number | null = null;
  private readonly neural = new NeuralNavigationBehavior();
  state: DroneState;

  private readonly planners: PathPlanner[] = [new AStarPlanner(), new DijkstraPlanner()];
  private plannerIndex = 0;
  private steps = 0;
  private verticalSetpoint = 0;
  private refinedAt = -Infinity;
  private refinedVersion = -1;

  constructor(readonly world: MujocoWorld, readonly recorder: FlightRecorder, random: () => number) {
    this.physics = new DronePhysicsController(world);
    this.truth = OccupancyGrid.fromWorld(world);
    this.obstacles = new DynamicObstacleManager(world, this.truth, random);
    this.scanner = new TerrainScanner(this.truth);
    this.behaviors = new BehaviorManager([
      new KillSwitchBehavior(),
      new EmergencyLandingBehavior(),
      new ObstacleAvoidanceBehavior(),
      new ManualControlBehavior(),
      this.neural,
      new NavigationBehavior(),
      new TerrainScanningBehavior(),
    ]);
    this.state = world.droneState();
  }

  get planner(): PathPlanner { return this.planners[this.plannerIndex]; }
  get airborne(): boolean { return this.mode !== 'LANDED' && this.mode !== 'MOTORS_CUT'; }
  get heightAboveGround(): number { return this.state.z - this.world.terrainHeight(this.state.x, this.state.y); }
  get hasRoute(): boolean { return this.path.length > 0 && this.targetPad !== null; }

  step(): void {
    this.steps++;
    this.state = this.world.droneState();
    const { x, y, yaw } = this.state;

    // The scanner runs at 50 Hz; the rest of the loop at the full 200 Hz physics rate.
    if (this.steps % 4 === 0) {
      this.scanner.update(x, y, yaw);
      if (this.mode === 'GOTO_TARGET') {
        // The network reacts to obstacles by itself. Its A* route is kept fresh as a fallback.
        if (this.routeIsBlocked() && !this.neuralLeg) this.pathBlocked = true;
        else this.refineRoute();
      }
    }
    this.obstacles.step(this.world.timestep, () => this.cmdSpawnObstacle());
    this.behaviors.step(this);
    if (this.steps % 20 === 0) this.track();
  }

  reset(): void {
    this.obstacles.randomSpawning = false;
    this.obstacles.clear();
    this.world.reset();
    this.scanner = new TerrainScanner(this.truth);
    this.physics.reset();
    this.mode = 'LANDED';
    this.currentPad = 'Home';
    this.killRequested = false;
    this.input = { ...NO_INPUT };
    this.altitude = FLIGHT.hoverHeight;
    this.replans = 0;
    this.pilot = 'route';
    this.neuralStats = { decisions: 0, corrections: 0, takeovers: 0 };
    this.lastPlan = this.comparison = null;
    this.refinedAt = -Infinity;
    this.clearRoute();
    this.recorder.clear();
    this.behaviors.lastRun.clear();
    this.state = this.world.droneState();
  }

  // ---------------------------------------------------------------- commands

  /** L */
  cmdTakeoffOrLand(): void {
    if (this.mode === 'LANDED') this.takeoff();
    else if (this.mode === 'MOTORS_CUT') this.notify('NOT_READY', 'Wait for the drone to come to rest.', 'warn');
    else if (this.mode === 'LANDING' || this.mode === 'AUTOLAND') this.notify('ALREADY_LANDING', 'Already landing.', 'info');
    else {
      this.clearRoute();
      this.enter('LANDING');
      this.notify('LAND_CMD', 'Landing right here.', 'info');
    }
  }

  /** Space */
  cmdStop(): void {
    if (!this.airborne) return this.notify('IDLE', 'The drone is already on the ground.', 'info');
    this.clearRoute();
    this.altitude = clamp(this.heightAboveGround, FLIGHT.minAltitude, FLIGHT.maxAltitude);
    this.enter('HOVER');
    this.notify('STOP', 'Stopped. Holding position.', 'info');
  }

  /** C */
  cmdScan(): void {
    if (this.mode === 'MANUAL') this.enter('HOVER');
    if (this.mode !== 'HOVER') {
      return this.notify('SCAN_REFUSED', this.mode === 'LANDED' ? 'Take off first, then scan.' : 'The drone must be hovering to scan.', 'warn');
    }
    this.enter('SCANNING');
    this.scanAngle = 0;
    this.notify('SCAN_START', 'Scanning: one full turn.', 'info');
  }

  /** 1 to 5, H */
  cmdGoto(name: PadName): void {
    if (!(['LANDED', 'HOVER', 'MANUAL', 'GOTO_TARGET'] as FlightMode[]).includes(this.mode)) {
      return this.notify('GOTO_REFUSED', 'Finish the current manoeuvre before choosing a pad.', 'warn');
    }
    if (this.mode === 'LANDED' && this.currentPad === name) {
      return this.notify('ALREADY_THERE', `The drone is already on ${name}. Pick another pad.`, 'warn');
    }
    if (this.mode === 'GOTO_TARGET' && this.targetPad === name) return;
    if (this.mode === 'GOTO_TARGET' || this.mode === 'MANUAL') this.enter('HOVER');
    this.routeActive = false;
    if (!this.planRoute(name)) {
      this.clearRoute();
      return this.notify('NO_ROUTE', `No clear route to ${name}.`, 'warn', name);
    }
    this.notify('ROUTE_PLANNED', `Route to ${name} ready. Press S to fly it.`, 'good', name);
  }

  /** S */
  cmdToggleRoute(): void {
    if (!this.hasRoute) return this.notify('NO_ROUTE', 'Choose a pad first (1 to 5, or H).', 'warn');
    if (this.routeActive && (this.mode === 'GOTO_TARGET' || this.mode === 'TAKEOFF')) {
      this.routeActive = false;
      this.enter('HOVER');
      return this.notify('ROUTE_PAUSED', 'Route paused. Press S to continue.', 'info', this.targetPad!);
    }
    if (this.mode === 'LANDED') {
      this.routeActive = true;
      this.takeoff();
    } else if (this.mode === 'TAKEOFF') {
      this.routeActive = true;
    } else if (this.mode === 'HOVER' || this.mode === 'MANUAL') {
      this.startRoute();
    } else this.notify('ROUTE_REFUSED', 'Finish the current manoeuvre first.', 'warn');
  }

  /** O */
  cmdSpawnObstacle(): void {
    const following = this.mode === 'GOTO_TARGET' && this.routeActive;
    // The network does not follow the route, so its obstacle lands straight ahead of the drone.
    const { x, y } = this.state;
    const a = this.decision?.heading ?? 0;
    const ahead = this.neuralLeg
      ? [1.3, 1.6, 1.9, 2.2, 2.5, 2.8].map((r) => ({ x: x + r * Math.cos(a), y: y + r * Math.sin(a) }))
      : this.path.slice(this.pathIndex);
    const leavesRoute = (ox: number, oy: number, radius: number) => this.routeExistsAround(ox, oy, radius);
    const o = following
      ? this.obstacles.spawnOnPath(ahead, this.state, leavesRoute)
      : this.obstacles.spawnRandom(this.state, leavesRoute);
    if (o) this.notify('OBSTACLE', following ? 'Obstacle dropped near the route.' : 'Obstacle added to the arena.', 'warn', '', o);
  }

  /** R */
  cmdToggleRandomObstacles(): void {
    this.obstacles.randomSpawning = !this.obstacles.randomSpawning;
    this.notify('RANDOM_OBSTACLES', this.obstacles.randomSpawning ? 'Random obstacles on, one about every 12 seconds.' : 'Random obstacles off.', 'info');
  }

  /** P */
  cmdTogglePlanner(): void {
    this.plannerIndex = 1 - this.plannerIndex;
    this.notify('PLANNER', `Planner set to ${this.planner.name} for the next route.`, 'info');
  }

  /** B */
  cmdTogglePilot(): void {
    this.pilot = this.pilot === 'route' ? 'neural' : 'route';
    this.notify('PILOT', this.pilot === 'neural'
      ? 'The neural network will steer the next flight.'
      : `The ${this.planner.name} route will be followed from the next flight.`, 'info');
  }

  /** K */
  cmdKill(): void {
    if (!this.airborne) return this.notify('IDLE', 'Motors are already off.', 'info');
    this.killRequested = true;
  }

  /** Arrow keys, Q/E, W/X */
  setInput(input: ManualInput): void {
    this.input = input;
    if (!this.hasInput) return;
    if ((['HOVER', 'GOTO_TARGET', 'SCANNING', 'AUTOLAND', 'LANDING'] as FlightMode[]).includes(this.mode)) {
      this.routeActive = false;
      this.altitude = clamp(this.heightAboveGround, FLIGHT.minAltitude, FLIGHT.maxAltitude);
      this.enter('MANUAL');
    }
  }

  get hasInput(): boolean {
    const i = this.input;
    return i.forward !== 0 || i.left !== 0 || i.up !== 0 || i.turn !== 0;
  }

  // ---------------------------------------------------------------- used by the behaviours

  enter(mode: FlightMode): void {
    this.mode = mode;
    this.hold = { x: this.state.x, y: this.state.y, yaw: this.state.yaw };
    this.verticalSetpoint = this.state.z;
    this.touchdownAt = null;
    if (mode !== 'GOTO_TARGET') { this.neuralLeg = false; this.decision = null; }
  }

  /** Moves the vertical setpoint gently towards `floor`, so the drone settles instead of dropping. */
  descendTowards(floor: number): number {
    this.verticalSetpoint = Math.max(floor, this.verticalSetpoint - FLIGHT.descentRate * this.world.timestep);
    return this.verticalSetpoint;
  }

  startRoute(): void {
    const pad = this.targetPad!;
    if (!this.planRoute(pad)) {
      this.clearRoute();
      this.enter('HOVER');
      return this.notify('NO_ROUTE', `No clear route to ${pad}.`, 'warn', pad);
    }
    this.routeActive = true;
    this.altitude = FLIGHT.hoverHeight;
    this.enter('GOTO_TARGET');
    this.neuralLeg = this.pilot === 'neural';
    if (this.neuralLeg) this.neural.begin(this);
    this.notify('GOTO_TARGET_START', this.neuralLeg ? `Neural network flying to ${pad}.` : `Flying to ${pad}.`, 'good', pad);
  }

  /** Starts the landing once the drone is above its pad. Shared by both pilots. */
  arrived(): boolean {
    const pad = padByName(this.targetPad!);
    if (Math.hypot(this.state.x - pad.x, this.state.y - pad.y) >= FLIGHT.arrivalRadius) return false;
    this.enter('AUTOLAND');
    this.notify('PAD_ARRIVED', `Arrived at ${pad.name}. Landing.`, 'good', pad.name);
    return true;
  }

  handOverToAStar(): void {
    this.neuralLeg = false;
    this.decision = null;
    this.neuralStats.takeovers++;
    this.pathBlocked = true;
    this.notify('NEURAL_TAKEOVER', `The network is stuck. ${this.planner.name} takes over.`, 'warn', this.targetPad!);
  }

  /** Plans from the drone's current position. Keeps the old path if no route exists. */
  planRoute(name: PadName, compare = true): boolean {
    const pad = padByName(name);
    const from = OccupancyGrid.toCell(this.state.x, this.state.y);
    const to = OccupancyGrid.toCell(pad.x, pad.y);
    const result = this.planner.plan(this.scanner.discovered, from, to);
    if (compare) this.lastPlan = result;
    if (compare) this.comparison = this.planners[1 - this.plannerIndex].plan(this.scanner.discovered, from, to);
    if (!result.path) return false;
    this.path = result.path.map((c) => OccupancyGrid.toWorld(c.gx, c.gy));
    this.pathIndex = 0;
    this.pathBlocked = false;
    this.targetPad = name;
    return true;
  }

  clearRoute(): void {
    this.path = [];
    this.pathIndex = 0;
    this.targetPad = null;
    this.routeActive = false;
    this.pathBlocked = false;
  }

  /** The point 0.35 m further along the route, or null when the drone has strayed too far from it. */
  lookahead(): { x: number; y: number } | null {
    const { x, y } = this.state;
    const path = this.path;
    let best = Infinity;
    let point = path[this.pathIndex];
    let segment = this.pathIndex;
    for (let i = this.pathIndex; i < Math.min(path.length - 1, this.pathIndex + 20); i++) {
      const a = path[i];
      const b = path[i + 1];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const t = clamp(((x - a.x) * dx + (y - a.y) * dy) / (dx * dx + dy * dy || 1), 0, 1);
      const p = { x: a.x + t * dx, y: a.y + t * dy };
      const d = Math.hypot(p.x - x, p.y - y);
      if (d < best) { best = d; point = p; segment = i; }
    }
    this.pathIndex = segment;
    if (path.length > 1 && best > 1) return null;
    let remaining = 0.35;
    for (let i = segment + 1; i < path.length; i++) {
      const d = Math.hypot(path[i].x - point.x, path[i].y - point.y);
      if (d >= remaining) {
        const t = remaining / d;
        return { x: point.x + (path[i].x - point.x) * t, y: point.y + (path[i].y - point.y) * t };
      }
      remaining -= d;
      point = path[i];
    }
    return point;
  }

  notify(event: string, message: string, tone: FlightEvent['tone'], pad: string = '', at: { x: number; y: number; z: number } = this.state): void {
    this.recorder.log({ t: this.world.time, event, message, tone, pad, x: at.x, y: at.y, z: at.z });
  }

  // ---------------------------------------------------------------- internals

  private takeoff(): void {
    this.physics.reset();
    this.altitude = FLIGHT.hoverHeight;
    this.currentPad = null;
    this.enter('TAKEOFF');
    this.notify('TAKEOFF', 'Taking off.', 'info');
  }

  /** Moves the route away from things the scanner has just found beside it, a few times a second. */
  private refineRoute(): void {
    const now = this.world.time;
    // The network may leave the route, so its guide is planned again from wherever it is.
    const stale = this.scanner.version !== this.refinedVersion || (this.neuralLeg && now - this.refinedAt > 1);
    if (!stale || now - this.refinedAt < 0.25) return;
    this.refinedVersion = this.scanner.version;
    this.refinedAt = now;
    this.planRoute(this.targetPad!, false);
  }

  /** True if the drone (and every pad it may want next) can still be reached with this obstacle in place. */
  private routeExistsAround(ox: number, oy: number, radius: number): boolean {
    const test = new OccupancyGrid();
    test.cells.set(this.truth.cells);
    OccupancyGrid.forEachInCircle(ox, oy, radius + 0.1, (gx, gy, x, y) => { if (!OccupancyGrid.isPad(x, y)) test.set(gx, gy, OCCUPIED); });
    const from = OccupancyGrid.toCell(this.state.x, this.state.y);
    return PADS.every((p) => this.planners[0].plan(test, from, OccupancyGrid.toCell(p.x, p.y)).path !== null);
  }

  private routeIsBlocked(): boolean {
    for (let i = this.pathIndex; i < this.path.length; i++) {
      const c = OccupancyGrid.toCell(this.path[i].x, this.path[i].y);
      if (this.scanner.discovered.get(c.gx, c.gy) === OCCUPIED) return true;
    }
    return false;
  }

  private track(): void {
    const s = this.state;
    this.recorder.track([this.world.time, this.mode, s.x, s.y, s.z, ...s.quat, s.vx, s.vy, s.vz, ...this.world.appliedForce()]);
  }
}
