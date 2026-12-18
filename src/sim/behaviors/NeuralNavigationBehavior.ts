import { cruiseSpeed, padByName } from '../config';
import type { DroneAutopilot } from '../DroneAutopilot';
import type { PilotWeights } from '../ml/NeuralPilot';
import { NeuralPilot } from '../ml/NeuralPilot';
import weights from '../ml/neural-pilot.json';
import { Behavior } from './Behavior';

/**
 * Priority 2.2. Two layers, as on many real robots: A* picks the way and the neural network steers.
 * The network aims for a point 2 m ahead on the live A* route and finds its own path there around
 * whatever the scanner sees. If it stops making progress, A* takes over, so the drone always arrives.
 */
export class NeuralNavigationBehavior extends Behavior {
  readonly name = 'Neural pilot';
  readonly priority = 2.2;
  /** One decision for every 14 cm flown, as in training. Until then it keeps its choice, unless something new blocks it. */
  private static readonly STEP = 0.14;
  /** Decisions without getting further along the route before A* takes over. */
  /** How far ahead on the route the network aims, in metres. */
  private static readonly HORIZON = 1.4;
  private static readonly PATIENCE = 60;
  private readonly pilot = new NeuralPilot(weights as PilotWeights);
  private decidedAt = -Infinity;
  private decidedFrom = { x: Infinity, y: 0 };
  private heading = 0;
  private lastHeading = 0;
  private closest = Infinity;
  private sinceProgress = 0;
  /** Metres of route still to fly. */
  private remaining = Infinity;
  private detours = 0;

  isTriggered(drone: DroneAutopilot): boolean { return drone.mode === 'GOTO_TARGET' && drone.neuralLeg; }

  /** Called at the start of every leg. */
  begin(drone: DroneAutopilot): void {
    this.heading = this.lastHeading = drone.state.yaw;
    this.decidedFrom = { x: Infinity, y: 0 };
    this.pilot.forget();
    this.decidedAt = -Infinity;
    this.closest = Infinity;
    this.sinceProgress = 0;
    this.detours = 0;
  }

  execute(drone: DroneAutopilot): void {
    const { state, world } = drone;
    const pad = padByName(drone.targetPad!);
    if (drone.arrived()) return;
    const now = world.time;
    const aim = this.subgoal(drone, pad);
    const moved = Math.hypot(state.x - this.decidedFrom.x, state.y - this.decidedFrom.y);
    const advanced = moved >= NeuralNavigationBehavior.STEP;
    const blocked = now - this.decidedAt > 0.2 && !this.pilot.hasRoomAhead(drone.scanner.discovered, state, aim, this.heading);
    const waited = now - this.decidedAt > 3;
    if (advanced || blocked || waited) {
      this.decidedAt = now;
      if (waited) this.sinceProgress += 10;
      if (advanced) {
        this.decidedFrom = { x: state.x, y: state.y };
        this.lastHeading = this.heading;
        this.pilot.remember(state.x, state.y);
        this.sinceProgress++;
      }
      const decision = this.pilot.decide(drone.scanner.discovered, state.x, state.y, aim, this.lastHeading);
      this.heading = decision.heading;
      drone.decision = decision;
      drone.neuralStats.decisions++;
      if (decision.corrected) drone.neuralStats.corrections++;
      const distance = this.remaining;
      // A longer route means the scanner found a detour. Progress is then measured afresh, a few times at most.
      const detour = distance > this.closest + 1.5 && this.detours < 4;
      if (detour) this.detours++;
      if (detour || distance < this.closest - 0.1) { this.closest = distance; this.sinceProgress = 0; }
      if (this.sinceProgress > NeuralNavigationBehavior.PATIENCE) return drone.handOverToAStar();
    }
    const speed = cruiseSpeed(state.yaw, this.heading);
    drone.physics.apply({
      z: world.terrainHeight(state.x, state.y) + drone.altitude,
      velocity: { x: Math.cos(this.heading) * speed, y: Math.sin(this.heading) * speed },
      yaw: this.heading,
    });
  }

  private subgoal(drone: DroneAutopilot, pad: { x: number; y: number }): { x: number; y: number } {
    const { x, y } = drone.state;
    let nearest = 0;
    let best = Infinity;
    drone.path.forEach((p, i) => {
      const d = Math.hypot(p.x - x, p.y - y);
      if (d < best) { best = d; nearest = i; }
    });
    let length = best;
    let aim: { x: number; y: number } | null = null;
    for (let i = nearest + 1; i < drone.path.length; i++) {
      length += Math.hypot(drone.path[i].x - drone.path[i - 1].x, drone.path[i].y - drone.path[i - 1].y);
      if (!aim && length >= NeuralNavigationBehavior.HORIZON) aim = drone.path[i];
    }
    this.remaining = length;
    return aim ?? pad;
  }
}
