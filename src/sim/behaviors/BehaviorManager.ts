import type { DroneAutopilot } from '../DroneAutopilot';
import type { Behavior } from './Behavior';

export class BehaviorManager {
  readonly behaviors: readonly Behavior[];
  active: Behavior | null = null;
  /** Simulation time at which each behaviour last ran, so the display can show brief activations. */
  readonly lastRun = new Map<string, number>();

  constructor(behaviors: Behavior[]) { this.behaviors = [...behaviors].sort((a, b) => b.priority - a.priority); }

  step(drone: DroneAutopilot): void {
    this.active = this.behaviors.find((b) => b.isTriggered(drone)) ?? null;
    if (!this.active) return drone.physics.cutMotors();
    this.lastRun.set(this.active.name, drone.world.time);
    this.active.execute(drone);
  }
}
