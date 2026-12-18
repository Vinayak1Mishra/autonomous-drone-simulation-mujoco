import type { DroneAutopilot } from '../DroneAutopilot';

/**
 * One layer of the subsumption architecture. On every physics step the highest-priority
 * behaviour whose trigger is true takes full control of the drone.
 */
export abstract class Behavior {
  abstract readonly name: string;
  abstract readonly priority: number;
  abstract isTriggered(drone: DroneAutopilot): boolean;
  abstract execute(drone: DroneAutopilot): void;
}
