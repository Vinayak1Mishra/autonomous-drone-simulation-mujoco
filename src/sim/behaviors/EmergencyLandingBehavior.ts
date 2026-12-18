import { FLIGHT, PADS } from '../config';
import type { DroneAutopilot } from '../DroneAutopilot';
import { Behavior } from './Behavior';

/** Priority 4. Lands straight down wherever the drone is, even on top of a rock. */
export class EmergencyLandingBehavior extends Behavior {
  readonly name = 'Emergency landing';
  readonly priority = 4;
  private restingFor = 0;

  isTriggered(drone: DroneAutopilot): boolean { return drone.mode === 'LANDING'; }

  execute(drone: DroneAutopilot): void {
    const { hold, state, world } = drone;
    const floor = world.terrainHeight(hold.x, hold.y) + FLIGHT.restingHeight;
    const z = drone.descendTowards(floor);
    drone.physics.apply({ z, position: hold, yaw: hold.yaw, level: true });

    // On the ground when close to it, or when something underneath has stopped the descent.
    const stopped = Math.abs(state.vz) < 0.04 && state.z - z > -0.05;
    this.restingFor = stopped ? this.restingFor + world.timestep : 0;
    if (z === floor && (state.z <= floor + 0.05 || this.restingFor > 0.6)) {
      this.restingFor = 0;
      drone.physics.cutMotors();
      drone.mode = 'LANDED';
      drone.currentPad = PADS.find((p) => Math.hypot(p.x - state.x, p.y - state.y) < p.radius)?.name ?? null;
      drone.notify('EMERGENCY_LAND', 'Landed.', 'good', drone.currentPad ?? '');
    }
  }
}
