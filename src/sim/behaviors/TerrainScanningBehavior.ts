import { FLIGHT } from '../config';
import type { DroneAutopilot } from '../DroneAutopilot';
import { Behavior } from './Behavior';

/** Priority 1. Spins once on the spot so the forward sensor sees everything around the drone. */
export class TerrainScanningBehavior extends Behavior {
  readonly name = 'Terrain scan';
  readonly priority = 1;

  isTriggered(drone: DroneAutopilot): boolean { return drone.mode === 'SCANNING'; }

  execute(drone: DroneAutopilot): void {
    const { hold, state, world } = drone;
    drone.physics.apply({ z: world.terrainHeight(hold.x, hold.y) + drone.altitude, position: hold, yawRate: FLIGHT.scanSpeed });
    drone.scanAngle += Math.abs(state.wz) * world.timestep;
    if (drone.scanAngle >= 2 * Math.PI) {
      drone.enter('HOVER');
      drone.notify('SCAN_COMPLETE', 'Scan complete. Choose a pad to fly to.', 'good');
    }
  }
}
