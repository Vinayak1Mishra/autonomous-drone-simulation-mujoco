import type { DroneAutopilot } from '../DroneAutopilot';
import { Behavior } from './Behavior';

/** Priority 5. Cuts all thrust at once; the drone falls until it comes to rest. */
export class KillSwitchBehavior extends Behavior {
  readonly name = 'Kill switch';
  readonly priority = 5;
  private restingFor = 0;

  isTriggered(drone: DroneAutopilot): boolean { return drone.killRequested || drone.mode === 'MOTORS_CUT'; }

  execute(drone: DroneAutopilot): void {
    drone.physics.cutMotors();
    if (drone.killRequested) {
      drone.killRequested = false;
      drone.clearRoute();
      drone.enter('MOTORS_CUT');
      this.restingFor = 0;
      drone.notify('KILL_SWITCH_TRIGGERED', 'Kill switch: motors off.', 'warn');
      return;
    }
    const { vx, vy, vz } = drone.state;
    this.restingFor = Math.hypot(vx, vy, vz) < 0.05 ? this.restingFor + drone.world.timestep : 0;
    if (this.restingFor > 0.5) drone.mode = 'LANDED';
  }
}
