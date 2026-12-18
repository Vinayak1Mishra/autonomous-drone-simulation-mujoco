import { FLIGHT, clamp } from '../config';
import type { DroneAutopilot, ManualInput } from '../DroneAutopilot';
import { Behavior } from './Behavior';

/** Priority 2.5. The visitor flies; moves are relative to where the drone is facing. */
export class ManualControlBehavior extends Behavior {
  readonly name = 'Manual control';
  readonly priority = 2.5;

  isTriggered(drone: DroneAutopilot): boolean { return drone.mode === 'MANUAL'; }

  execute(drone: DroneAutopilot): void {
    const { vx, vy, wz } = drone.state;
    if (!drone.hasInput && Math.hypot(vx, vy) < 0.08 && Math.abs(wz) < 0.08) {
      drone.enter('HOVER');
      return;
    }
    ManualControlBehavior.fly(drone, drone.input);
  }

  /** World-frame velocity for the given sticks, stopped at the arena edge. */
  static velocity(drone: DroneAutopilot, input: ManualInput): { x: number; y: number } {
    const { x, y, yaw } = drone.state;
    const length = Math.max(1, Math.hypot(input.forward, input.left));
    const f = (input.forward / length) * FLIGHT.manualSpeed;
    const l = (input.left / length) * FLIGHT.manualSpeed;
    let vx = f * Math.cos(yaw) - l * Math.sin(yaw);
    let vy = f * Math.sin(yaw) + l * Math.cos(yaw);
    if (Math.abs(x) > FLIGHT.boundary && vx * x > 0) vx = 0;
    if (Math.abs(y) > FLIGHT.boundary && vy * y > 0) vy = 0;
    return { x: vx, y: vy };
  }

  static fly(drone: DroneAutopilot, input: ManualInput): void {
    const { world, state } = drone;
    drone.altitude = clamp(drone.altitude + input.up * FLIGHT.manualClimbRate * world.timestep, FLIGHT.minAltitude, FLIGHT.maxAltitude);
    drone.physics.apply({
      z: world.terrainHeight(state.x, state.y) + drone.altitude,
      velocity: ManualControlBehavior.velocity(drone, input),
      yawRate: input.turn * FLIGHT.manualYawRate,
    });
  }
}
