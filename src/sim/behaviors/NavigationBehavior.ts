import { FLIGHT, padByName } from '../config';
import type { DroneAutopilot } from '../DroneAutopilot';
import { Behavior } from './Behavior';

/** Priority 2. Take-off, hovering, following the planned route and landing on the pad. */
export class NavigationBehavior extends Behavior {
  readonly name = 'Navigation';
  readonly priority = 2;
  private touchdownAt: number | null = null;

  isTriggered(drone: DroneAutopilot): boolean {
    return drone.mode === 'TAKEOFF' || drone.mode === 'HOVER' || drone.mode === 'GOTO_TARGET' || drone.mode === 'AUTOLAND';
  }

  execute(drone: DroneAutopilot): void {
    switch (drone.mode) {
      case 'TAKEOFF': return this.takeOff(drone);
      case 'GOTO_TARGET': return this.followRoute(drone);
      case 'AUTOLAND': return this.land(drone);
      default: return this.hover(drone);
    }
  }

  private hover(drone: DroneAutopilot): void {
    const { hold, world } = drone;
    drone.physics.apply({ z: world.terrainHeight(hold.x, hold.y) + drone.altitude, position: hold, yaw: hold.yaw });
  }

  private takeOff(drone: DroneAutopilot): void {
    this.hover(drone);
    if (Math.abs(drone.heightAboveGround - drone.altitude) > 0.1 || Math.abs(drone.state.vz) > 0.2) return;
    if (drone.routeActive) return drone.startRoute();
    drone.enter('HOVER');
    drone.notify('HOVER_REACHED', 'Hovering at 1.5 m.', 'good');
  }

  private followRoute(drone: DroneAutopilot): void {
    const { state, world } = drone;
    const pad = padByName(drone.targetPad!);
    if (Math.hypot(state.x - pad.x, state.y - pad.y) < FLIGHT.arrivalRadius) {
      drone.enter('AUTOLAND');
      this.touchdownAt = null;
      drone.notify('PAD_ARRIVED', `Arrived at ${pad.name}. Landing.`, 'good', pad.name);
      return;
    }
    const aim = drone.lookahead();
    if (!aim) { drone.pathBlocked = true; return; }
    const dx = aim.x - state.x;
    const dy = aim.y - state.y;
    const distance = Math.hypot(dx, dy) || 1;
    drone.physics.apply({
      z: world.terrainHeight(state.x, state.y) + drone.altitude,
      velocity: { x: (dx / distance) * FLIGHT.cruiseSpeed, y: (dy / distance) * FLIGHT.cruiseSpeed },
      yaw: distance > 0.05 ? Math.atan2(dy, dx) : undefined,
    });
  }

  private land(drone: DroneAutopilot): void {
    const { state, world } = drone;
    const pad = padByName(drone.targetPad!);
    const floor = world.terrainHeight(pad.x, pad.y) + FLIGHT.restingHeight;
    drone.physics.apply({ z: drone.descendTowards(floor), position: pad, yaw: drone.hold.yaw, level: true });
    if (this.touchdownAt === null) {
      if (state.z <= floor + 0.06) {
        this.touchdownAt = world.time;
        drone.notify('TOUCHDOWN', `Touchdown on ${pad.name}.`, 'good', pad.name);
      }
    } else if (world.time - this.touchdownAt >= 1.5) {
      this.touchdownAt = null;
      drone.physics.cutMotors();
      drone.clearRoute();
      drone.mode = 'LANDED';
      drone.currentPad = pad.name;
      drone.notify('LANDED', `Landed on ${pad.name}.`, 'good', pad.name);
    }
  }
}
