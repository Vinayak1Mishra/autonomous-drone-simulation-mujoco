import type { DroneAutopilot } from '../DroneAutopilot';
import { Behavior } from './Behavior';
import { ManualControlBehavior } from './ManualControlBehavior';

/**
 * Priority 3. On autopilot it replans the moment the scanner finds something on the route.
 * In manual flight it stops the drone before it hits what is in front of it.
 */
export class ObstacleAvoidanceBehavior extends Behavior {
  readonly name = 'Obstacle avoidance';
  readonly priority = 3;
  private static readonly STOP_DISTANCE = 0.6;
  private warnedAt = -Infinity;

  isTriggered(drone: DroneAutopilot): boolean {
    if (drone.mode === 'GOTO_TARGET') return drone.pathBlocked;
    return drone.mode === 'MANUAL' && this.collisionAhead(drone);
  }

  execute(drone: DroneAutopilot): void {
    if (drone.mode === 'MANUAL') {
      ManualControlBehavior.fly(drone, { ...drone.input, forward: 0, left: 0 });
      if (drone.world.time - this.warnedAt > 2) drone.notify('COLLISION_GUARD', 'Obstacle ahead. Turn away or climb with W.', 'warn');
      this.warnedAt = drone.world.time;
      return;
    }
    const pad = drone.targetPad!;
    if (drone.planRoute(pad)) {
      drone.replans++;
      drone.notify('REPLAN_SUCCESS', `Route blocked. New route to ${pad} found.`, 'warn', pad);
    } else {
      drone.clearRoute();
      drone.enter('HOVER');
      drone.notify('REPLAN_FAILED', `No clear route to ${pad}. Hovering.`, 'warn', pad);
    }
  }

  private collisionAhead(drone: DroneAutopilot): boolean {
    const { x, y, z } = drone.state;
    const v = ManualControlBehavior.velocity(drone, drone.input);
    const speed = Math.hypot(v.x, v.y);
    if (speed < 0.01) return false;
    const dx = v.x / speed;
    const dy = v.y / speed;
    // Three rays across the body width, at rotor height and at foot height.
    for (const side of [-0.28, 0, 0.28]) {
      for (const drop of [0, 0.11]) {
        const hit = drone.world.ray([x - dy * side, y + dx * side, z - drop], [dx, dy, 0]);
        if (hit < ObstacleAvoidanceBehavior.STOP_DISTANCE) return true;
      }
    }
    return false;
  }
}
