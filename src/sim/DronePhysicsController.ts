import { clamp, wrapAngle } from './config';
import type { MujocoWorld } from './MujocoWorld';

export interface FlightTarget {
  z: number;
  /** Hold this position... */
  position?: { x: number; y: number };
  /** ...or track this world-frame velocity. */
  velocity?: { x: number; y: number };
  yaw?: number;
  yawRate?: number;
  /** Keep the body flat, used for landing. */
  level?: boolean;
}

/**
 * PID flight controller. It only ever applies forces and torques to the MuJoCo body;
 * positions are never set directly.
 */
export class DronePhysicsController {
  static readonly GAINS = {
    kpZ: 28, kiZ: 4.5, kdZ: 12,
    kpXY: 18, kdXY: 9,
    kpAtt: 6, kdAtt: 2.5,
    kpYaw: 3, kpHeading: 9,
    dragLinear: 1.8, dragAngular: 0.6,
    maxLateral: 30, integralClamp: 8, maxThrust: 50, maxTilt: 0.24,
  } as const;

  private integralZ = 0;

  constructor(private readonly world: MujocoWorld) {}

  get hoverThrust(): number { return this.world.droneMass * this.world.gravity; }

  apply(target: FlightTarget): void {
    const G = DronePhysicsController.GAINS;
    const s = this.world.droneState();
    const m = this.world.droneMass;
    const dt = this.world.timestep;

    // Altitude PID. The D term acts on measured velocity, so a new target never causes a kick.
    const ez = target.z - s.z;
    // The integral only builds up close to the target (anti-windup), so climbs do not overshoot.
    if (Math.abs(ez) < 0.3) this.integralZ = clamp(this.integralZ + ez * dt, -G.integralClamp, G.integralClamp);
    const fz = G.kpZ * ez + G.kiZ * this.integralZ - (G.kdZ + G.dragLinear) * s.vz + this.hoverThrust;

    let fx: number;
    let fy: number;
    if (target.velocity) {
      fx = G.kpXY * (target.velocity.x - s.vx) * m;
      fy = G.kpXY * (target.velocity.y - s.vy) * m;
    } else {
      const p = target.position ?? { x: s.x, y: s.y };
      fx = (G.kpXY * (p.x - s.x) - G.kdXY * s.vx) * m;
      fy = (G.kpXY * (p.y - s.y) - G.kdXY * s.vy) * m;
    }
    fx = clamp(fx, -G.maxLateral, G.maxLateral) - G.dragLinear * s.vx;
    fy = clamp(fy, -G.maxLateral, G.maxLateral) - G.dragLinear * s.vy;

    // Lean into the motion like a real quadcopter.
    const cos = Math.cos(s.yaw);
    const sin = Math.sin(s.yaw);
    const lean = (f: number) => (target.level ? 0 : clamp(f / this.hoverThrust, -G.maxTilt, G.maxTilt));
    const pitchTarget = lean(fx * cos + fy * sin);
    const rollTarget = lean(fx * sin - fy * cos);

    const kd = G.kdAtt + G.dragAngular;
    const torque: [number, number, number] = [
      G.kpAtt * (rollTarget - s.roll) - kd * s.wx,
      G.kpAtt * (pitchTarget - s.pitch) - kd * s.wy,
      target.yawRate !== undefined
        ? G.kpYaw * (target.yawRate - s.wz)
        : G.kpHeading * wrapAngle((target.yaw ?? s.yaw) - s.yaw) - kd * s.wz,
    ];
    this.world.applyWrench([fx, fy, clamp(fz, 0, G.maxThrust)], torque);
  }

  cutMotors(): void { this.world.clearWrench(); }

  reset(): void { this.integralZ = 0; }
}
