import type { DroneState, MujocoWorld } from './MujocoWorld';

type Vec3 = [number, number, number];

/** Rotates v by quaternion q = [w, x, y, z]; pass inverse = true for world-to-body. */
function rotate(v: Vec3, q: DroneState['quat'], inverse = false): Vec3 {
  const w = q[0];
  const s = inverse ? -1 : 1;
  const [x, y, z] = [q[1] * s, q[2] * s, q[3] * s];
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
}

/** Position + velocity Kalman filter driven by measured acceleration. */
export class KalmanFilter1D {
  private p00 = 0.1; private p01 = 0; private p11 = 0.1;

  constructor(public position: number, public velocity: number, private readonly q: number, private readonly r: number) {}

  predict(acceleration: number, dt: number): void {
    this.position += this.velocity * dt + 0.5 * acceleration * dt * dt;
    this.velocity += acceleration * dt;
    const { p00, p01, p11, q } = this;
    this.p00 = p00 + 2 * dt * p01 + dt * dt * p11 + 0.25 * dt ** 4 * q;
    this.p01 = p01 + dt * p11 + 0.5 * dt ** 3 * q;
    this.p11 = p11 + dt * dt * q;
  }

  update(measurement: number): void {
    const { p00, p01 } = this;
    const s = p00 + this.r;
    const k0 = p00 / s;
    const k1 = p01 / s;
    const innovation = measurement - this.position;
    this.position += k0 * innovation;
    this.velocity += k1 * innovation;
    this.p00 = (1 - k0) * p00;
    this.p01 = (1 - k0) * p01;
    this.p11 -= k1 * p01;
  }
}

export class ErrorMeter {
  private sumSquares = 0;
  private count = 0;
  add(error: number): void { this.sumSquares += error * error; this.count++; }
  get rmse(): number { return this.count ? Math.sqrt(this.sumSquares / this.count) : 0; }
}

export interface SensorSample { t: number; truth: number; raw: number; ema: number; complementary: number; kalman: number }

/** Virtual GPS, IMU, barometer, altimeter and front rangefinder, plus three filters that clean them up. */
export class SensorSuite {
  static readonly NOISE = { gps: 0.05, accel: 0.15, gyro: 0.02, baro: 0.1, altimeter: 0.015, front: 0.03 } as const;
  static readonly MAX_RANGE = 10;
  private static readonly GPS_PERIOD = 20;
  private static readonly HISTORY = 400;

  readonly history: SensorSample[] = [];
  readonly altitudeError = { raw: new ErrorMeter(), ema: new ErrorMeter(), complementary: new ErrorMeter(), kalman: new ErrorMeter() };
  readonly positionError = { raw: new ErrorMeter(), ema: new ErrorMeter(), kalman: new ErrorMeter() };

  frontDistance = SensorSuite.MAX_RANGE;
  altimeter = 0;
  gps = { x: 0, y: 0 };
  baro = 0;
  compRoll = 0;
  compPitch = 0;

  private steps = 0;
  private prev?: Vec3;
  private kf!: { x: KalmanFilter1D; y: KalmanFilter1D; z: KalmanFilter1D };
  private ema = { x: 0, z: 0, front: SensorSuite.MAX_RANGE };
  private comp = { z: 0, vz: 0 };

  constructor(private readonly world: MujocoWorld, private readonly random: () => number) {}

  private noise(sigma: number): number {
    return sigma * Math.sqrt(-2 * Math.log(1 - this.random())) * Math.cos(2 * Math.PI * this.random());
  }

  get estimate() { return this.kf ? { x: this.kf.x.position, y: this.kf.y.position, z: this.kf.z.position } : null; }

  step(): void {
    const N = SensorSuite.NOISE;
    const dt = this.world.timestep;
    const s = this.world.droneState();
    if (!this.prev) {
      this.kf = {
        x: new KalmanFilter1D(s.x, s.vx, 0.5, N.gps ** 2),
        y: new KalmanFilter1D(s.y, s.vy, 0.5, N.gps ** 2),
        z: new KalmanFilter1D(s.z, s.vz, 0.5, N.baro ** 2),
      };
      this.gps = { x: s.x, y: s.y };
      this.ema.x = s.x; this.ema.z = s.z;
      this.comp = { z: s.z, vz: s.vz };
      this.prev = [s.vx, s.vy, s.vz];
      return;
    }
    this.steps++;

    // --- raw sensors
    const accel: Vec3 = [(s.vx - this.prev[0]) / dt, (s.vy - this.prev[1]) / dt, (s.vz - this.prev[2]) / dt + this.world.gravity];
    this.prev = [s.vx, s.vy, s.vz];
    const body = rotate(accel, s.quat, true).map((a) => a + this.noise(N.accel)) as Vec3;
    const gyro: Vec3 = [s.wx + this.noise(N.gyro), s.wy + this.noise(N.gyro), s.wz + this.noise(N.gyro)];
    const gpsFix = this.steps % SensorSuite.GPS_PERIOD === 0;
    if (gpsFix) this.gps = { x: s.x + this.noise(N.gps), y: s.y + this.noise(N.gps) };
    this.baro = s.z + this.noise(N.baro);
    this.altimeter = s.z - this.world.terrainHeight(s.x, s.y) + this.noise(N.altimeter);
    if (this.steps % 4 === 0) {
      const [cx, cy] = [Math.cos(s.yaw), Math.sin(s.yaw)];
      const range = Math.min(SensorSuite.MAX_RANGE, this.world.ray([s.x + cx * 0.15, s.y + cy * 0.15, s.z], [cx, cy, 0]));
      this.ema.front += 0.15 * (range + this.noise(N.front) - this.ema.front);
      this.frontDistance = this.ema.front;
    }

    // --- filters
    const world = rotate(body, s.quat);
    const az = world[2] - this.world.gravity;
    this.ema.x += 0.15 * (this.gps.x - this.ema.x);
    this.ema.z += 0.15 * (this.baro - this.ema.z);

    this.comp.vz += az * dt;
    const predicted = this.comp.z + this.comp.vz * dt + 0.5 * az * dt * dt;
    const residual = this.baro - predicted;
    this.comp.z = predicted + 0.02 * residual;
    this.comp.vz += (0.02 * residual) / dt;

    this.compRoll = 0.98 * (this.compRoll + gyro[0] * dt) + 0.02 * Math.atan2(body[1], body[2]);
    this.compPitch = 0.98 * (this.compPitch + gyro[1] * dt) + 0.02 * Math.atan2(-body[0], Math.hypot(body[1], body[2]));

    this.kf.x.predict(world[0], dt);
    this.kf.y.predict(world[1], dt);
    this.kf.z.predict(az, dt);
    if (gpsFix) { this.kf.x.update(this.gps.x); this.kf.y.update(this.gps.y); }
    this.kf.z.update(this.baro);

    // --- live accuracy
    const A = this.altitudeError;
    A.raw.add(this.baro - s.z); A.ema.add(this.ema.z - s.z);
    A.complementary.add(this.comp.z - s.z); A.kalman.add(this.kf.z.position - s.z);
    const P = this.positionError;
    P.raw.add(this.gps.x - s.x); P.ema.add(this.ema.x - s.x); P.kalman.add(this.kf.x.position - s.x);

    if (this.steps % 10 === 0) {
      this.history.push({ t: this.world.time, truth: s.z, raw: this.baro, ema: this.ema.z, complementary: this.comp.z, kalman: this.kf.z.position });
      if (this.history.length > SensorSuite.HISTORY) this.history.shift();
    }
  }
}
