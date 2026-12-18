import loadMujoco from '@mujoco/mujoco';
import type { MainModule, MjData, MjModel } from '@mujoco/mujoco';
import { clamp, ARENA_HALF } from './config';

export interface WorldFiles { [name: string]: Uint8Array }

export interface DroneState {
  x: number; y: number; z: number;
  vx: number; vy: number; vz: number;
  roll: number; pitch: number; yaw: number;
  /** Angular velocity in the drone's own frame. */
  wx: number; wy: number; wz: number;
  /** Orientation as [w, x, y, z]. */
  quat: [number, number, number, number];
}

const OBJ_BODY = 1;

/**
 * Wraps the MuJoCo engine (WebAssembly build). This is the only class that talks to MuJoCo;
 * everything else works with plain numbers.
 */
export class MujocoWorld {
  readonly droneBody: number;
  readonly timestep: number;
  readonly gravity: number;
  readonly droneMass: number;
  private readonly heights: Float32Array;
  private readonly rows: number;
  private readonly cols: number;
  private readonly heightScale: number;

  private constructor(
    private readonly mj: MainModule,
    readonly model: MjModel,
    readonly data: MjData,
  ) {
    this.droneBody = this.bodyId('drone');
    this.timestep = model.opt.timestep;
    this.gravity = Math.abs(model.opt.gravity[2]);
    this.droneMass = model.body_mass[this.droneBody];
    this.rows = model.hfield_nrow[0];
    this.cols = model.hfield_ncol[0];
    this.heightScale = model.hfield_size[2];
    this.heights = Float32Array.from(model.hfield_data);
    mj.mj_forward(model, data);
  }

  static async load(files: WorldFiles, options: object = {}): Promise<MujocoWorld> {
    const mj = await loadMujoco(options);
    const fs = (mj as unknown as { FS: { mkdir(p: string): void; writeFile(p: string, d: Uint8Array): void } }).FS;
    fs.mkdir('/world');
    for (const [name, bytes] of Object.entries(files)) fs.writeFile(`/world/${name}`, bytes);
    const model = mj.MjModel.from_xml_path('/world/scene.xml');
    if (!model) throw new Error('MuJoCo could not load scene.xml');
    return new MujocoWorld(mj, model, new mj.MjData(model));
  }

  get time(): number { return this.data.time; }

  bodyId(name: string): number { return this.mj.mj_name2id(this.model, OBJ_BODY, name); }

  bodyName(id: number): string { return this.mj.mj_id2name(this.model, OBJ_BODY, id) ?? ''; }

  step(): void { this.mj.mj_step(this.model, this.data); }

  reset(): void {
    this.mj.mj_resetData(this.model, this.data);
    this.clearWrench();
    this.mj.mj_forward(this.model, this.data);
  }

  droneState(): DroneState {
    const q = this.data.qpos;
    const v = this.data.qvel;
    const [w, x, y, z] = [q[3], q[4], q[5], q[6]];
    return {
      x: q[0], y: q[1], z: q[2],
      vx: v[0], vy: v[1], vz: v[2],
      wx: v[3], wy: v[4], wz: v[5],
      quat: [w, x, y, z],
      roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
      pitch: Math.asin(clamp(2 * (w * y - z * x), -1, 1)),
      yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    };
  }

  /** Applies a world-frame force and a body-frame torque to the drone. */
  applyWrench(force: [number, number, number], torqueBody: [number, number, number]): void {
    const f = this.data.xfrc_applied;
    const r = this.data.xmat;
    const i = this.droneBody * 6;
    const m = this.droneBody * 9;
    for (let a = 0; a < 3; a++) {
      f[i + a] = force[a];
      f[i + 3 + a] = r[m + a * 3] * torqueBody[0] + r[m + a * 3 + 1] * torqueBody[1] + r[m + a * 3 + 2] * torqueBody[2];
    }
  }

  clearWrench(): void { this.data.xfrc_applied.fill(0); }

  appliedForce(): [number, number, number] {
    const f = this.data.xfrc_applied;
    const i = this.droneBody * 6;
    return [f[i], f[i + 1], f[i + 2]];
  }

  /** Moves a static body, e.g. a dynamic obstacle coming up from underground. */
  moveBody(id: number, x: number, y: number, z: number): void {
    const p = this.model.body_pos;
    p[id * 3] = x; p[id * 3 + 1] = y; p[id * 3 + 2] = z;
    this.mj.mj_forward(this.model, this.data);
  }

  /** Distance to the nearest surface along a ray, ignoring the drone itself. Infinity when nothing is hit. */
  ray(origin: [number, number, number], direction: [number, number, number]): number {
    const d = this.mj.mj_ray(this.model, this.data, origin, direction, null as never, true, this.droneBody, null, null);
    return d < 0 ? Infinity : d;
  }

  /** Terrain height at (x, y), read from the same height field the physics engine collides with. */
  terrainHeight(x: number, y: number): number {
    const c = clamp((x + ARENA_HALF) / (2 * ARENA_HALF), 0, 1) * (this.cols - 1);
    const r = clamp((y + ARENA_HALF) / (2 * ARENA_HALF), 0, 1) * (this.rows - 1);
    const c0 = Math.min(this.cols - 2, Math.floor(c));
    const r0 = Math.min(this.rows - 2, Math.floor(r));
    const tc = c - c0;
    const tr = r - r0;
    const i = r0 * this.cols + c0;
    const h = this.heights;
    const low = h[i] * (1 - tc) + h[i + 1] * tc;
    const high = h[i + this.cols] * (1 - tc) + h[i + this.cols + 1] * tc;
    return (low * (1 - tr) + high * tr) * this.heightScale;
  }
}
