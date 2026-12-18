import { GRID_SIZE, PADS } from './config';
import type { MujocoWorld } from './MujocoWorld';
import { FREE, OCCUPIED, OccupancyGrid } from './OccupancyGrid';

export interface Obstacle { body: number; name: string; x: number; y: number; z: number; radius: number }

/** Refuses places that would cut a pad off completely. */
type Check = (x: number, y: number, radius: number) => boolean;

interface Spare { body: number; name: string; radius: number; lift: number }

/**
 * Raises obstacles out of the ground while the simulation runs. The five bodies already exist in
 * scene.xml, 10 m below the surface; when all are in use the oldest one is recycled.
 */
export class DynamicObstacleManager {
  readonly active: Obstacle[] = [];
  randomSpawning = false;
  static readonly INTERVAL = 12;
  private readonly all: Spare[];
  private timer = 0;
  private readonly staticMap: Int8Array;

  constructor(
    private readonly world: MujocoWorld,
    private readonly truth: OccupancyGrid,
    private readonly random: () => number,
  ) {
    const sizes: [number, number][] = [[0.45, 0.5], [0.5, 0.5], [0.45, 0.5], [0.38, 0.4], [0.35, 0.4]];
    this.all = sizes.map(([radius, lift], i) => {
      const name = `dynamic_obstacle_${i + 1}`;
      return { name, radius, lift, body: world.bodyId(name) };
    });
    this.staticMap = Int8Array.from(truth.cells);
    this.clear();
  }

  clear(): void {
    this.active.length = 0;
    this.timer = 0;
    for (const o of this.all) this.world.moveBody(o.body, 0, 0, -10);
    this.refreshMap();
  }

  step(dt: number, spawn: () => void): void {
    if (!this.randomSpawning) return;
    this.timer += dt;
    if (this.timer >= DynamicObstacleManager.INTERVAL) {
      this.timer = 0;
      if (this.random() < 0.8) spawn();
    }
  }

  /** Blocks the route 1.2 m or more ahead of the drone, but never on a landing pad or where it would leave no way round. */
  spawnOnPath(path: { x: number; y: number }[], drone: { x: number; y: number }, allowed: Check): Obstacle | null {
    const radius = this.nextSpare().radius;
    for (const p of path) {
      const distance = Math.hypot(p.x - drone.x, p.y - drone.y);
      if (distance < 1.2) continue;
      if (distance > 4) break;
      if (this.isClear(p.x, p.y, radius, 0) && allowed(p.x, p.y, radius)) return this.place(p.x, p.y);
    }
    return this.spawnRandom(drone, allowed);
  }

  spawnRandom(drone: { x: number; y: number }, allowed: Check): Obstacle | null {
    const radius = this.nextSpare().radius;
    for (let attempt = 0; attempt < 100; attempt++) {
      const x = -6 + 12 * this.random();
      const y = -6 + 12 * this.random();
      if (Math.hypot(x - drone.x, y - drone.y) < 1.2) continue;
      if (this.isClear(x, y, radius, 0.3) && allowed(x, y, radius)) return this.place(x, y);
    }
    return null;
  }

  private nextSpare(): Spare {
    return this.all.find((o) => !this.active.some((a) => a.body === o.body))
      ?? this.all.find((o) => o.body === this.active[0].body)!;
  }

  private isClear(x: number, y: number, radius: number, margin: number): boolean {
    return PADS.every((p) => Math.hypot(x - p.x, y - p.y) > p.radius + radius + 0.15)
      && this.active.every((o) => Math.hypot(x - o.x, y - o.y) > o.radius + margin);
  }

  private place(x: number, y: number): Obstacle {
    const spare = this.nextSpare();
    if (this.active.length === this.all.length) this.active.shift();
    const z = this.world.terrainHeight(x, y) + spare.lift;
    this.world.moveBody(spare.body, x, y, z);
    const obstacle: Obstacle = { body: spare.body, name: spare.name, radius: spare.radius, x, y, z };
    this.active.push(obstacle);
    this.refreshMap();
    return obstacle;
  }

  /** Rebuilt from the static map, so removing an obstacle never erases the rocks under it. */
  private refreshMap(): void {
    this.truth.cells.set(this.staticMap);
    for (const o of this.active) {
      OccupancyGrid.forEachInCircle(o.x, o.y, o.radius + 0.1, (gx, gy, x, y) => {
        this.truth.cells[gy * GRID_SIZE + gx] = OccupancyGrid.isPad(x, y) ? FREE : OCCUPIED;
      });
    }
  }
}
