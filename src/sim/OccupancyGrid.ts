import { ARENA_HALF, GRID_SIZE, PADS, STEEP_TERRAIN, clamp } from './config';
import type { MujocoWorld } from './MujocoWorld';

export const UNKNOWN = -1;
export const FREE = 0;
export const OCCUPIED = 1;

/** Rocks are mapped a little larger than they are, because the drone has width too. */
const ROCK_MARGIN = 0.1;

export interface Cell { gx: number; gy: number }

/** 160 x 160 map of the arena. Each cell is unknown, free or occupied. */
export class OccupancyGrid {
  readonly size = GRID_SIZE;
  readonly cells: Int8Array;

  constructor(fill: number = FREE) { this.cells = new Int8Array(GRID_SIZE * GRID_SIZE).fill(fill); }

  static toCell(x: number, y: number): Cell {
    const f = (v: number) => clamp(Math.round(((v + ARENA_HALF) / (2 * ARENA_HALF)) * (GRID_SIZE - 1)), 0, GRID_SIZE - 1);
    return { gx: f(x), gy: f(y) };
  }

  static toWorld(gx: number, gy: number): { x: number; y: number } {
    const f = (g: number) => -ARENA_HALF + (2 * ARENA_HALF * g) / (GRID_SIZE - 1);
    return { x: f(gx), y: f(gy) };
  }

  get(gx: number, gy: number): number { return this.cells[gy * GRID_SIZE + gx]; }
  set(gx: number, gy: number, value: number): void { this.cells[gy * GRID_SIZE + gx] = value; }

  count(value: number): number {
    let n = 0;
    for (const c of this.cells) if (c === value) n++;
    return n;
  }

  /** Calls `visit` for every cell whose centre lies within `radius` of (x, y). */
  static forEachInCircle(x: number, y: number, radius: number, visit: (gx: number, gy: number, wx: number, wy: number) => void): void {
    const a = OccupancyGrid.toCell(x - radius, y - radius);
    const b = OccupancyGrid.toCell(x + radius, y + radius);
    for (let gy = a.gy; gy <= b.gy; gy++) {
      for (let gx = a.gx; gx <= b.gx; gx++) {
        const w = OccupancyGrid.toWorld(gx, gy);
        if ((w.x - x) ** 2 + (w.y - y) ** 2 <= radius * radius) visit(gx, gy, w.x, w.y);
      }
    }
  }

  static isPad(x: number, y: number): boolean {
    return PADS.some((p) => (x - p.x) ** 2 + (y - p.y) ** 2 < p.radius ** 2);
  }

  /** Builds the ground-truth map: rocks from the MuJoCo model plus terrain that is too high to cross. */
  static fromWorld(world: MujocoWorld): OccupancyGrid {
    const grid = new OccupancyGrid();
    for (let gy = 0; gy < GRID_SIZE; gy++) {
      for (let gx = 0; gx < GRID_SIZE; gx++) {
        const { x, y } = OccupancyGrid.toWorld(gx, gy);
        if (!OccupancyGrid.isPad(x, y) && world.terrainHeight(x, y) > STEEP_TERRAIN) grid.set(gx, gy, OCCUPIED);
      }
    }
    const { model } = world;
    for (let b = 1; b < model.nbody; b++) {
      const name = world.bodyName(b);
      if (!name.startsWith('rock_') && !name.startsWith('dyn_')) continue;
      const g = model.body_geomadr[b];
      const radius = Math.max(model.geom_size[g * 3], model.geom_size[g * 3 + 1]) * 1.15 + ROCK_MARGIN;
      OccupancyGrid.forEachInCircle(model.body_pos[b * 3], model.body_pos[b * 3 + 1], radius, (gx, gy, x, y) => {
        if (!OccupancyGrid.isPad(x, y)) grid.set(gx, gy, OCCUPIED);
      });
    }
    return grid;
  }
}
