import { GRID_SIZE, PADS, SENSOR, wrapAngle } from './config';
import { OccupancyGrid, UNKNOWN } from './OccupancyGrid';

/**
 * Simulated forward-facing range sensor. Cells inside its 90 degree, 2.5 m cone are copied from the
 * ground truth into the discovered map; everything else stays unknown (fog of war).
 */
export class TerrainScanner {
  readonly discovered = new OccupancyGrid(UNKNOWN);
  /** Goes up whenever the discovered map changes, so views know when to redraw. */
  version = 0;

  constructor(private readonly truth: OccupancyGrid) {
    // Landing pads are known in advance, so take-off and landing are always safe.
    for (const p of PADS) OccupancyGrid.forEachInCircle(p.x, p.y, p.radius + 0.4, (gx, gy) => this.reveal(gx, gy));
  }

  get exploredFraction(): number { return 1 - this.discovered.count(UNKNOWN) / (GRID_SIZE * GRID_SIZE); }

  update(x: number, y: number, yaw: number): void {
    OccupancyGrid.forEachInCircle(x, y, SENSOR.radius, (gx, gy, wx, wy) => {
      const bearing = wrapAngle(Math.atan2(wy - y, wx - x) - yaw);
      if (Math.abs(bearing) <= SENSOR.fov / 2) this.reveal(gx, gy);
    });
  }

  private reveal(gx: number, gy: number): void {
    const value = this.truth.get(gx, gy);
    if (this.discovered.get(gx, gy) !== value) {
      this.discovered.set(gx, gy, value);
      this.version++;
    }
  }
}
