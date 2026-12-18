import { GRID_SIZE } from './config';
import { OCCUPIED, type Cell, type OccupancyGrid } from './OccupancyGrid';

export interface PlanResult {
  planner: string;
  path: Cell[] | null;
  cost: number;
  /** Cells taken off the queue: the standard way to compare search effort. */
  expanded: number;
  milliseconds: number;
}

class MinHeap {
  private keys: number[] = [];
  private values: number[] = [];
  get length() { return this.keys.length; }

  push(key: number, value: number): void {
    const { keys, values } = this;
    let i = keys.length;
    keys.push(key); values.push(value);
    while (i > 0) {
      const parent = (i - 1) >> 1;
      if (keys[parent] <= key) break;
      keys[i] = keys[parent]; values[i] = values[parent];
      i = parent;
    }
    keys[i] = key; values[i] = value;
  }

  pop(): number {
    const { keys, values } = this;
    const top = values[0];
    const key = keys.pop()!;
    const value = values.pop()!;
    const n = keys.length;
    if (n > 0) {
      let i = 0;
      for (;;) {
        let child = 2 * i + 1;
        if (child >= n) break;
        if (child + 1 < n && keys[child + 1] < keys[child]) child++;
        if (keys[child] >= key) break;
        keys[i] = keys[child]; values[i] = values[child];
        i = child;
      }
      keys[i] = key; values[i] = value;
    }
    return top;
  }
}

const DIAGONAL = 1.414;
const STEPS: readonly [number, number, number][] = [
  [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
  [1, 1, DIAGONAL], [1, -1, DIAGONAL], [-1, 1, DIAGONAL], [-1, -1, DIAGONAL],
];
/**
 * Extra cost for cells close to an obstacle, by distance in cells (0.1 m each). The drone is about
 * 0.3 m in radius, so routes pay to come nearer than 0.5 m and only do it when there is no other way.
 */
const CLEARANCE_COST = [0, 14, 9, 5, 2, 0.7];
const CLEARANCE_CELLS = CLEARANCE_COST.length - 1;

/** Cells around an obstacle that get a clearance cost, nearest first. */
const HALO: readonly [number, number, number][] = (() => {
  const cells: [number, number, number][] = [];
  for (let dy = -CLEARANCE_CELLS; dy <= CLEARANCE_CELLS; dy++) {
    for (let dx = -CLEARANCE_CELLS; dx <= CLEARANCE_CELLS; dx++) {
      const ring = Math.floor(Math.hypot(dx, dy) + 1e-9);
      if (ring >= 1 && ring <= CLEARANCE_CELLS) cells.push([dx, dy, CLEARANCE_COST[ring]]);
    }
  }
  return cells.sort((a, b) => b[2] - a[2]);
})();

/**
 * Best-first search on the 8-connected grid. Subclasses only choose the heuristic.
 * Unknown cells count as free ("optimistic planning"), so routes can cross unexplored ground.
 */
export abstract class PathPlanner {
  abstract readonly name: string;
  protected abstract heuristic(dx: number, dy: number): number;

  plan(grid: OccupancyGrid, start: Cell, goal: Cell): PlanResult {
    const began = performance.now();
    const N = GRID_SIZE;
    const cells = grid.cells;
    const clearance = PathPlanner.clearanceCosts(cells);
    const cost = new Float64Array(N * N).fill(Infinity);
    const parent = new Int32Array(N * N).fill(-1);
    const closed = new Uint8Array(N * N);
    const from = start.gy * N + start.gx;
    const to = goal.gy * N + goal.gx;
    const h = (gx: number, gy: number) => this.heuristic(Math.abs(gx - goal.gx), Math.abs(gy - goal.gy));
    const open = new MinHeap();
    cost[from] = 0;
    open.push(h(start.gx, start.gy), from);
    let expanded = 0;

    while (open.length) {
      const current = open.pop();
      if (closed[current]) continue;
      closed[current] = 1;
      expanded++;
      if (current === to) break;
      const cx = current % N;
      const cy = (current - cx) / N;
      for (const [dx, dy, length] of STEPS) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx < 0 || ny < 0 || nx >= N || ny >= N) continue;
        const next = ny * N + nx;
        if (closed[next] || cells[next] === OCCUPIED) continue;
        const g = cost[current] + length + clearance[next];
        if (g < cost[next]) {
          cost[next] = g;
          parent[next] = current;
          open.push(g + h(nx, ny), next);
        }
      }
    }

    let path: Cell[] | null = null;
    if (closed[to]) {
      path = [];
      for (let i = to; i !== -1; i = parent[i]) path.push({ gx: i % N, gy: Math.floor(i / N) });
      path.reverse();
    }
    return { planner: this.name, path, cost: cost[to], expanded, milliseconds: performance.now() - began };
  }

  private static clearanceCosts(cells: Int8Array): Float32Array {
    const N = GRID_SIZE;
    const costs = new Float32Array(N * N);
    for (let i = 0; i < cells.length; i++) {
      if (cells[i] !== OCCUPIED) continue;
      const gx = i % N;
      const gy = (i - gx) / N;
      // Cells deep inside an obstacle cannot be the nearest one to any free cell.
      if (gx > 0 && gx < N - 1 && gy > 0 && gy < N - 1 && cells[i - 1] === OCCUPIED && cells[i + 1] === OCCUPIED
        && cells[i - N] === OCCUPIED && cells[i + N] === OCCUPIED) continue;
      for (const [dx, dy, value] of HALO) {
        const x = gx + dx;
        const y = gy + dy;
        if (x >= 0 && y >= 0 && x < N && y < N && costs[y * N + x] < value) costs[y * N + x] = value;
      }
    }
    return costs;
  }
}

/** A* with the octile-distance heuristic. */
export class AStarPlanner extends PathPlanner {
  readonly name = 'A*';
  protected heuristic(dx: number, dy: number): number {
    return Math.max(dx, dy) + (DIAGONAL - 1) * Math.min(dx, dy);
  }
}

/** Dijkstra is the same search with no heuristic: same route cost, more cells visited. */
export class DijkstraPlanner extends PathPlanner {
  readonly name = 'Dijkstra';
  protected heuristic(): number { return 0; }
}
