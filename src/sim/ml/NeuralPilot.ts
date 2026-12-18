import { GRID_SIZE } from '../config';
import { OCCUPIED, OccupancyGrid } from '../OccupancyGrid';

export interface PilotWeights { inputs: number; hidden: number; weights: number[][] }

export interface PilotDecision {
  /** World-frame direction to fly, after the safety check. */
  heading: number;
  /** What the network asked for before the safety check. */
  wanted: number;
  corrected: boolean;
  goalBearing: number;
  /** Free distance in each direction, 0 to 1, starting at the goal bearing. */
  ranges: Float64Array;
}

const SECTORS = 16;

const RAYS = 48;
const REACH = 2.5;
const EDGE = 7.6;

/**
 * A small neural network that steers the drone. It was trained in Python (see /ml) to imitate a
 * planner that knows the whole map, while seeing only what the scanner has discovered.
 * A safety layer turns its choice away from anything already known to be in the way.
 */
export class NeuralPilot {
  static readonly RAYS = RAYS;
  static readonly REACH = REACH;
  private readonly input: Float64Array;
  private readonly trail: { x: number; y: number }[] = [];

  constructor(private readonly model: PilotWeights) {
    if (model.inputs !== RAYS + 3 + SECTORS) throw new Error('Neural pilot weights do not match this version');
    this.input = new Float64Array(model.inputs);
  }

  get parameters(): number { return this.model.weights.reduce((n, w) => n + w.length, 0); }

  /** Forgets the places visited. Call at the start of every leg. */
  forget(): void { this.trail.length = 0; }

  /** Records a visited place. Call once for every step flown. */
  remember(x: number, y: number): void { this.trail.push({ x, y }); }

  decide(map: OccupancyGrid, x: number, y: number, goal: { x: number; y: number }, heading: number): PilotDecision {
    const bearing = Math.atan2(goal.y - y, goal.x - x);
    const distance = Math.hypot(goal.x - x, goal.y - y);
    for (let i = 0; i < RAYS; i++) {
      const a = bearing + (2 * Math.PI * i) / RAYS;
      const c = Math.cos(a);
      const s = Math.sin(a);
      let r = 0;
      while (r < REACH && !NeuralPilot.blocked(map, x + c * (r + 0.05), y + s * (r + 0.05))) r += 0.05;
      this.input[i] = Math.min(r, REACH) / REACH;
    }
    this.input[RAYS] = Math.min(5, distance) / 5;
    this.input[RAYS + 1] = Math.cos(heading - bearing);
    this.input[RAYS + 2] = Math.sin(heading - bearing);
    // Memory: how much the drone has already been in each direction, ignoring the last 1.5 seconds.
    this.input.fill(0, RAYS + 3);
    for (let k = 0; k < this.trail.length - 15; k++) {
      const dx = this.trail[k].x - x;
      const dy = this.trail[k].y - y;
      if (dx * dx + dy * dy > 2.25) continue;
      const turn = Math.floor(((Math.atan2(dy, dx) - bearing) / (2 * Math.PI)) * SECTORS + 0.5);
      const i = RAYS + 3 + (((turn % SECTORS) + SECTORS) % SECTORS);
      this.input[i] = Math.min(1, this.input[i] + 0.1);
    }
    const [along, across] = this.forward(this.input);
    const wanted = bearing + Math.atan2(across, along);
    const safe = NeuralPilot.shield(map, x, y, wanted, distance);
    return { heading: safe, wanted, corrected: safe !== wanted, goalBearing: bearing, ranges: this.input.slice(0, RAYS) };
  }

  /** Two tanh layers, then a linear output. */
  forward(input: ArrayLike<number>): number[] {
    const { hidden, weights: [w1, b1, w2, b2, w3, b3] } = this.model;
    const layer = (w: number[], b: number[], v: ArrayLike<number>, size: number, squash: boolean) =>
      Array.from({ length: size }, (_, i) => {
        let sum = b[i];
        for (let j = 0; j < v.length; j++) sum += w[i * v.length + j] * v[j];
        return squash ? Math.tanh(sum) : sum;
      });
    return layer(w3, b3, layer(w2, b2, layer(w1, b1, input, hidden, true), hidden, true), 2, false);
  }

  private static blocked(map: OccupancyGrid, x: number, y: number): boolean {
    if (Math.abs(x) > EDGE || Math.abs(y) > EDGE) return true;
    const c = OccupancyGrid.toCell(x, y);
    return map.cells[c.gy * GRID_SIZE + c.gx] === OCCUPIED;
  }

  hasRoomAhead(map: OccupancyGrid, from: { x: number; y: number }, goal: { x: number; y: number }, heading: number): boolean {
    return NeuralPilot.hasRoom(map, from.x, from.y, heading, Math.hypot(goal.x - from.x, goal.y - from.y));
  }

  private static hasRoom(map: OccupancyGrid, x: number, y: number, a: number, goalDistance: number): boolean {
    const c = Math.cos(a);
    const s = Math.sin(a);
    for (let k = 1; k < 10; k++) {
      const r = 0.05 * k;
      if (r > goalDistance) break;
      for (const side of [-0.15, 0, 0.15]) {
        if (NeuralPilot.blocked(map, x + c * r - s * side, y + s * r + c * side)) return false;
      }
    }
    return true;
  }

  private static shield(map: OccupancyGrid, x: number, y: number, a: number, goalDistance: number): number {
    for (let k = 0; k < 13; k++) {
      for (const sign of [1, -1]) {
        const b = a + (sign * k * Math.PI) / 12;
        if (NeuralPilot.hasRoom(map, x, y, b, goalDistance)) return k === 0 ? a : b;
      }
    }
    return a;
  }
}
