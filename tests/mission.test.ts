import { readFileSync } from 'node:fs';
import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { PADS, type PadName } from '../src/sim/config';
import { MujocoWorld } from '../src/sim/MujocoWorld';
import { NO_INPUT } from '../src/sim/DroneAutopilot';
import { OCCUPIED, OccupancyGrid } from '../src/sim/OccupancyGrid';
import { AStarPlanner, DijkstraPlanner } from '../src/sim/PathPlanner';
import { Simulation } from '../src/sim/Simulation';

/** Small seeded generator, so every run of the tests is identical. */
function seeded(seed: number): () => number {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

let sim: Simulation;
const ap = () => sim.autopilot;
const events = () => sim.recorder.events.map((e) => e.event);
let maxTilt = 0;

function run(seconds: number, until: () => boolean = () => false): boolean {
  for (let i = 0; i < seconds * 200; i++) {
    sim.step();
    maxTilt = Math.max(maxTilt, Math.abs(ap().state.roll), Math.abs(ap().state.pitch));
    if (until()) return true;
  }
  return false;
}
const reach = (mode: string, seconds = 60) => expect(run(seconds, () => ap().mode === mode), `mode ${mode}, stuck in ${ap().mode}`).toBe(true);
const flyTo = (pad: PadName) => { ap().cmdGoto(pad); ap().cmdToggleRoute(); reach('LANDED'); };

beforeAll(async () => {
  const files = Object.fromEntries(['scene.xml', 'grid_pattern.png', 'rough_terrain_heightmap.png'].map((f) => [f, new Uint8Array(readFileSync(`public/sim/${f}`))]));
  sim = new Simulation(await MujocoWorld.load(files), seeded(7));
});
beforeEach(() => { sim.reset(); maxTilt = 0; });

describe('world', () => {
  it('reads the terrain the physics engine uses', () => {
    for (const [x, y] of [[-6, 2], [5.5, -6], [1, -0.5], [-1, 6.5]]) {
      const fromAbove = 5 - sim.world.ray([x, y, 5], [0, 0, -1]);
      expect(Math.abs(fromAbove - sim.world.terrainHeight(x, y))).toBeLessThan(0.02);
    }
  });
  it('has a route between every pair of pads on the full map', () => {
    const astar = new AStarPlanner();
    const dijkstra = new DijkstraPlanner();
    for (const a of PADS) for (const b of PADS) {
      if (a === b) continue;
      const args = [ap().truth, OccupancyGrid.toCell(a.x, a.y), OccupancyGrid.toCell(b.x, b.y)] as const;
      const p = astar.plan(...args);
      const q = dijkstra.plan(...args);
      expect(p.path, `${a.name} to ${b.name}`).not.toBeNull();
      expect(p.cost).toBeCloseTo(q.cost, 6);
      expect(p.expanded).toBeLessThan(q.expanded);
    }
  });
});

describe('flight', () => {
  it('takes off to 1.5 m and hovers', () => {
    ap().cmdTakeoffOrLand();
    reach('HOVER', 10);
    run(3);
    expect(Math.abs(ap().heightAboveGround - 1.5)).toBeLessThan(0.05);
  });

  it('scans a full circle', () => {
    ap().cmdTakeoffOrLand(); reach('HOVER');
    const before = ap().scanner.exploredFraction;
    ap().cmdScan(); reach('HOVER', 15);
    expect(ap().scanner.exploredFraction).toBeGreaterThan(before + 0.04);
    expect(events()).toContain('SCAN_COMPLETE');
  });

  it('visits every pad in both directions, level and on target', () => {
    for (const name of ['Pad 2', 'Pad 1', 'Pad 3', 'Pad 4', 'Pad 5', 'Home', 'Pad 1', 'Home'] as PadName[]) {
      flyTo(name);
      const pad = PADS.find((p) => p.name === name)!;
      expect(Math.hypot(ap().state.x - pad.x, ap().state.y - pad.y), name).toBeLessThan(0.12);
      expect(ap().currentPad).toBe(name);
    }
    expect(maxTilt).toBeLessThan(0.35);
    expect(ap().replans).toBeGreaterThan(0);
  });

  it('replans around an obstacle dropped on the route', () => {
    ap().cmdGoto('Pad 1'); ap().cmdToggleRoute(); reach('GOTO_TARGET');
    run(1.5);
    const before = ap().replans;
    ap().cmdSpawnObstacle();
    expect(ap().obstacles.active).toHaveLength(1);
    reach('LANDED');
    expect(ap().replans).toBeGreaterThan(before);
    expect(ap().currentPad).toBe('Pad 1');
  });

  it('recycles obstacles and never erases the rocks underneath', () => {
    const rocks = Int8Array.from(ap().truth.cells);
    for (let i = 0; i < 25; i++) ap().cmdSpawnObstacle();
    expect(ap().obstacles.active).toHaveLength(5);
    ap().truth.cells.forEach((c, i) => { if (rocks[i] === OCCUPIED) expect(c).toBe(OCCUPIED); });
  });

  it('pauses and resumes a route', () => {
    ap().cmdGoto('Pad 2'); ap().cmdToggleRoute(); reach('GOTO_TARGET'); run(2);
    ap().cmdToggleRoute();
    expect(ap().mode).toBe('HOVER');
    run(3);
    expect(Math.hypot(ap().state.vx, ap().state.vy)).toBeLessThan(0.05);
    ap().cmdToggleRoute(); reach('LANDED');
    expect(ap().currentPad).toBe('Pad 2');
  });
});

describe('manual control', () => {
  beforeEach(() => { ap().cmdTakeoffOrLand(); reach('HOVER'); });

  it('moves relative to the heading, then hovers when released', () => {
    ap().setInput({ ...NO_INPUT, turn: 1 }); run(1);
    ap().setInput({ ...NO_INPUT, forward: 1 });
    const { x, y, yaw } = ap().state;
    run(1.5);
    const s = ap().state;
    expect((s.x - x) * Math.cos(yaw) + (s.y - y) * Math.sin(yaw)).toBeGreaterThan(1.5);
    ap().setInput({ ...NO_INPUT }); reach('HOVER', 3);
  });

  it('climbs and descends within limits', () => {
    ap().setInput({ ...NO_INPUT, up: 1 }); run(6);
    expect(Math.abs(ap().heightAboveGround - 4)).toBeLessThan(0.1);
    ap().setInput({ ...NO_INPUT, up: -1 }); run(8);
    expect(ap().heightAboveGround).toBeGreaterThan(0.3);
  });

  it('stays inside the arena', () => {
    for (const input of [{ forward: 1 }, { forward: -1 }, { left: 1 }, { left: -1 }]) {
      ap().setInput({ ...NO_INPUT, up: 1, ...input }); run(14);
      expect(Math.max(Math.abs(ap().state.x), Math.abs(ap().state.y))).toBeLessThan(7.9);
    }
  });

  it('stops before hitting a rock', () => {
    // dyn_large_rock_5 stands at (-1.87, -4.18), straight ahead of the home pad.
    ap().setInput({ ...NO_INPUT, up: -1 }); run(1.5);
    ap().setInput({ ...NO_INPUT, forward: 1 }); run(4);
    expect(events()).toContain('COLLISION_GUARD');
    expect(ap().state.x).toBeLessThan(-2.4);
    expect(maxTilt).toBeLessThan(0.4);
  });

  it('takes over from the autopilot', () => {
    ap().cmdGoto('Pad 2'); ap().cmdToggleRoute(); run(1);
    ap().setInput({ ...NO_INPUT, left: 1 });
    expect(ap().mode).toBe('MANUAL');
    ap().setInput({ ...NO_INPUT }); reach('HOVER', 3);
    ap().cmdToggleRoute(); reach('LANDED');
    expect(ap().currentPad).toBe('Pad 2');
  });
});

describe('safety', () => {
  it('cuts the motors and can fly again afterwards', () => {
    ap().cmdTakeoffOrLand(); reach('HOVER');
    ap().cmdKill(); run(0.1);
    expect(ap().mode).toBe('MOTORS_CUT');
    reach('LANDED', 10);
    ap().cmdTakeoffOrLand(); reach('HOVER', 10);
  });
  it('ignores the kill switch on the ground', () => {
    ap().cmdKill(); run(0.5);
    ap().cmdTakeoffOrLand(); reach('HOVER', 10);
  });
  it('can land on top of a rock', () => {
    ap().cmdTakeoffOrLand(); reach('HOVER');
    ap().setInput({ ...NO_INPUT, forward: 1 });
    run(5, () => ap().state.x > -1.95);
    ap().cmdStop(); ap().setInput({ ...NO_INPUT }); run(1);
    ap().cmdTakeoffOrLand(); reach('LANDED', 15);
  });
  it('stops on demand', () => {
    ap().cmdGoto('Pad 2'); ap().cmdToggleRoute(); reach('GOTO_TARGET'); run(1);
    ap().cmdStop();
    expect(ap().mode).toBe('HOVER');
    expect(ap().hasRoute).toBe(false);
  });
  it('refuses commands that make no sense', () => {
    ap().cmdScan(); ap().cmdToggleRoute(); ap().cmdStop(); ap().cmdGoto('Home'); ap().setInput({ ...NO_INPUT, forward: 1 }); run(1);
    expect(ap().mode).toBe('LANDED');
  });
});

describe('sensors', () => {
  it('the Kalman filter beats the raw sensors', () => {
    flyTo('Pad 2');
    const { altitudeError: a, positionError: p } = sim.sensors;
    expect(a.raw.rmse).toBeGreaterThan(0.09);
    expect(a.kalman.rmse).toBeLessThan(a.ema.rmse);
    expect(a.kalman.rmse).toBeLessThan(0.03);
    expect(p.kalman.rmse).toBeLessThan(p.raw.rmse / 2);
  });
});

describe('demo', () => {
  it('runs from take-off to landing at home', () => {
    sim.startDemo();
    expect(run(120, () => !sim.demo.running)).toBe(true);
    expect(ap().mode).toBe('LANDED');
    expect(ap().currentPad).toBe('Home');
    for (const e of ['SCAN_COMPLETE', 'OBSTACLE', 'REPLAN_SUCCESS', 'TOUCHDOWN', 'DEMO_COMPLETE']) expect(events()).toContain(e);
    console.log('demo seconds', sim.world.time.toFixed(1), 'replans', ap().replans, 'alt rmse', sim.sensors.altitudeError.raw.rmse.toFixed(3), sim.sensors.altitudeError.ema.rmse.toFixed(3), sim.sensors.altitudeError.complementary.rmse.toFixed(3), sim.sensors.altitudeError.kalman.rmse.toFixed(3), 'occupied', ap().truth.count(OCCUPIED));
  });
});
