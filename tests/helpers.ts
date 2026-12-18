import { readFileSync } from 'node:fs';
import { MujocoWorld } from '../src/sim/MujocoWorld';
import { Simulation } from '../src/sim/Simulation';

/** Small seeded generator, so every run of the tests is identical. */
export function seeded(seed: number): () => number {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export async function createSimulation(seed: number): Promise<Simulation> {
  const files = Object.fromEntries(['scene.xml', 'grid_pattern.png', 'rough_terrain_heightmap.png'].map((f) => [f, new Uint8Array(readFileSync(`public/sim/${f}`))]));
  return new Simulation(await MujocoWorld.load(files), seeded(seed));
}
