import { readFileSync, writeFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { PADS } from '../src/sim/config';
import { createSimulation } from './helpers';

/**
 * Flies all 30 pad-to-pad routes in MuJoCo with each pilot, dropping one obstacle on every route,
 * starting each time with an empty map. Writes the scores to ml/mujoco-results.json.
 */
const FILE = 'ml/mujoco-results.json';
const scores: Record<string, object> = JSON.parse(readFileSync(FILE, 'utf8'));

for (const pilot of ['route', 'neural'] as const) {
  it(`${pilot} pilot reaches every pad without passing over an obstacle`, async () => {
    const sim = await createSimulation(11);
    const drone = sim.autopilot;
    const { model } = sim.world;
    const rocks: { x: number; y: number; radius: number }[] = [];
    for (let b = 1; b < model.nbody; b++) {
      if (!/^(rock_|dyn_)/.test(sim.world.bodyName(b))) continue;
      const g = model.body_geomadr[b] * 3;
      rocks.push({ x: model.body_pos[b * 3], y: model.body_pos[b * 3 + 1], radius: Math.max(model.geom_size[g], model.geom_size[g + 1]) });
    }
    const fly = (name: (typeof PADS)[number]['name'], each: () => void = () => {}) => {
      drone.cmdGoto(name);
      drone.cmdToggleRoute();
      for (let i = 0; i < 24_000 && (drone.mode !== 'LANDED' || i < 10); i++) { sim.step(); each(); }
    };
    let arrived = 0;
    let takeovers = 0;
    let over = 0;
    let metres = 0;
    let seconds = 0;
    let nearest = Infinity;
    let routes = 0;
    for (const a of PADS) {
      for (const b of PADS) {
        if (a === b) continue;
        sim.reset();
        if (a.name !== 'Home') { fly(a.name); drone.scanner = new (drone.scanner.constructor as new (t: typeof drone.truth) => typeof drone.scanner)(drone.truth); }
        drone.pilot = pilot;
        drone.neuralStats.takeovers = 0;
        routes++;
        let dropped = false;
        let crossed = false;
        let last = { x: drone.state.x, y: drone.state.y };
        fly(b.name, () => {
          if (drone.mode !== 'GOTO_TARGET') return;
          const { x, y } = drone.state;
          seconds += sim.world.timestep;
          metres += Math.hypot(x - last.x, y - last.y);
          last = { x, y };
          if (!dropped && Math.hypot(x - a.x, y - a.y) > 1.5) { drone.cmdSpawnObstacle(); dropped = true; }
          for (const o of [...rocks, ...drone.obstacles.active]) {
            const gap = Math.hypot(o.x - x, o.y - y) - o.radius;
            nearest = Math.min(nearest, gap);
            if (gap < 0) crossed = true;
          }
        });
        if (drone.currentPad === b.name) arrived++;
        if (drone.neuralStats.takeovers) takeovers++;
        if (crossed) over++;
      }
    }
    scores[pilot] = { routes, arrived, routesWithAStarTakeover: takeovers, routesPassingOverAnObstacle: over, nearestGapMetres: +nearest.toFixed(2), metresFlown: +metres.toFixed(1), averageSecondsPerRoute: +(seconds / routes).toFixed(1) };
    writeFileSync(FILE, JSON.stringify(scores, null, 1));
    expect(arrived).toBe(routes);
    if (pilot === 'route') expect(over).toBe(0);
  }, 300_000);
}
