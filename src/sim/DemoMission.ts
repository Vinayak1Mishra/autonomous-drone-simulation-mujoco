import type { DroneAutopilot } from './DroneAutopilot';

interface Step { caption: string; start(d: DroneAutopilot): void; done(d: DroneAutopilot, elapsed: number): boolean }

/** A scripted flight that shows every feature, so a visitor can watch before taking the controls. */
export class DemoMission {
  running = false;
  private index = 0;
  private startedAt = 0;

  private readonly steps: Step[] = [
    { caption: 'Take-off: the PID controller lifts the drone to 1.5 m.', start: (d) => d.cmdTakeoffOrLand(), done: (d) => d.mode === 'HOVER' },
    { caption: 'Scan: one turn reveals the ground inside the 2.5 m sensor range.', start: (d) => d.cmdScan(), done: (d) => d.mode === 'HOVER' },
    { caption: 'Plan: A* finds a route to Pad 2 across ground it has not seen yet.', start: (d) => d.cmdGoto('Pad 2'), done: (_, t) => t > 2.5 },
    { caption: 'Fly: new rocks appear on the map as the drone moves.', start: (d) => d.cmdToggleRoute(), done: (d, t) => t > 2.5 || d.mode !== 'GOTO_TARGET' },
    { caption: 'Challenge: an obstacle drops onto the route, so the drone replans in flight.', start: (d) => d.cmdSpawnObstacle(), done: (d) => d.mode === 'LANDED' },
    { caption: 'Machine learning: a trained neural network steers the drone home.', start: (d) => { d.pilot = 'neural'; d.cmdGoto('Home'); d.cmdToggleRoute(); }, done: (d) => d.mode === 'LANDED' },
  ];

  get caption(): string { return this.running ? this.steps[this.index].caption : ''; }
  get progress(): { step: number; total: number } { return { step: this.index + 1, total: this.steps.length }; }

  start(drone: DroneAutopilot): void {
    drone.reset();
    this.running = true;
    this.index = 0;
    this.begin(drone);
  }

  stop(): void { this.running = false; }

  step(drone: DroneAutopilot): void {
    if (!this.running) return;
    if (!this.steps[this.index].done(drone, drone.world.time - this.startedAt)) return;
    if (++this.index >= this.steps.length) {
      this.running = false;
      this.index = 0;
      drone.pilot = 'route';
      drone.notify('DEMO_COMPLETE', 'Demo finished. Your turn: press L to take off.', 'good');
      return;
    }
    this.begin(drone);
  }

  private begin(drone: DroneAutopilot): void {
    this.startedAt = drone.world.time;
    this.steps[this.index].start(drone);
  }
}
