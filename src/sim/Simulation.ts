import { DemoMission } from './DemoMission';
import { DroneAutopilot } from './DroneAutopilot';
import { FlightRecorder } from './FlightRecorder';
import type { MujocoWorld } from './MujocoWorld';
import { SensorSuite } from './SensorSuite';

/** Ties the parts together and advances them in the right order. Has no knowledge of the browser. */
export class Simulation {
  readonly recorder = new FlightRecorder();
  readonly autopilot: DroneAutopilot;
  readonly demo = new DemoMission();
  sensors: SensorSuite;

  constructor(readonly world: MujocoWorld, private readonly random: () => number = Math.random) {
    this.autopilot = new DroneAutopilot(world, this.recorder, random);
    this.sensors = new SensorSuite(world, random);
  }

  step(): void {
    this.demo.step(this.autopilot);
    this.autopilot.step();
    this.world.step();
    this.sensors.step();
  }

  reset(): void {
    this.demo.stop();
    this.autopilot.reset();
    this.sensors = new SensorSuite(this.world, this.random);
  }

  startDemo(): void {
    this.demo.start(this.autopilot);
    this.sensors = new SensorSuite(this.world, this.random);
  }
}
