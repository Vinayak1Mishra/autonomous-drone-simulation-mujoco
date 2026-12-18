export interface FlightEvent { t: number; event: string; message: string; pad: string; x: number; y: number; z: number; tone: 'info' | 'good' | 'warn' }

/** Keeps the trajectory and event logs that the Python version wrote to CSV files. */
export class FlightRecorder {
  readonly events: FlightEvent[] = [];
  readonly trajectory: (string | number)[][] = [];
  /** About 50 minutes of flight at 10 rows a second. */
  private static readonly MAX_ROWS = 30_000;
  private readonly listeners: ((e: FlightEvent) => void)[] = [];

  onEvent(listener: (e: FlightEvent) => void): void { this.listeners.push(listener); }

  log(event: FlightEvent): void {
    this.events.push(event);
    this.listeners.forEach((l) => l(event));
  }

  track(row: (string | number)[]): void {
    this.trajectory.push(row);
    if (this.trajectory.length > FlightRecorder.MAX_ROWS) this.trajectory.shift();
  }

  clear(): void { this.events.length = 0; this.trajectory.length = 0; }

  trajectoryCsv(): string {
    const header = 't,state,x,y,z,qw,qx,qy,qz,vx,vy,vz,fx,fy,fz';
    return [header, ...this.trajectory.map((r) => r.map((v) => (typeof v === 'number' ? +v.toFixed(4) : v)).join(','))].join('\n');
  }

  eventsCsv(): string {
    return ['t,event,pad,x,y,z', ...this.events.map((e) => [e.t.toFixed(3), e.event, e.pad, e.x.toFixed(3), e.y.toFixed(3), e.z.toFixed(3)].join(','))].join('\n');
  }
}
