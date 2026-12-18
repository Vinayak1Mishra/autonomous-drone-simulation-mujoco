import { ARENA_HALF, GRID_SIZE, PADS, SENSOR, type PadName } from '../sim/config';
import type { DroneAutopilot } from '../sim/DroneAutopilot';

/** Top-down view of what the drone has discovered. Click a pad to plan a route to it. */
export class MiniMap {
  private readonly context: CanvasRenderingContext2D;
  private readonly cells = document.createElement('canvas');
  private drawn: { scanner: unknown; version: number } = { scanner: null, version: -1 };

  constructor(private readonly canvas: HTMLCanvasElement, onPad: (name: PadName) => void) {
    this.context = canvas.getContext('2d')!;
    this.cells.width = this.cells.height = GRID_SIZE;
    const hit = (e: MouseEvent) => {
      const r = canvas.getBoundingClientRect();
      const x = ((e.clientX - r.left) / r.width) * 2 * ARENA_HALF - ARENA_HALF;
      const y = ARENA_HALF - ((e.clientY - r.top) / r.height) * 2 * ARENA_HALF;
      return PADS.find((p) => Math.hypot(p.x - x, p.y - y) < 1.1);
    };
    canvas.addEventListener('click', (e) => { const pad = hit(e); if (pad) onPad(pad.name); });
    canvas.addEventListener('mousemove', (e) => { canvas.style.cursor = hit(e) ? 'pointer' : 'default'; });
  }

  draw(drone: DroneAutopilot): void {
    const size = Math.round(this.canvas.clientWidth * Math.min(2, window.devicePixelRatio));
    if (!size) return;
    if (this.canvas.width !== size) this.canvas.width = this.canvas.height = size;
    this.refreshCells(drone);
    const c = this.context;
    const s = size / (2 * ARENA_HALF);
    const px = (x: number) => (x + ARENA_HALF) * s;
    const py = (y: number) => (ARENA_HALF - y) * s;
    c.imageSmoothingEnabled = false;
    c.drawImage(this.cells, 0, 0, size, size);

    for (const o of drone.obstacles.active) {
      c.fillStyle = '#ff3fd0';
      c.beginPath(); c.arc(px(o.x), py(o.y), o.radius * s, 0, 7); c.fill();
    }
    if (drone.path.length > 1) {
      c.strokeStyle = drone.neuralLeg ? 'rgba(43,255,136,.35)' : drone.routeActive ? '#2bff88' : '#ffc400';
      c.lineWidth = 0.16 * s;
      c.lineJoin = 'round';
      c.beginPath();
      drone.path.forEach((p, i) => (i ? c.lineTo(px(p.x), py(p.y)) : c.moveTo(px(p.x), py(p.y))));
      c.stroke();
    }
    c.textAlign = 'center';
    c.textBaseline = 'middle';
    for (const pad of PADS) {
      c.fillStyle = drone.targetPad === pad.name ? '#ffc400' : '#00d8f0';
      c.beginPath(); c.arc(px(pad.x), py(pad.y), 0.62 * s, 0, 7); c.fill();
      c.fillStyle = drone.targetPad === pad.name ? '#04101c' : '#04101c';
      c.font = `700 ${0.8 * s}px B612, sans-serif`;
      c.fillText(pad.key, px(pad.x), py(pad.y) + 0.05 * s);
    }
    const { x, y, yaw } = drone.state;
    const d = drone.decision;
    if (d) {
      // What the network sees: free distance in every direction, and the way it chose.
      const n = d.ranges.length;
      c.strokeStyle = 'rgba(255,196,0,.55)';
      c.lineWidth = 0.05 * s;
      c.beginPath();
      d.ranges.forEach((r, i) => {
        const a = d.goalBearing + (2 * Math.PI * i) / n;
        c.moveTo(px(x), py(y)); c.lineTo(px(x + Math.cos(a) * r * 2.5), py(y + Math.sin(a) * r * 2.5));
      });
      c.stroke();
      c.strokeStyle = '#ffc400';
      c.lineWidth = 0.2 * s;
      c.beginPath(); c.moveTo(px(x), py(y)); c.lineTo(px(x + Math.cos(d.heading) * 1.6), py(y + Math.sin(d.heading) * 1.6)); c.stroke();
    }
    c.save();
    c.translate(px(x), py(y));
    c.rotate(-yaw);
    if (drone.airborne) {
      c.fillStyle = 'rgba(0,220,255,.28)';
      c.beginPath(); c.moveTo(0, 0); c.arc(0, 0, SENSOR.radius * s, -SENSOR.fov / 2, SENSOR.fov / 2); c.fill();
    }
    c.fillStyle = '#ffffff';
    c.strokeStyle = '#04101c';
    c.lineWidth = 0.1 * s;
    c.beginPath(); c.moveTo(0.62 * s, 0); c.lineTo(-0.42 * s, 0.42 * s); c.lineTo(-0.2 * s, 0); c.lineTo(-0.42 * s, -0.42 * s); c.closePath(); c.fill(); c.stroke();
    c.restore();
  }

  private refreshCells({ scanner }: DroneAutopilot): void {
    if (this.drawn.scanner === scanner && this.drawn.version === scanner.version) return;
    this.drawn = { scanner, version: scanner.version };
    const context = this.cells.getContext('2d')!;
    const image = context.createImageData(GRID_SIZE, GRID_SIZE);
    const colors: Record<string, [number, number, number]> = { '-1': [25, 33, 46], '0': [10, 66, 98], '1': [230, 70, 70] };
    for (let gy = 0; gy < GRID_SIZE; gy++) {
      for (let gx = 0; gx < GRID_SIZE; gx++) {
        const i = ((GRID_SIZE - 1 - gy) * GRID_SIZE + gx) * 4;
        const [r, g, b] = colors[scanner.discovered.get(gx, gy)];
        image.data[i] = r; image.data[i + 1] = g; image.data[i + 2] = b; image.data[i + 3] = 255;
      }
    }
    context.putImageData(image, 0, 0);
  }
}
