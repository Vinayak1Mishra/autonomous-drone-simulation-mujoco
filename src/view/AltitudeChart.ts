import type { SensorSample } from '../sim/SensorSuite';

/** Last 20 seconds of altitude: noisy barometer dots against the Kalman estimate and the truth. */
export class AltitudeChart {
  private readonly context: CanvasRenderingContext2D;
  constructor(private readonly canvas: HTMLCanvasElement) { this.context = canvas.getContext('2d')!; }

  draw(samples: readonly SensorSample[]): void {
    const ratio = Math.min(2, window.devicePixelRatio);
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (!w || !h) return;
    if (this.canvas.width !== Math.round(w * ratio)) { this.canvas.width = Math.round(w * ratio); this.canvas.height = Math.round(h * ratio); }
    const c = this.context;
    c.setTransform(ratio, 0, 0, ratio, 0, 0);
    c.clearRect(0, 0, w, h);
    const left = 24;
    const top = Math.max(2, Math.ceil(Math.max(0, ...samples.map((s) => s.truth)) + 0.3));
    const y = (v: number) => h - 8 - ((v + 0.3) / (top + 0.3)) * (h - 14);
    c.font = '10px B612, sans-serif';
    c.textBaseline = 'middle';
    c.fillStyle = '#4c4a6b';
    c.strokeStyle = '#c3c5d6';
    c.lineWidth = 1;
    for (let v = 0; v <= top; v++) {
      c.beginPath(); c.moveTo(left, y(v)); c.lineTo(w, y(v)); c.stroke();
      c.fillText(`${v} m`, 0, y(v));
    }
    if (samples.length < 2) return;
    const end = samples[samples.length - 1].t;
    const x = (t: number) => w - ((end - t) / 20) * (w - left);
    c.fillStyle = 'rgba(196,62,72,.5)';
    for (const s of samples) c.fillRect(x(s.t) - 1, y(s.raw) - 1, 2, 2);
    const line = (key: 'truth' | 'kalman', color: string, width: number) => {
      c.strokeStyle = color; c.lineWidth = width;
      c.beginPath();
      samples.forEach((s, i) => (i ? c.lineTo(x(s.t), y(s[key])) : c.moveTo(x(s.t), y(s[key]))));
      c.stroke();
    };
    line('truth', '#1d1b3a', 3);
    line('kalman', '#2fb4e6', 1.5);
  }
}
