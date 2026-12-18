import type { ManualInput } from '../sim/DroneAutopilot';

type Axis = keyof ManualInput;

/** Keys that work while held down. */
const HOLD: Record<string, [Axis, number]> = {
  ArrowUp: ['forward', 1], ArrowDown: ['forward', -1],
  ArrowLeft: ['left', 1], ArrowRight: ['left', -1],
  KeyQ: ['turn', 1], KeyE: ['turn', -1],
  KeyW: ['up', 1], KeyX: ['up', -1],
};

/**
 * Turns the keyboard and the on-screen keys into the same stream of key codes,
 * so a tap on a phone does exactly what a key press does.
 */
export class InputController {
  readonly held = new Set<string>();
  enabled = false;

  constructor(private readonly onPress: (code: string) => void, private readonly onSticks: (input: ManualInput) => void) {
    window.addEventListener('keydown', (e) => {
      if (!this.enabled || e.ctrlKey || e.metaKey || e.altKey) return;
      const known = document.querySelector(`[data-key="${e.code}"]`);
      if (!known) return;
      e.preventDefault();
      if (!e.repeat) this.press(e.code);
    });
    window.addEventListener('keyup', (e) => this.release(e.code));
    window.addEventListener('blur', () => this.releaseAll());
  }

  static isHold(code: string): boolean { return code in HOLD; }

  /** Connects an on-screen key. */
  bind(button: HTMLButtonElement): void {
    const code = button.dataset.key!;
    if (InputController.isHold(code)) {
      button.addEventListener('pointerdown', (e) => {
        if (!this.enabled) return;
        button.setPointerCapture(e.pointerId);
        this.press(code);
      });
      for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) button.addEventListener(type, () => this.release(code));
      button.addEventListener('contextmenu', (e) => e.preventDefault());
    } else {
      button.addEventListener('click', () => { if (this.enabled) this.onPress(code); button.blur(); });
    }
  }

  press(code: string): void {
    if (InputController.isHold(code)) { this.held.add(code); this.emit(); } else this.onPress(code);
    this.paint(code, true);
    if (!InputController.isHold(code)) setTimeout(() => this.paint(code, false), 140);
  }

  release(code: string): void {
    if (!this.held.delete(code)) return;
    this.paint(code, false);
    this.emit();
  }

  releaseAll(): void { [...this.held].forEach((code) => this.release(code)); }

  private emit(): void {
    const input: ManualInput = { forward: 0, left: 0, up: 0, turn: 0 };
    for (const code of this.held) { const [axis, value] = HOLD[code]; input[axis] += value; }
    this.onSticks(input);
  }

  private paint(code: string, down: boolean): void {
    document.querySelectorAll(`[data-key="${code}"]`).forEach((el) => el.classList.toggle('down', down));
  }
}
