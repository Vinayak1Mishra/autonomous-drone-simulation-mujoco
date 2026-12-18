import type { DroneAutopilot } from '../sim/DroneAutopilot';

export interface Advice { text: string; keys: string[] }

const PAD_KEYS = ['Digit1', 'Digit2', 'Digit3', 'Digit4', 'Digit5', 'KeyH'];
const MOVE_KEYS = ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'];

/** Works out what the visitor can usefully do next, and which keys to light up. */
export class FlightGuide {
  private hasScanned = false;
  private hasDropped = false;

  notice(event: string): void {
    if (event === 'SCAN_COMPLETE') this.hasScanned = true;
    if (event === 'OBSTACLE') this.hasDropped = true;
  }

  advise(drone: DroneAutopilot): Advice {
    const pad = drone.targetPad;
    switch (drone.mode) {
      case 'LANDED':
        return drone.hasRoute
          ? { text: `Press S to take off and fly to ${pad}.`, keys: ['KeyS'] }
          : { text: 'Press L to take off.', keys: ['KeyL'] };
      case 'TAKEOFF': return { text: 'Climbing to 1.5 m.', keys: [] };
      case 'HOVER':
        if (drone.hasRoute) return { text: `Route to ${pad} is ready. Press S to fly it.`, keys: ['KeyS'] };
        if (!this.hasScanned) return { text: 'Press C to scan the ground, or use the arrow keys to fly.', keys: ['KeyC', ...MOVE_KEYS] };
        return { text: 'Choose a pad with 1 to 5 or H, or fly with the arrow keys.', keys: PAD_KEYS };
      case 'SCANNING': return { text: 'Scanning. Watch the map fill in.', keys: [] };
      case 'GOTO_TARGET':
        return this.hasDropped
          ? { text: `Flying to ${pad}. Space stops, S pauses.`, keys: ['Space'] }
          : { text: 'Press O to drop an obstacle on the route and watch it replan.', keys: ['KeyO'] };
      case 'MANUAL': return { text: 'You have control. Release the keys to hover, L to land.', keys: ['KeyL'] };
      case 'AUTOLAND': return { text: `Landing on ${pad}.`, keys: [] };
      case 'LANDING': return { text: 'Landing here.', keys: [] };
      case 'MOTORS_CUT': return { text: 'Motors off. Wait for the drone to come to rest.', keys: [] };
    }
  }
}
