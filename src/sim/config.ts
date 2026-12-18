/** Constants shared by every module. Values match the original Python simulation. */

export type PadName = 'Home' | 'Pad 1' | 'Pad 2' | 'Pad 3' | 'Pad 4' | 'Pad 5';

export interface Pad { name: PadName; x: number; y: number; radius: number; key: string }

export const PADS: readonly Pad[] = [
  { name: 'Home', x: -4, y: -4, radius: 0.6, key: 'H' },
  { name: 'Pad 1', x: -4, y: 4, radius: 0.4, key: '1' },
  { name: 'Pad 2', x: 4, y: 4, radius: 0.4, key: '2' },
  { name: 'Pad 3', x: 4, y: -4, radius: 0.4, key: '3' },
  { name: 'Pad 4', x: 0, y: 2, radius: 0.4, key: '4' },
  { name: 'Pad 5', x: 0, y: -2, radius: 0.4, key: '5' },
];

export const padByName = (name: PadName): Pad => PADS.find((p) => p.name === name)!;

/** The arena spans -8 m to +8 m on both axes. */
export const ARENA_HALF = 8;
export const GRID_SIZE = 160;

export const FLIGHT = {
  hoverHeight: 1.5,
  restingHeight: 0.12,
  cruiseSpeed: 1.4,
  scanSpeed: 1.8,
  /** Vertical setpoint speed while landing, so touchdowns are soft. */
  descentRate: 0.9,
  manualSpeed: 1.8,
  manualYawRate: 1.5,
  manualClimbRate: 0.9,
  minAltitude: 0.4,
  maxAltitude: 4,
  arrivalRadius: 0.3,
  /** Manual flight stops this far from the arena edge. */
  boundary: 7.4,
} as const;

export const SENSOR = { radius: 2.5, fov: Math.PI / 2 } as const;

/** Terrain above this height is treated as impassable on the map. */
export const STEEP_TERRAIN = 0.22;

export const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));

/**
 * Look before you fly: the scanner only sees forwards, so the drone slows down until its nose
 * points where it is going. Returns the speed for a given direction of travel.
 */
export const cruiseSpeed = (yaw: number, heading: number) =>
  FLIGHT.cruiseSpeed * clamp((Math.cos(heading - yaw) - 0.5) / 0.4, 0.06, 1);

export const wrapAngle = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
