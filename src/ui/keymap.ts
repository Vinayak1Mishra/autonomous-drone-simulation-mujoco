export interface KeyInfo { code: string; cap: string; label: string; help: string }
export interface KeyGroup { title: string; layout: 'list' | 'arrows' | 'pads'; keys: KeyInfo[] }

const k = (code: string, cap: string, label: string, help: string): KeyInfo => ({ code, cap, label, help });

/** Single source for the control panel, the help table and the keyboard. */
export const KEY_GROUPS: KeyGroup[] = [
  {
    title: 'Fly', layout: 'list', keys: [
      k('KeyL', 'L', 'Take off / land', 'Take off. In the air: land right here'),
      k('Space', 'Space', 'Stop and hover', 'Stop everything and hold position'),
      k('KeyK', 'K', 'Kill motors', 'Cut the motors. The drone falls'),
    ],
  },
  {
    title: 'Move, hold the key', layout: 'arrows', keys: [
      k('KeyQ', 'Q', 'Turn left', 'Turn left'),
      k('ArrowUp', '▲', 'Forward', 'Fly forward'),
      k('KeyE', 'E', 'Turn right', 'Turn right'),
      k('KeyW', 'W', 'Up', 'Climb, up to 4 m'),
      k('ArrowLeft', '◀', 'Left', 'Slide left'),
      k('ArrowDown', '▼', 'Back', 'Fly backward'),
      k('ArrowRight', '▶', 'Right', 'Slide right'),
      k('KeyX', 'X', 'Down', 'Descend, down to 0.4 m'),
    ],
  },
  {
    title: 'Autopilot', layout: 'list', keys: [
      k('KeyC', 'C', 'Scan the ground', 'Turn once and map the ground'),
      k('KeyS', 'S', 'Start / pause route', 'Start or pause the planned route'),
    ],
  },
  {
    title: 'Plan a route to', layout: 'pads', keys: [
      k('Digit1', '1', 'Pad 1', 'Plan a route to Pad 1'),
      k('Digit2', '2', 'Pad 2', 'Plan a route to Pad 2'),
      k('Digit3', '3', 'Pad 3', 'Plan a route to Pad 3'),
      k('Digit4', '4', 'Pad 4', 'Plan a route to Pad 4'),
      k('Digit5', '5', 'Pad 5', 'Plan a route to Pad 5'),
      k('KeyH', 'H', 'Home', 'Plan a route home'),
    ],
  },
  {
    title: 'Test it', layout: 'list', keys: [
      k('KeyO', 'O', 'Drop an obstacle', 'Drop an obstacle, on the route if flying one'),
      k('KeyR', 'R', 'Random obstacles', 'Turn random obstacles on or off'),
      k('KeyP', 'P', 'Planner', 'Switch between A* and Dijkstra'),
      k('KeyB', 'B', 'Pilot', 'Choose who flies: the planned route or the neural network'),
    ],
  },
  {
    title: 'View', layout: 'list', keys: [
      k('KeyV', 'V', 'Camera', 'Next camera: chase, orbit, top, onboard'),
      k('KeyN', 'N', 'Watch the demo', 'Play the demo flight'),
      k('KeyT', 'T', 'Start over', 'Put everything back to the start'),
    ],
  },
];
