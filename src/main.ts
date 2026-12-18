import '@fontsource/b612/400.css';
import '@fontsource/b612/700.css';
import '@fontsource/b612-mono/400.css';
import './style.css';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { MujocoWorld, type WorldFiles } from './sim/MujocoWorld';
import { Simulation } from './sim/Simulation';
import { Cockpit } from './ui/Cockpit';
import { SceneView } from './view/SceneView';

const $ = <T extends HTMLElement>(selector: string): T => document.querySelector<T>(selector)!;

/** Downloads a file and reports how many bytes have arrived. */
async function download(url: string, onBytes: (n: number) => void): Promise<Uint8Array> {
  const response = await fetch(url);
  if (!response.ok || !response.body) throw new Error(`Could not download ${url} (${response.status})`);
  const reader = response.body.getReader();
  const chunks: Uint8Array[] = [];
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    onBytes(value.length);
  }
  return new Uint8Array(await new Blob(chunks as BlobPart[]).arrayBuffer());
}

async function loadWorld(): Promise<MujocoWorld> {
  const names = ['scene.xml', 'grid_pattern.png', 'rough_terrain_heightmap.png'];
  const expected = 6_300_000;
  let received = 0;
  const onBytes = (n: number) => {
    received += n;
    $<HTMLProgressElement>('#loading progress').value = Math.min(98, (received / expected) * 100);
  };
  const [wasmBinary, ...data] = await Promise.all([download(wasmUrl, onBytes), ...names.map((n) => download(`/sim/${n}`, onBytes))]);
  $('#loading span').textContent = 'Starting the physics engine';
  const files: WorldFiles = Object.fromEntries(names.map((n, i) => [n, data[i]]));
  return MujocoWorld.load(files, { wasmBinary });
}

function save(name: string, text: string): void {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(new Blob([text], { type: 'text/csv' }));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

function runLoop(sim: Simulation, view: SceneView, cockpit: Cockpit): void {
  const dt = sim.world.timestep;
  let last = performance.now();
  let owed = 0;
  let lastRefresh = 0;
  const frame = (now: number) => {
    requestAnimationFrame(frame);
    // Fixed physics steps, as many as real time asks for. A slow device slows down instead of skipping.
    owed = Math.min(owed + (now - last) / 1000, 0.1);
    last = now;
    while (owed >= dt) { sim.step(); owed -= dt; }
    view.render(now);
    if (now - lastRefresh > 100) { lastRefresh = now; cockpit.refresh(); }
  };
  requestAnimationFrame(frame);
}

async function main(): Promise<void> {
  const [world] = await Promise.all([loadWorld(), document.fonts.load('700 40px B612').catch(() => [])]);
  const sim = new Simulation(world);
  const view = new SceneView($('#scene'), sim);
  const cockpit = new Cockpit(sim, view);
  runLoop(sim, view, cockpit);

  const leaveWelcome = () => {
    $('#welcome').hidden = true;
    cockpit.input.enabled = true;
  };
  const openDialog = (id: string) => {
    cockpit.input.releaseAll();
    cockpit.input.enabled = false;
    $<HTMLDialogElement>(id).showModal();
  };
  document.querySelectorAll('dialog').forEach((d) => {
    d.addEventListener('close', () => { cockpit.input.enabled = !!$('#welcome').hidden; });
    d.addEventListener('click', (e) => { if (e.target === d) d.close(); });
  });

  const actions: Record<string, () => void> = {
    demo: () => { leaveWelcome(); cockpit.startDemo(); },
    fly: leaveWelcome,
    guide: () => openDialog('#guide'),
    about: () => openDialog('#about'),
    'save-flight': () => save('flight_trajectory.csv', sim.recorder.trajectoryCsv()),
    'save-events': () => save('detection_log.csv', sim.recorder.eventsCsv()),
    'save-map': () => {
      const { discovered } = sim.autopilot.scanner;
      const rows = Array.from({ length: discovered.size }, (_, gy) => Array.from({ length: discovered.size }, (_, gx) => discovered.get(gx, gy)).join(','));
      save('occupancy_grid.csv', rows.join('\n'));
    },
  };
  document.querySelectorAll<HTMLButtonElement>('button[data-action]').forEach((b) =>
    b.addEventListener('click', () => { actions[b.dataset.action!](); b.blur(); }));

  $('#loading').hidden = true;
  $('#start').hidden = false;
  $<HTMLButtonElement>('#start .primary').focus();
  if (import.meta.env.DEV || location.hash === '#debug') Object.assign(window, { sim, view });
}

main().catch((error) => {
  console.error(error);
  $('#loading progress').hidden = true;
  $('#loading span').textContent = !document.createElement('canvas').getContext('webgl2')
    ? 'This browser has no 3D graphics (WebGL 2). Try a recent Chrome, Edge, Firefox or Safari, with hardware acceleration on.'
    : 'The simulator could not start. Check your connection and reload the page.';
  $('#welcome-note').hidden = true;
});
