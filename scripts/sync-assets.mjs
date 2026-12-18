// Copies the Python project's scene, textures and reports into /public so the website and the
// desktop simulation always use exactly the same world. Runs before every dev start and build.
import { copyFileSync, existsSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = join(dirname(fileURLToPath(import.meta.url)), '..');
const source = join(root, 'Mujoco Drone Simulation');
const files = {
  sim: ['scene.xml', 'grid_pattern.png', 'rough_terrain_heightmap.png'],
  docs: ['project_report.pdf', 'drone_operations_manual.pdf', 'benchmark_comparison.png', 'sensor_filtering_analysis.png'],
};
if (!existsSync(source)) {
  console.log('[sync] Python project folder not found, using the copies already in /public');
} else {
  for (const [folder, names] of Object.entries(files)) {
    mkdirSync(join(root, 'public', folder), { recursive: true });
    for (const name of names) copyFileSync(join(source, name), join(root, 'public', folder, name));
  }
  const curve = join(root, 'ml', 'training_curve.png');
  if (existsSync(curve)) copyFileSync(curve, join(root, 'public', 'docs', 'training_curve.png'));
  console.log('[sync] Scene and documents copied to /public');
}
