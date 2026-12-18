# Neon Grid Drone

An autonomous drone that crosses rough, unknown ground: it scans, maps, plans a route, avoids obstacles and lands by itself. It runs on the **real MuJoCo physics engine**, both as a Python desktop app and as a website.

## Put it live on Vercel

1. Unzip this folder.
2. Create a new, empty repository on GitHub and upload everything in this folder to it.
3. Go to [vercel.com/new](https://vercel.com/new) and import that repository.
4. Change nothing. Vercel reads `vercel.json` and detects Vite.
5. Press **Deploy**.

Or without GitHub, from a terminal in this folder:

```bash
npx vercel --prod
```

No server, database or environment variables are needed.

## Run the website on your computer

You need [Node.js](https://nodejs.org) 22 or newer.

```bash
npm install
npm run dev
```

Open the address it prints, usually http://localhost:5173.

| Command | What it does |
| --- | --- |
| `npm run build` | Builds the site into `dist/` |
| `npm run preview` | Serves the built site |
| `npm test` | Flies full missions in the real engine and checks the results |

## Keys on the website

Every key is also a button on screen, so phones and tablets work too. The key to press next lights up yellow.

| Key | Action |
| --- | --- |
| `L` | Take off. In the air: land right here |
| `Space` | Stop everything and hover |
| `K` | Kill the motors |
| `↑` `↓` `←` `→` | Fly forward, back, left, right (hold) |
| `Q` `E` | Turn left, right (hold) |
| `W` `X` | Climb, descend (hold) |
| `C` | Scan the ground: one full turn |
| `1` to `5`, `H` | Plan a route to a pad, or home |
| `S` | Start or pause the route |
| `O` | Drop an obstacle, on the route if one is being flown |
| `R` | Random obstacles on or off |
| `P` | Switch between A* and Dijkstra |
| `V` | Next camera |
| `N` | Watch the demo |
| `T` | Start over |

**First flight:** `L`, then `C`, then `2`, then `S`. Press `O` on the way to see it replan.

## Run the Python desktop version

It is in the `Mujoco Drone Simulation` folder.

- Windows: double-click `run.bat`
- macOS or Linux: `./run.sh`

It uses the same keys for `L C S O K P R 1-5 H`. The MuJoCo window only reports key presses, not holds, so manual flight moves in steps: arrow keys (0.5 m), `PageUp` and `PageDown` (0.25 m), `,` and `.` (30° turn), `Space` (stop).

## How the code is organised

```
src/sim/        The simulation. No browser code, so the tests can run it directly.
  MujocoWorld             The only class that talks to the physics engine
  DronePhysicsController  PID controller: forces and torques only
  DroneAutopilot          State machine, with one command method per key
  behaviors/              Behaviour base class, its six subclasses and BehaviorManager
  PathPlanner             Abstract search, with AStarPlanner and DijkstraPlanner
  OccupancyGrid, TerrainScanner, DynamicObstacleManager
  SensorSuite             Noisy sensors, with EMA, complementary and Kalman filters
  Simulation, DemoMission, FlightRecorder
src/view/       3D scene, map and chart
src/ui/         Panels, keys and the next-step guide
tests/          Full missions flown in the real engine
Mujoco Drone Simulation/   The Python project
```

`npm run dev` and `npm run build` copy `scene.xml` and the terrain from the Python folder, so both versions always share one world.

## What changed in the Python version

Nothing was removed. These bugs were fixed:

- **The drone tipped 60 to 70° when flying west** (Pad 2 to Pad 1). The stabilising torque ignored the heading. It now stays level.
- **Rocks disappeared after the first run.** The discovered map overwrote the true map, so later runs had almost nothing to avoid. The true map is now built from the MuJoCo model every time.
- **The autopilot's ground height did not match the terrain**: it was mirrored and had no craters. Both now use the same heightmap.
- **Pressing K on the ground cancelled the next take-off.**
- **Landing on a rock never finished**, and normal landings hit the ground at about 2 m/s. Landings are now soft and always complete.
- **Obstacles could appear on a landing pad**, and recycling one erased the rocks under it.
- **The terrain scan was slow.** A simulation step now takes well under 1 ms.
- `run.bat` did not install `matplotlib`, which the simulation needs.

Manual flight, `requirements.txt` and `run.sh` are new.

## Credits

The original Python simulation's Git history is by Vinayak Mishra ([repository](https://github.com/Vinayak1Mishra/autonomous-drone-simulation-mujoco)). Physics by [MuJoCo](https://mujoco.org) (Apache 2.0), 3D by [three.js](https://threejs.org) (MIT), typeface B612 (SIL OFL).
