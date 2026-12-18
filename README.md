# Neon Grid Drone

An autonomous drone that crosses rough, unknown ground: it scans, maps, plans a route with A*, avoids obstacles and lands by itself. A neural network trained by imitation learning can fly it too. It runs on the **real MuJoCo physics engine**, both as a Python desktop app and as a website.

## What it demonstrates

| Area | In this project |
| --- | --- |
| Machine learning | A neural pilot trained with imitation learning (DAgger), tested on unseen arenas and run in the browser |
| Search and planning | A* and Dijkstra with obstacle clearance, replanning in flight |
| Mapping | 160 × 160 occupancy grid with fog of war, built from a 90° scanner |
| State estimation | Kalman, complementary and moving-average filters on noisy GPS, IMU and barometer |
| Control | PID flight controller on real MuJoCo physics |
| Decision making | Subsumption architecture: seven behaviours in priority order |
| Engineering | Object-oriented TypeScript and Python, automated missions flown in the real engine |

## The machine learning part

**Problem.** Steer a drone through ground it has never seen, using only what its forward scanner has found so far.

**Method.** Imitation learning with DAgger. The teacher is Dijkstra with the complete map. The student is a small neural network (25,474 parameters) that sees 48 range readings, the goal, its last heading and a short memory of where it has been. The student flies, the teacher corrects every decision, and the student is retrained. The network, backpropagation and Adam are written in plain NumPy.

**Results on 500 unseen random arenas**, where the network flies alone with no route to guide it:

| Pilot | Flights completed |
| --- | --- |
| Fly straight + safety check (baseline) | 58.6% |
| **Neural pilot + safety check** | **79.8%** |

An obstacle appears in front of the drone in 70% of these flights. Flights that even the teacher could not finish were left out.

**Results in MuJoCo**, all 30 pad-to-pad routes with an obstacle dropped on each. Here A* supplies a point 1.4 m ahead and the network steers towards it:

| Pilot | Pads reached | Routes passing over an obstacle | Handed back to A* | Average time |
| --- | --- | --- | --- | --- |
| A* route | 30 of 30 | 0 | n/a | 18 s |
| Neural pilot | 30 of 30 | 0 | 7 | 24 s |

**What this shows.** The network learned to avoid obstacles well beyond the baseline, but A* is still faster and more dependable here. That is why the two are combined, with a safety check on top. This arena was not used for training, though the 1.4 m look-ahead was chosen on it.

To retrain (about 20 minutes on a laptop, no GPU):

```bash
cd ml
pip install -r requirements.txt
python train_neural_pilot.py
python plot_results.py
```

Then `npm test` flies every route again and updates `ml/mujoco-results.json`.

![Training progress](ml/training_curve.png)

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
| `B` | Choose who flies: the planned route or the neural network |
| `V` | Next camera |
| `N` | Watch the demo |
| `T` | Start over |

**First flight:** `L`, then `C`, then `2`, then `S`. Press `O` on the way to see it replan. After landing, press `B`, `H`, `S` to let the neural network fly home.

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
  behaviors/              Behaviour base class, its seven subclasses and BehaviorManager
  ml/                     NeuralPilot and its trained weights
  PathPlanner             Abstract search, with AStarPlanner and DijkstraPlanner
  OccupancyGrid, TerrainScanner, DynamicObstacleManager
  SensorSuite             Noisy sensors, with EMA, complementary and Kalman filters
  Simulation, DemoMission, FlightRecorder
src/view/       3D scene, map and chart
src/ui/         Panels, keys and the next-step guide
tests/          Full missions flown in the real engine
ml/             Training code and results of the neural pilot (Python)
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
- **Routes ran right beside obstacles**, so the drone passed partly over them. Routes now keep 0.5 m away where there is room.
- **The report's benchmark used the damaged map.** The report is regenerated from the true one, with a chapter on the neural pilot.
- **The terrain scan was slow.** A simulation step now takes well under 1 ms.
- `run.bat` did not install `matplotlib`, which the simulation needs.

Manual flight, `requirements.txt` and `run.sh` are new.

## Credits

The original Python simulation's Git history is by Vinayak Mishra ([repository](https://github.com/Vinayak1Mishra/autonomous-drone-simulation-mujoco)). Physics by [MuJoCo](https://mujoco.org) (Apache 2.0), 3D by [three.js](https://threejs.org) (MIT), typeface B612 (SIL OFL).
