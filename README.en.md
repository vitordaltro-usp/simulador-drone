# Autonomous 3D Drone Simulator

_[Versão em português](README.md)_

An autonomous quadrotor simulated from scratch, running entirely in the browser: 6-DOF physics, cascaded control, 3D A\*, minimum-snap trajectories, avoidance of moving obstacles, and LIDAR navigation through an unknown map. Written in TypeScript, with no robotics libraries.

**[Open the demo](https://vitordaltro-usp.github.io/simulador-drone/)** · [Inside the simulator](https://vitordaltro-usp.github.io/simulador-drone/conceitos-en.html) (interactive explainer, in English) · [Benchmark](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html) · [1-minute video](https://vitordaltro-usp.github.io/simulador-drone/#video) · [Technical write-up](docs/writeup.md) (Portuguese)

<p>
  <img src="docs/midia/fase4.gif" width="32%" alt="Phase 4: minimum-snap trajectory through the maze" />
  <img src="docs/midia/fase6.gif" width="32%" alt="Phase 6: the LIDAR builds the map of an unknown maze" />
  <img src="docs/midia/fase6b.gif" width="32%" alt="Extra phase: only the direction to the goal, virtual goal versus compass Bug" />
</p>

_Fast flight through a known maze · map built by the LIDAR · only the direction to the goal (green) versus the compass Bug algorithm (red)._

The demo pages are in Portuguese; the "Inside the simulator" page has a full English version.

## What it does

The drone is a 27 g quadrotor with Crazyflie 2.0 parameters. Given a voxel map, a start and a goal, it:

1. plans a collision-free path with 3D A\* (26-connected, octile heuristic) over an obstacle map inflated by a 0.15 m safety margin;
2. turns the path into a minimum-snap polynomial trajectory (solved as one linear system), time-allocated to stay within speed, acceleration, tilt and thrust limits;
3. tracks it with a PX4-style cascade (position → velocity → quaternion attitude error → body rates), with differential-flatness feedforward;
4. avoids birds and people it only sees through a noisy range sensor, using an α-β tracker, constant-velocity prediction, in-flight replanning and a reactive layer;
5. with no map at all, builds a log-odds occupancy grid from a simulated 16-channel 3D LIDAR and replans as walls appear;
6. in an extra phase, reaches a goal knowing only its direction (a compass), using a "virtual goal" along the compass ray plus frontier exploration, flown side by side with the classic compass Bug algorithm.

Physics runs at 500 Hz with RK4: rigid-body dynamics with quaternions, first-order motor lag, linear drag and wind. It is validated against hover, free fall, conservation of angular momentum and a SciPy `solve_ivp` reference.

## Results

Benchmark with fixed seeds ([docs/resultados.md](docs/resultados.md), `npm run benchmark`):

- **175 out of 175** autonomous flights reached the goal with no collision: known map, dynamic obstacles, unknown map with LIDAR, and direction-only, across 5 to 7 scenarios each, with 10 seeds per scenario. The compass Bug, kept as a baseline, got 50 out of 70: it loops forever in the U-shaped dead end and the maze.
- **1 m step:** 1.3% overshoot, 1.7 s settling time (±5 cm), millimetre steady-state error.
- **Robustness:** with the real mass between 80% and 120% of what the controller assumes and up to 4 m/s of wind, the same untuned controller completes the maze with 2 to 11 cm RMS tracking error.
- **4 to 17 ms** per in-flight replan (3D A\* + minimum snap).

## Design principles

- **Isolated core.** Physics, control, planning and perception are plain TypeScript with no DOM, no Three.js and no `Math.random`, enforced by ESLint. The same code runs in the pages, in the tests (Node) and in the benchmark (a Web Worker and the command line).
- **Deterministic.** Every random draw uses a seeded RNG, so any benchmark failure can be replayed in the demo.
- **Honest planner.** The planner only reads the belief map, never the true world.
- **Own math library** (vectors, quaternions, linear algebra), and 30 architecture decision records in [docs/decisoes.md](docs/decisoes.md) explaining each choice.

## Running

Requires Node 22 (see `.nvmrc`).

```bash
npm install
npm run dev          # dev server at http://localhost:5173
npm test             # tests (Vitest)
npm run check        # lint + format check + tests + build, same as CI
npm run benchmark    # full benchmark (~2 min), writes docs/resultados.md
```

## Layout

```
src/
  core/        math: vectors, quaternions, linear algebra, seeded RNG
  physics/     6-DOF and planar dynamics, motors, integrators (Euler, RK4)
  control/     PID, 2D and 3D cascades, X mixer, manual modes
  world/       voxel grid, scenarios, collision, ray casting, agents (birds and people)
  perception/  range sensor, α-β tracker, LIDAR, occupancy grid, compass
  planning/    A*, line of sight, inflation, minimum snap, dynamic obstacles, virtual goal, Bug, RRT*
  sim/         simulators, trajectory follower, navigator, episodes, benchmark and control tests
  render/      Three.js (visualization only)
  ui/          pages, panels and charts
tests/         Vitest
tools/         Python (SciPy) reference and the command-line benchmark
docs/          scope, conventions, decisions, per-phase notes, write-up and results (Portuguese)
```

## Deploy

Every push to `main` runs lint, format check, tests and build, and publishes `dist/` to GitHub Pages (`.github/workflows/deploy.yml`).
