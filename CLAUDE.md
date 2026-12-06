# CLAUDE.md

## What this is
Code for "Toward Optimal Tabletop Rearrangement with Multiple Manipulation Primitives" (Huang, Zhang, Yu, ICRA 2024; arXiv 2310.00167). A UR5e with a suction cup rearranges 4 to 8 flat, irregularly shaped objects on a table from start poses to goal poses using two primitives: pick-n-place (action type 0) and pick-n-drag/push (type 1, a sliding motion planned with OMPL RRT in SE(2)). Planners:
- **PMMR** (`mcts/`): parallel Monte Carlo tree search with a fixed time budget per action (40 s in the paper, `MCTS(40, pool)` in `environment.py`).
- **HBFS** (`greedy.py`, `--method greedy`): the greedy best-first baseline. Several processes run in parallel and the cheapest result wins.
PyBullet (`environment.py`) executes each planned action. Object poses are then read back from simulation and planning repeats, up to 20 steps.

## Build
No build step. Dependencies: Python 3.10, OMPL 1.6.0 with Python bindings (built from source, see `install.sh`), pybullet 3.2.5, shapely 2.0.1, opencv, scipy, numpy 1.24, tqdm, matplotlib. The authors' prebuilt Docker image `arcldocker/remp:latest` (conda env `drag`) provides all of them.

## Run
- One case: `mkdir -p logs; python environment.py --method mcts|greedy --case case_4_3 [--gui] [--log logs/x.txt]`. Cases are in `sim_tests/` (`case_{4..8}_{1..5}` simulated, `real_case_{4..8}_{1..3}` real-robot layouts).
- Full benchmark: `bash benchmark.sh` runs 40 cases × 5 trials × {mcts (timeout 1000 s), greedy (timeout 200 s)}, which takes many hours. It appends `case, method, success, steps, planning_time, robot_time` to `logs/bench-*.txt`. `get_benchmark.py` aggregates the results, but the log file name is hardcoded.
- Writes `logs/temp-*.obj` (extruded meshes) and `logs/step-*.png` plots. `logs/` must exist.

## Architecture
- `environment.py`: PyBullet env (UR5e + suction, workspace), `prepare_case` (parses `sim_tests/*.txt`: start and goal poses, polygons, per-object action types) and the plan/execute loop in `__main__`.
- `mcts/search.py`: `MCTS` class; rollouts run in a `multiprocessing.Pool(cpu_count-1)`; `solve_drag_rrt` uses OMPL.
- `mcts/node.py`: `Node`, `Action`.
- `greedy.py`: `Greedy` and `Greedy_Solver` (HBFS).
- `utils.py`: shapely geometry helpers, `CustomSE2StateSpace`, plotting.
- `constants.py`: workspace bounds, cost weights, UCT constants.

## Docker (replication)
- `Dockerfile` is layered on `arcldocker/remp` (pinned by digest). It copies the repo to `/root/remp`, adds pandas and defaults to `docker/run_demo.sh`.
- `docker/run_case.py` runs `environment.py` unchanged but overrides the hardcoded MCTS budget from `$MCTS_TIME`.
- `docker/run_demo.sh` is a headless mini-benchmark. Env vars: `CASES`, `METHODS`, `TRIALS`, `MCTS_TIME` (default 40, i.e. PMMR-40 as in the paper), `MCTS_TIMEOUT`, `GREEDY_TIMEOUT`. Runs that time out count as failures. It prints a per-method summary (`docker/summarize.py`) and `[demo] RESULT: PASS|FAIL`.
- Build: `docker build --progress=plain -t osrr/arc-l__remp:demo .`
- Run: `docker run --rm --name osrr_remp osrr/arc-l__remp:demo`
- CPU only: PyBullet runs in DIRECT mode and no GPU is used.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/arc-l__remp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/arc-l__remp:demo osrr/arc-l__remp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
