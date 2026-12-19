# CLAUDE.md

## What this is

Code and project page for "Distributionally Robust Safe Control of Robotic Manipulators in
Dynamic Environments" (IROS 2026). A UR3 arm in PyBullet moves its end effector to a target at
(0.5, -0.2, 0.25) m while seven spheres (radius 0.08 m) random-walk inside ±0.01 m boxes. Obstacle
positions come from a simulated depth/segmentation camera with Gaussian noise (sigma), filtered
by one constant-velocity Kalman filter per obstacle. A CBF safety filter (SciPy SLSQP) keeps four
arm links away from the estimated obstacles:

- nominal CBF: safety radius R + 0.05 m around the point estimate;
- DR-CBF: safety radius R + 0.05 m + 1.2 * sqrt(trace(P_pos)) (Kalman position covariance).

The repository root is also the project website (`index.html`, `static/`, `pdfs/full-paper.pdf`).

## Layout

- `src/DR_CBF_single_trial.py`, `src/nominal_CBF_single_trial.py`: one trial in the PyBullet GUI
  with a live Matplotlib distance plot; saves a PDF figure in `single_trial_results/`.
- `src/DR_CBF_multiple_trials.py`, `src/nominal_CBF_multiple_trials.py`: 100 trials at sigma=0.05
  in `p.DIRECT`, CSV in `multiple_trials_results/`; they loop forever after printing the summary.
- `src/src/simulation.py`: `setup_simulation()`, `run_experiment()` (success = EE within 0.03 m of
  target; collision = any contact within 0.005 m; timeout = 1000 steps, the paper's "stuck").
- `src/src/robot_utils.py`: link Jacobians and the CBF QP (SLSQP, joint speed bounds ±1.5 rad/s).
- `src/src/camera.py`, `src/src/kalman.py`, `src/src/config.py`: camera, filter, parameters.
- `UR3/`: URDF and meshes (ROS package layout, but no ROS is needed).

Paths: `simulation.py` loads `../../UR3/urdf/UR3.urdf` relative to the working directory, so run
from `src/src` with `PYTHONPATH=src`.

## Requirements

Python 3.13, PyBullet 3.2.7, NumPy 2.1.3, SciPy 1.15.3, Matplotlib. No GPU.

## Docker

```
docker build -t osrr/robotic-manipulators__dr-cbf:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/robotic-manipulators__dr-cbf:demo
```

`docker/run_demo.py` runs paired trials (same seed for both methods) of nominal CBF and DR-CBF at
the noise levels in `DEMO_SIGMAS` (default `0.05,0.1`), `DEMO_TRIALS` each (default 30), prints
success/collision/stuck rates next to Table I and `[demo] RESULT: PASS|FAIL`. It skips the
authors' `time.sleep(dt)` per step (set `DEMO_REALTIME=1` to keep it). The per-trial CSV goes to
`DEMO_OUT` or a temporary folder.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/robotic-manipulators__dr-cbf:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/robotic-manipulators__dr-cbf:demo osrr/robotic-manipulators__dr-cbf:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
