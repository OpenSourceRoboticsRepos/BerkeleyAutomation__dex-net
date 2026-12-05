# CLAUDE.md

This file guides Claude Code (claude.ai/code) when it works in this repository.

## What this is

`dex-net` is Berkeley AUTOLAB's Python 2.7 package for the Dexterity Network: HDF5 databases of 3D object meshes, parallel-jaw grasp sampling, and grasp quality metrics (deterministic and robust under pose/friction uncertainty). It is also where the Dex-Net 1.0 (ICRA 2016) multi-armed-bandit grasp planning with correlated rewards lives: `src/dexnet/learning/` (Beta-Bernoulli and Continuous Correlated Beta Process bandits). The Dex-Net 2.0 GQ-CNN dataset generation tools (`tools/generate_gqcnn_dataset.py`) are here too. GQ-CNN training is in the separate `gqcnn` repo.

## Build / install (upstream)

`install.sh {cpu|gpu} {python|ros}` uses apt (VTK5, OSMesa, meshlab, HDF5), pip (no pins) and builds from source: SDFGen and Boost.NumPy (jeffmahler forks), autolab_core, perception, gqcnn, meshpy (with the `meshrender` Boost.Python/OSMesa extension) and visualization. Then it runs `python setup.py develop`. The code is Python 2 only (print statements, implicit relative imports).

## Run

- Unit tests: run them from the repo root with `test/` on `PYTHONPATH`: `python2 -m nose -v test/learning_test.py test/grasping_test.py test/database_test.py`. They use `test/config.yaml`, `data/test/models/bar_clamp.{obj,sdf}` and the `yumi_metal_spline` gripper in `data/grippers`. `database_test` needs `meshlabserver`, `SDFGen` and `meshrender`, and it rewrites `data/test/database/test.hdf5`.
- CLI: `apps/dexnet_cli.py` (interactive) and `src/dexnet/api.py` (`DexNet` class) work on a downloaded Dex-Net HDF5 database.

## Architecture

- `src/dexnet/grasping/`: `Contact3D`, `ParallelJawPtGrasp3D` (close_fingers on an SDF), `GraspableObject3D` (mesh + SDF), `RobotGripper` (loads `data/grippers/<name>`), samplers (`UniformGraspSampler`, `GaussianGraspSampler`, `AntipodalGraspSampler`), `PointGraspMetrics3D` (force closure, Ferrari-Canny L1, wrench-space QP via cvxopt), random variables for grasp/object pose and friction, and `RobustPointGraspMetrics3D` / `QuasiStaticGraspQualityRV` (the expectation under uncertainty). `GraspQualityConfigFactory` / `GraspQualityFunctionFactory` build metrics from YAML. `collision_checker.py` needs OpenRAVE (optional).
- `src/dexnet/learning/`: `models.py` (Bernoulli, BetaBernoulli, Gaussian, `CorrelatedBetaBernoulliModel`), `discrete_selection_policies.py` (Thompson, Gittins, Bayes-UCB), `discrete_adaptive_samplers.py` (`UniformAllocationMean`, `ThompsonSampling`, `CorrelatedThompsonSampling`, `CorrelatedBayesUCB`, `CorrelatedGittins`), objectives, termination conditions, and `tensor_dataset.py`. The correlated models expect a `kernel` (`__call__`, `error_radius(tol)`) and a nearest-neighbour object (`train`, `within_distance`). These classes are **not** in this public repo.
- `src/dexnet/database/`: `Hdf5Database` / `Hdf5Dataset` (objects, stable poses, grasps, metrics, rendered images) and `MeshProcessor` (meshlabserver -> obj, SDFGen -> sdf, stable poses).
- `src/dexnet/visualization/`: mayavi/trimesh visualizers (optional; imports are guarded).

## Docker (OSRR replication)

Files added (untracked): `Dockerfile`, `docker/demo/{run_demo.sh,run_tests.sh,mab_grasp_demo.py}`, this file.

```bash
docker build --progress=plain -t osrr/berkeleyautomation__dex-net:demo .
docker run --rm --name osrr_dexnet osrr/berkeleyautomation__dex-net:demo
```

- Base `ubuntu:18.04` (Python 2.7 and the apt numpy/scipy/sklearn/h5py/cvxopt/opencv of that era). It builds Boost.NumPy (3f4e56e), SDFGen (2d76908) and meshpy's `meshrender` against OSMesa. autolab_core (acb9bf5), perception (283b4fa) and meshpy (22ad5d8) are pinned to their last commits before dex-net HEAD (2019-01-16) and installed with `--no-deps`. No TensorFlow, gqcnn, visualization or OpenRAVE.
- `run_demo.sh` runs the upstream unit tests (in a copy under /tmp) and then `mab_grasp_demo.py`. The demo samples antipodal grasps on bar_clamp, computes P_F (robust force closure) and robust Ferrari-Canny, and compares uniform allocation, Thompson sampling and correlated Thompson sampling (CCBP) for grasp selection. It ends with `[demo] RESULT: PASS|FAIL`. CPU only.
