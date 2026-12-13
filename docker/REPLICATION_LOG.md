---
venue: RAL
year: 2025
repo: ugrm__somaslam
url: https://github.com/ugrm/somaslam
commit: 0d609e7
paper: "SoMaSLAM: 2D Graph SLAM for Sparse Range Sensing With Soft Manhattan World Constraints"
languages: C++, Python (evaluation scripts)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/log_runner_headless.launch
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded Freiburg/Radish CARMEN logs and ground-truth relations for intel-lab, aces and mit-killian (68 MB, baked into the image)
demo: log_runner on MIT Killian Court subsampled to 11 beams, with and without the soft Manhattan landmark-landmark constraints, evaluated with the Freiburg metric evaluator
run_command: docker build --progress=plain -t osrr/ugrm__somaslam:demo . && docker run --rm --name osrr_somaslam -e ROS_DOMAIN_ID=30 osrr/ugrm__somaslam:demo
result: partial
result_detail: "4 of 6 SoMaSLAM rows of Tables I/II reproduced to the second decimal (MIT Killian 11 pts 0.07+-0.15 m / 1.98+-3.51 deg vs paper 0.07+-0.15 / 1.98+-3.50; Intel 11 pts 0.09+-0.13 m; Aces 4 and 11 pts 0.04 m), but with the released configs Intel 4 pts gives 2.10+-6.83 m (paper 0.13+-0.21) and MIT Killian 4 pts 13.5+-34.1 m (paper 0.91+-4.49)"
fixes: built Cartographer 2.0.0 + pinned abseil and libg2o (ROS release) from source with the README's ownership/march-native options; drone.cpp appends chi-squared logs to hard-coded /root/sparse-gslam/... and returns early from the landmark-graph update when it cannot open them, so the image creates that dir for the non-root user and run_demo.sh symlinks it to each run's output; headless launch without RViz plus timeout/kill since log_runner waits for Ctrl-C; metricEvaluator -o needs the input CARMEN log
image_size: 4.34 GB
build_minutes: 5
work_minutes: 75
date: "2026-12-13"
---

## Summary

SoMaSLAM extends sparse-gslam / EG-SLAM (IROS 2022) with soft Manhattan landmark-landmark
constraints between line landmarks. The ROS Noetic catkin workspace builds in Docker against
Cartographer 2.0.0 and libg2o (configured as the README requires). The default container runs a
headless demo of about 2 minutes on CPU. It runs the upstream `log_runner` on the MIT Killian
Court log subsampled to 11 beams, once with the released `slam.yaml` and once with the
landmark-landmark constraints disabled. It then scores both trajectories with the Freiburg
metric evaluator, exactly as `datasets/eval.sh` does, and prints `[demo] RESULT: PASS`.

I evaluated all six configurations from the paper's Tables I and II. The results are
deterministic. Four of the six SoMaSLAM rows match the paper to the printed precision: MIT
Killian 11 pts, Intel 11 pts, Aces 4 pts and Aces 11 pts. The ablation without LL edges on
Intel 4 pts exactly reproduces the paper's EG-SLAM numbers (2.80 ± 8.98 m, 15.19 ± 36.00°).
The two hardest sparse cases do not match with the released configs: Intel 4 pts (2.10 m vs
0.13 m) and MIT Killian 4 pts (13.5 m vs 0.91 m). That is why the result is `partial`.

## Repository

- `src/ls_extractor` is the line-segment extraction package. `src/sparse_gslam` is the SLAM
  system: `log_runner.cpp` is the offline runner, `drone.cpp` holds the pose and landmark
  graphs and the new LL constraints, and there are g2o and Cartographer bindings.
- `datasets/<name>/slam*.yaml` hold the per-dataset configs. `download.sh` fetches the Radish
  logs and the shiftlab `slam-metric-evaluator`, and `eval.sh` scores a run.
- There are no Docker files and no tests. The upstream launch opens two RViz windows, and
  `log_runner` waits for Ctrl-C after writing its results.

## Steps

1. Read the README, CMake files, `log_runner.cpp` and `download.sh`. `ros-noetic-cartographer`
   is not available as an apt package, so I built Cartographer 2.0.0 from source with abseil
   at the commit that Cartographer's `install_abseil.sh` pins. libg2o comes from
   `ros-gbp/libg2o-release` (`release/noetic/libg2o`, pinned commit), built with
   `-DG2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS=ON` (which gives `G2O_DELETE_IMPLICITLY_OWNED_OBJECTS 0`,
   checked in the image) and `-DBUILD_WITH_MARCH_NATIVE=ON`. The Freiburg dataset URLs still
   work, so the image downloads the intel, aces and mit-killian `.clf` logs and `.relations` files.
2. Added `docker/log_runner_headless.launch`. It runs the same node as the upstream launch but
   without RViz, and takes `dataset_dir` and `slam_config` arguments so that results go to a
   writable output directory. I also wrote `docker/run_demo.sh`, which waits for
   "Log runner finished", stops roslaunch and runs the evaluator. The first build succeeded
   with no compile errors (about 5 minutes).
3. The first run was very slow and added no LL constraints ("Total constraints added: 0").
   It also printed `Error opening file for logging chi-squared errors!` hundreds of times.
   The cause is in `drone.cpp`: it appends to the hard-coded
   `/root/sparse-gslam/src/sparse_gslam/datasets/*_ll_constraint_errors.txt`, and when that
   file cannot be opened it executes `return;` in the middle of `msgCallback`. That skips
   `discardTop()`, the landmark endpoint update and the edge bookkeeping. The fix leaves
   tracked files alone: the Dockerfile creates `/root/sparse-gslam/src/sparse_gslam` owned by
   the non-root `slam` user (with `/root` set to 711), and `run_demo.sh` symlinks `.../datasets`
   to each run's output directory. After this fix, Intel 4 pts runs in 22 s and adds 56 LL
   constraints.
4. The evaluator failed with "Couldn't open .../eval_trans.log" because its `-o` option is the
   input odometry (CARMEN) log, not an output file. I fixed the call. The baseline config
   failed with an `XmlRpcException` because PyYAML reads `1.0e9` as a string; I changed the
   value to `1000000000.0`.
5. Ran all configurations from the paper (below). Two repeated Intel 4 pts runs agreed to the
   third decimal. I also tried a small sweep of the LL parameters for Intel 4 pts, using the
   parameter sets from the other datasets' configs. None came close to 0.13 m (the results
   ranged from 2.2 to 6.8 m), so the released `intel-lab/slam-4.yaml` is the best of those
   sets but still does not reproduce Table II.
6. Changed the default demo to MIT Killian 11 pts. It reproduces the paper exactly and shows
   the largest effect of the method.
7. `POSTFIX=""` (which selects `slam.yaml`) was being replaced by the default `-4`. I changed
   the default expansion to `${POSTFIX-}`.

No GPU was used (CPU-only code; every run used `--runtime=runc`).

## Result

Default run (`docker run --rm osrr/ugrm__somaslam:demo`, 1 min 47 s):

```
[demo] dataset=mit-killian config=slam.yaml output=/tmp/tmp.3R54tLnOGL
[demo] somaslam: log_runner done after 58s
[demo]   Total constraints added: 2474
[demo]   Unique constraint pairs added: 656
[demo]   Total number of removed landmark-landmark constraints due to consistency checks: 645
[demo] somaslam: 16897 trajectory poses in /tmp/tmp.3R54tLnOGL/somaslam/mit-killian.result
[demo]   front end: 17465 frames, mean 1.26 ms, max 30.44 ms
[demo]   back end:  1746 calls, mean 17.98 ms, max 189.51 ms
[demo]   absolute translational error: 0.070 +- 0.150 m (max 2.73, n=4677)
[demo]   absolute rotational error:    1.98 +- 3.51 deg (max 35.12, n=4677)
[demo] no_ll_constraints: log_runner done after 46s
[demo] summary (mit-killian, slam):
[demo]   SoMaSLAM          trans 0.070 +- 0.150 m (max 2.73, n=4677) | rot 1.98 +- 3.51 deg (max 35.12, n=4677)
[demo]   without LL edges  trans 12.423 +- 35.230 m (max 194.59, n=4677) | rot 8.93 +- 20.98 deg (max 116.03, n=4677)
[demo] RESULT: PASS
```

Comparison with the paper (arXiv 2409.15736 Tables I and II; errors given as mean ± std):

| Dataset / beams | SoMaSLAM (here) | SoMaSLAM (paper) | no LL edges (here) | EG-SLAM (paper) |
|---|---|---|---|---|
| Aces 11 | 0.045 ± 0.049 m, 1.16 ± 1.44° | 0.04 ± 0.05, 1.15 ± 1.43 | 0.046 ± 0.049, 1.16 ± 1.44 | 0.05 ± 0.05, 1.16 ± 1.44 |
| Intel 11 | 0.090 ± 0.133 m, 2.40 ± 2.48° | 0.09 ± 0.13, 2.41 ± 2.50 | 0.093 ± 0.130, 2.37 ± 2.53 | 0.09 ± 0.13, 2.38 ± 2.54 |
| MIT Killian 11 | 0.070 ± 0.150 m, 1.98 ± 3.51° | 0.07 ± 0.15, 1.98 ± 3.50 | 12.42 ± 35.23, 8.93 ± 20.98 | 0.93 ± 3.39, 2.29 ± 4.25 |
| Aces 4 | 0.044 ± 0.048 m, 1.04 ± 1.34° | 0.04 ± 0.05, 1.04 ± 1.34 | 0.044 ± 0.048, 1.04 ± 1.36 | 0.04 ± 0.05, 1.04 ± 1.36 |
| Intel 4 | **2.097 ± 6.828 m, 16.42 ± 38.11°** | 0.13 ± 0.21, 2.71 ± 3.01 | 2.800 ± 8.978, 15.18 ± 36.01 | 2.80 ± 8.98, 15.19 ± 36.00 |
| MIT Killian 4 | **13.47 ± 34.13 m, 7.68 ± 20.46°** | 0.91 ± 4.49, 2.19 ± 3.77 | 16.94 ± 43.15, 13.51 ± 33.79 | 17.84 ± 46.25, 15.81 ± 37.69 |

Per-frame timing on Intel 4 pts: front end mean 0.27 ms, back end mean 24 ms over 544 calls. The
paper's Table III gives 2.78 ms on average for Intel; it uses a different accounting.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ugrm__somaslam.git
cd ugrm__somaslam
docker build --progress=plain -t osrr/ugrm__somaslam:demo .
docker run --rm -e ROS_DOMAIN_ID=30 osrr/ugrm__somaslam:demo                      # MIT Killian, 11 beams
docker run --rm -e DATASET=intel-lab -e POSTFIX=-4 osrr/ugrm__somaslam:demo       # Intel, 4 beams
docker run --rm -e DATASET=aces -e POSTFIX=-11 osrr/ugrm__somaslam:demo           # Aces, 11 beams
mkdir -p out && chmod 777 out
docker run --rm -v "$PWD/out:/out" -e SOMASLAM_OUTPUT_DIR=/out osrr/ugrm__somaslam:demo   # keep results
```

On a host whose default Docker runtime is `nvidia`, add `--runtime=runc` (CPU only).

## Limitations / notes

- The baseline disables the LL constraints by raising `landmark_min_length_threshold` to 1e9.
  This is an ablation inside the same code, not the original sparse-gslam release. Even so, on
  Intel 4 pts it reproduces the paper's EG-SLAM row exactly. On MIT Killian 11 pts it is much
  worse than the paper's EG-SLAM (12.4 m vs 0.93 m), so the "EG-SLAM" column in the paper
  probably came from the original code or from different settings.
- With the released configs, the 4-beam Intel and MIT Killian results are far from Table II.
  Either the configs or the code changed after the paper runs, or those runs used other
  parameters. The README's list of "configs that set the LL parameters" includes both files.
- Upstream issue worth reporting: `drone.cpp` hard-codes
  `/root/sparse-gslam/src/sparse_gslam/datasets/` for its chi-squared logs and returns early
  from `msgCallback` when that file cannot be opened. On any other checkout this silently
  disables the landmark graph bookkeeping and the LL constraints.
- libg2o and sparse_gslam are compiled with `-march=native`, so the image must be built on the
  machine that runs it.
- The datasets are downloaded at build time from ais.informatik.uni-freiburg.de, which still
  serves them.
