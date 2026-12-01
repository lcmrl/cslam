# Tests

Runs the Python, C++ and ROS versions of COLMAP-SLAM on EuRoC sequences,
computes the ATE against the ground truth and writes a short LaTeX report
(`results/report.pdf`): one row per dataset + local features, one column per
version and mode (odometry, SLAM), plus the aligned trajectories of each row
(evo).

```bash
python3 tests/run_tests.py                  # settings in tests/test_config.yaml
python3 tests/run_tests.py -c my_config.yaml
python3 tests/run_tests.py --force          # run again also what already has a result
python3 tests/run_tests.py --report-only    # redo ATE + report from the last run
```

Results go to `results/<dataset>_<features>/`, e.g. `results/MH_01_easy_orb/`,
`results/MH_01_easy_superpoint/`. Without `--force`, only the missing runs are
executed: a run (version + mode, e.g. `cpp_slam`) that already has a result
there is skipped (failed runs are run again). So adding a dataset or a feature
to the config runs only the new combinations; the report always covers all the
combinations in the config.

## Settings: `test_config.yaml`

| key | |
|---|---|
| `datasets` | EuRoC sequence folders, e.g. `assets/machine_hall/MH_01_easy` (one or more) |
| `implementations` | `python`, `cpp`, `ros` |
| `modes` | `odometry` (visual odometry), `slam` (odometry + loop closure + pose graph; C++ and ROS only) |
| `features` | one or more, e.g. `[orb, superpoint]`: `orb`, `superpoint`, `aliked` (all versions), `sift`, `xfeat` (C++, ROS) |
| `num_features` | features per image |
| `python.min_solver` | colmap-odometry minimal solver on/off |
| `cpp_ros.pnp` | `opencv` or `poselib` |
| `cpp_ros.ros_rate` | bag playback rate: `auto` (from the speed of the C++ odometry on the same dataset + features, so the ROS node keeps up) or a number. A ROS run that drops frames is marked `fail` |
| `output_dir` | results folder, relative to the config file (default `tests/results`) |

A dataset folder must contain `mav0/` (directly or in a subfolder, as
`MH_01_easy/MH_01_easy/mav0`) with the images, `cam*/sensor.yaml` and the
ground truth `state_groundtruth_estimate0/data.csv`. For ROS it is played as a
bag: `<name>_ros2/` if present, otherwise `<name>.bag` (ROS 1, converted once
to `<name>_ros2/` next to it, a few minutes), otherwise a bag is written from
the images into `results/bags/`.

## What a run does

1. builds the C++ code (`c++/build`) and the ROS package (incremental), only
   if a run of that version is needed;
2. for each dataset + features, writes into `results/<dataset>_<features>/`
   the files the versions need, without touching `calibration/` and `config/`:
   - `calibration.yaml`, `camera_rig.yaml`: from `mav0/cam*/sensor.yaml`
     (same format as `calibration/`, read by all versions);
   - `python_config.yaml`: `config/config_euroc.yaml` with the test features,
     number of features, minimal solver, all frames;
   - `ros_params.yaml`: `ros/cslam_ros/config/slam.yaml` with the test settings;
3. runs each selected version and mode that has no result yet, on all the
   frames, each in `results/<dataset>_<features>/<version>_<mode>/`
   (trajectories, `log.txt`, `status.json`):
   - Python: `python/cslam.py` with `python/.venv` (odometry only: the
     Python version has no loop closure);
   - C++: `cslam_odometry` (odometry) and `colmap_slam` (SLAM) in the
     `colmap-slam-cpp` image;
   - ROS: `slam.launch.py` with `loop_closure:=false` / `true` on the bag, in
     the `colmap-slam-ros` image (real time: the sequence duration / `ros_rate`);
4. in the `colmap-slam-eval` image (evo, LaTeX): ground truth moved to cam0,
   ATE RMSE of each trajectory (SE(3) alignment, no scale, metres; SLAM =
   `trajectory_optimized.txt`), `trajectories.pdf` per row, the table
   (`ate_table.txt`, also printed) and `report.pdf`.

A run that fails is marked `fail` in the table (see its `log.txt`); a column
not selected or not available is `--`. A trajectory with less than 90% of the
frames (tracking lost) is marked `†` (`*` in `ate_table.txt`): its ATE covers
only that part of the sequence, and it is never the best value.

## Requirements

- `python3` with PyYAML on the host;
- Python version: `python/.venv` (see `python/README.md`);
- C++ / ROS: the Docker images `colmap-slam-cpp` (`c++/`) and
  `colmap-slam-ros` (`ros/build_docker.sh`), the NetVLAD model for SLAM
  (`c++/models/`) and, for learned features, the ONNX models of
  colmap-odometry (`third_party/colmap-odometry/c++/models/`);
- `colmap-slam-eval` (`c++/test/Dockerfile.eval`) is built automatically.
