# Tests

Runs the Python, C++ and ROS versions of COLMAP-SLAM on EuRoC sequences,
computes the ATE against the ground truth and writes a short LaTeX report
(`output/report.pdf`): one row per dataset, one column per version and mode
(odometry, SLAM), plus the aligned trajectories of each dataset (evo).

```bash
python3 tests/run_tests.py                  # settings in tests/test_config.yaml
python3 tests/run_tests.py -c my_config.yaml
python3 tests/run_tests.py --report-only    # redo ATE + report from the last run
```

## Settings: `test_config.yaml`

| key | |
|---|---|
| `datasets` | EuRoC sequence folders, e.g. `assets/machine_hall/MH_01_easy` (one or more) |
| `implementations` | `python`, `cpp`, `ros` |
| `modes` | `odometry` (visual odometry), `slam` (odometry + loop closure + pose graph; C++ and ROS only) |
| `features` | `orb`, `superpoint`, `aliked` (all versions), `sift`, `xfeat` (C++, ROS) |
| `num_features` | features per image |
| `python.min_solver` | colmap-odometry minimal solver on/off |
| `cpp_ros.pnp` | `opencv` or `poselib` |
| `cpp_ros.ros_rate` | bag playback rate (lower it if the ROS odometry drops frames) |
| `output_dir` | output folder, relative to the config file (default `tests/output`) |

A dataset folder must contain `mav0/` (directly or in a subfolder, as
`MH_01_easy/MH_01_easy/mav0`) with the images, `cam*/sensor.yaml` and the
ground truth `state_groundtruth_estimate0/data.csv`. For ROS it is played as a
bag: `<name>_ros2/` if present, otherwise `<name>.bag` (ROS 1, converted once
to `<name>_ros2/` next to it, a few minutes), otherwise a bag is written from
the images into the output folder.

## What a run does

1. builds the C++ code (`c++/build`) and the ROS package (incremental);
2. for each dataset, writes into `output/<dataset>/` the files the versions
   need, without touching `calibration/` and `config/`:
   - `calibration.yaml`, `camera_rig.yaml`: from `mav0/cam*/sensor.yaml`
     (same format as `calibration/`, read by all versions);
   - `python_config.yaml`: `config/config_euroc.yaml` with the test features,
     number of features, minimal solver, all frames;
   - `ros_params.yaml`: `ros/cslam_ros/config/slam.yaml` with the test settings;
3. runs each selected version and mode on all the frames, each in
   `output/<dataset>/<version>_<mode>/` (trajectories and `log.txt`):
   - Python: `python/cslam.py` with `python/.venv` (odometry only: the
     Python version has no loop closure);
   - C++: `cslam_odometry` (odometry) and `colmap_slam` (SLAM) in the
     `colmap-slam-cpp` image;
   - ROS: `slam.launch.py` with `loop_closure:=false` / `true` on the bag, in
     the `colmap-slam-ros` image (real time: the sequence duration / `ros_rate`);
4. in the `colmap-slam-eval` image (evo, LaTeX): ground truth moved to cam0,
   ATE RMSE of each trajectory (SE(3) alignment, no scale, metres; SLAM =
   `trajectory_optimized.txt`), `trajectories.pdf` per dataset, the table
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
