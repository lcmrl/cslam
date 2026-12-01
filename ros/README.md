# COLMAP-SLAM, ROS 2 version

ROS 2 **Jazzy** interface of the C++ COLMAP-SLAM (same ROS version as
`third_party/colmap-odometry/ros`). Available: visual odometry (stereo and
mono) and bag viewing in rviz2.

## How the C++ code is used

The ROS package contains no SLAM code. The nodes link the C++ libraries
**from the C++ build folder, `c++/build`**, the same one the C++ executables
are built in:

- `c++/CMakeLists.txt` exports its libraries there (`cslamConfig.cmake`), so
  `cslam_ros/CMakeLists.txt` finds them with `find_package(cslam)`.
- every `colcon build` first runs an incremental `cmake --build c++/build` for
  the libraries the nodes use, then relinks the nodes. A change in `c++/` is
  compiled once and used by both the C++ executables and the ROS nodes. If
  `c++/build` does not exist yet, it is configured automatically.
- the nodes are thin wrappers: `odometry_node` converts the ROS images and
  calls `cslam::OdometryModule::process()`, the streaming entry point of the
  odometry module (same code as `run()` on an image folder: on EuRoC MH_01 the
  node gives the same trajectory and keyframes as `cslam_odometry`, stereo
  and mono).

```
ros/
├── Dockerfile, build_docker.sh, run_docker.sh, docker/entrypoint.sh
└── cslam_ros/                       ROS 2 package (ament_cmake)
    ├── src/odometry_node.cpp        visual odometry node
    ├── config/odometry.yaml         odometry node parameters
    ├── launch/odometry.launch.py    odometry (+ bag playback, rviz2)
    ├── launch/view_bag.launch.py    bag playback + rviz2
    ├── rviz/                        rviz2 layouts
    └── scripts/images_to_bag.py     image folders -> ROS 2 bag (for tests)
```

## Docker

The image is built on top of the C++ image (`c++/Dockerfile`, same
dependencies) and adds ROS 2 Jazzy, rviz2 and rosbag2.

```bash
cd ros
./build_docker.sh                      # builds colmap-slam-cpp first if missing
DATA_DIR=/path/to/bags ./run_docker.sh # repo at /workspace, DATA_DIR at /data
```

`run_docker.sh` forwards X11 (rviz2), uses the host network/IPC (nodes on the
host can see the topics) and the NVIDIA GPU when available, and runs as the
host user. ROS and the workspace are sourced automatically.

Inside the container (in `/workspace/ros`):

```bash
colcon build && source install/setup.bash
```

## Visual odometry

```bash
# EuRoC stereo (the default calibration), on a bag
ros2 launch cslam_ros odometry.launch.py bag:=/data/MH_01_easy.bag

# mono
ros2 launch cslam_ros odometry.launch.py mode:=mono bag:=/data/MH_01_easy.bag

# own camera, on a bag: calibration files, image topics of the bag, bag path
# (ROS 2 bag folder or .mcap/.db3 file, or a ROS 1 .bag)
ros2 launch cslam_ros odometry.launch.py \
    calibration_file:=/workspace/calibration/calibration_xxx.yaml \
    rig_file:=/workspace/calibration/camera_rig_xxx.yaml \
    image0:=/left/image_raw image1:=/right/image_raw \
    bag:=/data/my_bag

# own camera, live: as above without bag:= (the node subscribes to the
# camera driver's topics)
ros2 launch cslam_ros odometry.launch.py \
    calibration_file:=/workspace/calibration/calibration_xxx.yaml \
    rig_file:=/workspace/calibration/camera_rig_xxx.yaml \
    image0:=/left/image_raw image1:=/right/image_raw
```

`image0` / `image1` must be the topic names in the bag (`ros2 bag info
/data/my_bag` lists them) or published by the camera driver.

| argument | default | |
|---|---|---|
| `mode` | `stereo` | `stereo` (`image0` + `image1`) or `mono` (`image0`) |
| `calibration_file` | `calibration/calibration_euroc.yaml` | intrinsics of cam0 (and cam1), format of the C++ version |
| `rig_file` | `calibration/camera_rig_euroc.yaml` | pose of cam1 in the cam0 frame (stereo only) |
| `image0`, `image1` | `/cam0/image_raw`, `/cam1/image_raw` | image topics (left, right) |
| `params_file` | `config/odometry.yaml` | odometry options (detector, features, keyframes, ...) |
| `bag` | (live) | bag to play; a ROS 1 `.bag` is converted once to `<name>_ros2/` |
| `rate`, `loop`, `bag_delay` | `1.0`, `false`, `3.0` | bag playback (delay: node start-up) |
| `rviz` | `true` | start rviz2 |
| `output_dir` | (none) | also write `trajectory.txt` and `keyframes.txt` (format of `cslam_odometry`) |

The options in `config/odometry.yaml` have the meaning of the command-line
options of the C++ executables (`c++/apps/cli.h`); copy the file and pass it
with `params_file:=`. Learned features (`detector: superpoint`, ...) need the
ONNX models exported in the colmap-odometry submodule.

Node `cslam_odometry` (stereo frames synchronized by timestamp):

| topic | type | |
|---|---|---|
| `~/odometry` | `nav_msgs/Odometry` | pose of cam0, every frame |
| `~/path` | `nav_msgs/Path` | all poses |
| `~/keyframes` | `geometry_msgs/PoseArray` | keyframe poses |
| TF `odom` → `cam0` | | pose of cam0 |

`odom` is the cam0 frame of the first image (optical axes: x right, y down,
z forward), in metres for stereo and arbitrary units for mono. The launch file
adds a static `map` → `odom` rotation so that `map` has ROS axes (x forward,
z up), the fixed frame in rviz2.

Images are processed on a worker thread; if the odometry is slower than the
camera, up to `max_queue` frames wait and newer ones are dropped (with a
warning): play bags slower (`rate:=0.5`). Stereo ORB on EuRoC takes ~20 ms per
frame.

## View a bag

```bash
ros2 launch cslam_ros view_bag.launch.py bag:=/data/my_bag \
    image_topics:="/cam0/image_raw /cam1/image_raw" rate:=0.5 loop:=true
```

`image_topics`: one rviz2 Image display each (`ros2 bag info` lists the
topics). Without `bag:=` only rviz2 starts.

### No ROS 2 bag?

- ROS 1 bag (e.g. EuRoC `MH_01_easy.bag`): pass it directly (`bag:=/data/MH_01_easy.bag`).
  It is converted once (with `rosbags-convert`, a few minutes for 2.5 GB) to a
  ROS 2 bag in `MH_01_easy_ros2/` next to it; the next runs play that. By hand:
  `rosbags-convert --src /data/MH_01_easy.bag --dst /data/MH_01_easy_ros2 --dst-storage mcap`
- Image folders (e.g. EuRoC, names = timestamps in ns):
  ```bash
  ros2 run cslam_ros images_to_bag.py /data/MH_01_easy/mav0/cam0/data \
      --right /data/MH_01_easy/mav0/cam1/data -o /data/MH_01_easy_bag
  ```
