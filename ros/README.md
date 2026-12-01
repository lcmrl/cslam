# COLMAP-SLAM, ROS 2 version

ROS 2 **Jazzy** interface of the C++ COLMAP-SLAM (same ROS version as
`third_party/colmap-odometry/ros`). Work in progress: for now it plays a bag
and shows its images in rviz2.

The C++ code is **not copied** here. The Docker image only has the
dependencies (it is built on top of the C++ image, `c++/Dockerfile`), the
repository is mounted at `/workspace`, and `cslam_ros/CMakeLists.txt` adds
`../../c++` with `add_subdirectory(... EXCLUDE_FROM_ALL)`. A ROS node links a
module (e.g. `target_link_libraries(node cslam_odometry_module)`), and a
change in `c++/` is compiled by the next `colcon build`.

```
ros/
├── Dockerfile, build_docker.sh, run_docker.sh, docker/entrypoint.sh
└── cslam_ros/                     ROS 2 package (ament_cmake)
    ├── launch/view_bag.launch.py  bag playback + rviz2
    ├── rviz/images.rviz           base rviz2 layout
    └── scripts/images_to_bag.py   image folders -> ROS 2 bag (for tests)
```

## Docker

```bash
cd ros
./build_docker.sh                      # builds colmap-slam-cpp first if missing
DATA_DIR=/path/to/bags ./run_docker.sh # repo at /workspace, DATA_DIR at /data
```

`run_docker.sh` forwards X11 (rviz2), uses the host network/IPC (nodes on the
host can see the topics) and the NVIDIA GPU when available, and runs as the
host user. ROS and the workspace are sourced automatically.

## Build and view a bag

Inside the container (in `/workspace/ros`):

```bash
colcon build && source install/setup.bash

ros2 launch cslam_ros view_bag.launch.py bag:=/data/my_bag
ros2 launch cslam_ros view_bag.launch.py bag:=/data/my_bag \
    image_topics:="/cam0/image_raw /cam1/image_raw" rate:=0.5 loop:=true
```

`image_topics` is the list of topics to show (one rviz2 Image display each);
`ros2 bag info /data/my_bag` lists the topics in a bag. Without `bag:=` only
rviz2 starts (e.g. for a live camera).

### No ROS 2 bag?

- Image folders (e.g. EuRoC, names = timestamps in ns):
  ```bash
  ros2 run cslam_ros images_to_bag.py /data/MH_01_easy/mav0/cam0/data \
      --right /data/MH_01_easy/mav0/cam1/data -o /data/MH_01_easy_bag
  ```
- ROS 1 bag (e.g. EuRoC `MH_01_easy.bag`): pass it directly, `bag:=/data/MH_01_easy.bag`.
  The launch converts it once (with `rosbags-convert`, a few minutes for
  2.5 GB) to a ROS 2 bag in `/data/MH_01_easy_ros2/` next to it, and plays that;
  the next runs play the converted bag directly. To convert by hand:
  `rosbags-convert --src /data/MH_01_easy.bag --dst /data/MH_01_easy_ros2 --dst-storage mcap`
