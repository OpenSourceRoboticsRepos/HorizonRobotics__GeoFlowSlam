# CLAUDE.md

## What this is

GeoFlow-SLAM (Xiao et al., "GeoFlow-SLAM: A Robust Tightly-Coupled RGBD-Inertial and Legged Odometry Fusion SLAM
for Dynamic Legged Robotics", IROS 2025, arXiv 2503.14247): an ORB-SLAM3 fork for legged robots. On top of
ORB-SLAM3 it adds dual-stream optical-flow tracking (LK flow seeded by map-point reprojection, GMS-based init,
fundamental-matrix outlier rejection), GICP relative-pose constraints between frames (small_gicp), depth-to-map
point-to-plane constraints (depth image treated as a pseudo-LiDAR, LOAM-style edge/surface features), and a
robust initial pose from legged odometry / PnP / GICP when the IMU is distorted. Sensors: RGB-D (D435i) + IMU
+ legged odometry (Unitree Go2 dog and G1 humanoid); RGB-D-only mode for TUM / ScanNet.

## Layout

- `src/`, `include/` - the library (`libORB_SLAM3.so`). GeoFlow additions: `RegistrationGICP.cc` (GICP),
  `Lidar*.cc` / `LidarProcess.cc` (depth point cloud features + local map), `ImuInitializer.cc`, `imu_ceres.h`,
  `ThreadPool.cpp`; optical flow and odometry fusion inside `Tracking.cc`, `Frame.cc`, `Optimizer.cc`;
  config keys parsed in `Settings.cc` (`UseOpticalFlow`, `UseICP`, `UsePointCloudObs`, `UseRobotOdom`,
  `T_odom_w`, `ICPMethod`, `LidarMapping.ConfigFile`, `UseViewer`, `DelayScale`, ...).
- `Thirdparty/` - DBoW2, g2o, Sophus, GMS (headers), small_gicp (built as subdirectories / separately).
- `Examples/RGB-D-Inertial/rgbd_inertial.cc` - offline runner for parsed Go2/G1 bags: `rgbd_inertial voc yaml
  <seq_dir> <seq_dir>/associate.txt`, reads `color/`, `depth/`, `imu/imu.txt`, `imu/odom.txt` (timestamps in ms),
  writes `CameraTrajectory_*.txt` (TUM format, ms stamps) into `<seq_dir>`. `Examples/RGB-D/rgbd_tum.cc` same for
  TUM RGB-D (seconds). The repo also tracks prebuilt binaries next to the sources; the Docker build rebuilds them.
- `Examples/ROS2/RGB-D-Inertial/` - ROS 2 node (not built here). `Examples/Monocular-Inertial/` - GoPro variant.
- `script/tools/parse_ros2_bag.py` - bag -> folders (needs ROS cv_bridge); `script/run_orbslam/{RGBD,RGBD-Inertial}/`
  - per-dataset configs and driver scripts (hard-coded author paths); `script/evaluator/` - ATE/RTE tools.
- `Vocabulary/ORBvoc.txt.tar.gz` - Git LFS pointer only (LFS object returns 404).

## Build (upstream)

Ubuntu 20.04/22.04 with OpenCV, Eigen, Boost, GLEW, Ceres, PCL, Pangolin, OpenSSL; build `Thirdparty/*` with CMake,
untar the vocabulary, then `./build.sh` (CMake, `ENABLE_VIEWER/ASYNC/OMP`).

## Docker (replication)

- `Dockerfile` (ubuntu:22.04): apt deps, Pangolin v0.8 from source, `rosbags==0.10.4`, ORBvoc fetched from
  upstream ORB-SLAM3 (sha256 identical to the LFS pointer), builds DBoW2/g2o/small_gicp and the `rgbd_inertial`
  and `rgbd_tum` targets with `-j3`. Runs as non-root `slam`. CPU only.
- `docker/run_demo.sh` (default CMD): for each dataset found under `/data`:
  - `rgbd_dataset_freiburg1_xyz/` (TUM RGB-D): associate, run `rgbd_tum` with `tum1/tum_icp_op_lidar.yaml`
    (r+o+i+d), ATE vs ground truth (`docker/eval_traj.py`, rigid Umeyama), PASS if <= 0.03 m (paper: 0.0101 m).
  - `rosbag2_2024_12_06-10_35_09/` (Go2 Seq1 bag from the authors' Google Drive): `docker/bag_to_geoflow.py`
    (rosbags, no ROS) -> folders, run `rgbd_inertial` with `go2_op_icp_lidar_indoor1.yaml`, PASS if >= 80% of
    RGB-D frames have a pose. No ground truth is released for the Go2/G1 sequences (paper uses LIO-SAM GT).
  - configs are copied with `UseViewer: 0`, `DelayScale: 0`, absolute `LidarMapping.ConfigFile`, and default
    `ICPMethod` / identity `T_odom_w` added when missing (TUM configs otherwise segfault).
  - Env: `DATA_DIR`, `GEOFLOW_WORK` (output dir; default a temp dir), `GEOFLOW_SEQ`, `GEOFLOW_TUM_SEQ`,
    `GEOFLOW_CONFIG`, `GEOFLOW_TUM_CONFIG`, `GEOFLOW_MAX_FRAMES`, `GEOFLOW_TUM_ATE_MAX`.

```bash
docker build --progress=plain -t osrr/horizonrobotics__geoflowslam:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/horizonrobotics__geoflowslam:demo
```

Known quirk: both runners abort (`terminate called without an active exception`, exit 134) during teardown
after all outputs are written; the demo checks the written trajectory, not the exit code.
