# CLAUDE.md

LiLoc (ICRA 2025): lifelong LiDAR-inertial localization for ROS 1 Noetic. One catkin package, C++17.

## Build and run
- Dependencies: PCL 1.10, GTSAM 4.2a with `gtsam_unstable`, `ndt_omp`, `livox_ros_driver` (message only).
- Upstream: `catkin_make`, then `roslaunch liloc run_nclt.launch` (starts RViz). The mode is `System/mode` in `config/*.yaml`:
  - `lio`: SLAM. `rosservice call /liloc/save_map 0.2 1 1` writes the prior map to `savePCDDirectory`.
  - `relo`: loads that map, waits for a pose on `/initialpose`, then localises. `/liloc/save_session 0.2` writes the
    updated central session to `saveSessionDirectory`.
- `save_map` deletes `savePCDDirectory` first, in `relo` mode too, where it holds the prior map. Work on a copy.

## Architecture
- `src/imageProjection.cpp`: deskews the scans (rotation only) and publishes `cloud_info`.
- `src/imuPreintegration.cpp`: IMU odometry from GTSAM preintegration and the LiDAR odometry.
- `src/mapOptmization.cpp`: scan-to-map LM, key frames, the two modes, the save services.
- `include/dataManager/dataLoader.hpp`: prior session, submaps of 10 key frames, nearest submap and vertices.
- `include/egoOptimization/anchorOptimize.hpp`: joint factor graph of the prior session and the new one (NDT factors;
  new prior nodes where fewer than 2 prior nodes are within 5 m).

## Docker
- `Dockerfile` (usage in its header), `docker/fetch_nclt.sh` (data), `docker/convert_all.sh` + `docker/nclt_to_bag.py` (bags).
- `docker/run_demo.sh`: `lio` on NCLT 2012-01-15, `relo` on 2013-01-10, then `docker/evaluate.py` against the ground truth.
  Default: 300 s of map and 240 s of localization; `FULL=1` is the experiment of the log, `STRICT=1` makes the exit code cover all criteria.
  `docker/play.py` replaces `rosbag play`: it also sets the initial pose, counts the processed scans and saves the results.
- No upstream file is changed. CPU only.
