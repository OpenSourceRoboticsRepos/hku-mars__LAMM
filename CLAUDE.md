# CLAUDE.md

## What this is

LAMM — "Large-Scale Multi-Session Point-Cloud Map Merging" (Wei et al., RA-L 2025, DOI 10.1109/LRA.2024.3504317,
HKU MARS lab). Offline merging of several LiDAR mapping sessions (registered scans + odometry poses) into one
consistent map: BTC (binary triangle combined) descriptors for intra-/inter-session place recognition, a
RANSAC-style false-positive loop filter, a connectivity check that splits sessions into sub-pose-graphs, and
GTSAM pose-graph optimisation. A separate pre-processing step removes moving objects with a bidirectional
(forward + reverse time) M-detector. Paper PDF and supplementary are in the repo root.

## Layout (three catkin packages, ROS 1 Noetic)

- `btc_test-master/` — package `btc_loop` (the map-merging method).
  - `src/rgb_multi_mapping.cpp` — main node: for each session `s` reads `<root_dir>/<s>.txt` (odometry,
    `t x y z qx qy qz qw`), `truth/<s>.txt` (timestamps), `<s>/<i>.pcd` (scan i, world frame; pose i-1);
    accumulates `sub_frame_num` scans per key frame, extracts planes → BTC descriptors (`src/std.cpp`),
    `loop_detection()` against all earlier session databases (and its own if `if_self`), `LoopFilter()`
    (`include/multi_mapping.h`), adds loop factors, splits the session graph (`splitFactorGraph`) and runs ISAM2.
    Writes `<root_dir>/pose_correct/{<s>.txt,truth.txt,multi_graph.txt,debug.txt,frame.txt,time.txt}`.
  - `src/load_cloud_rgb.cpp` — `load_cloud_show`: viewer that re-projects scans with the corrected poses (rviz).
  - `config/config_velo_kitti_fine.yaml` — KITTI settings used by `launch/rgb_multi_mapping.launch`.
  - `gt/kitti_00.txt` — KITTI00 ground truth for the 3-session test data (`x y z qw qx qy qz`, 1455+1439+1646 rows).
- `M-detector/` — package `m_detector`; `src/load_cloud_rgb.cpp` runs `DynObjFilter` forward over
  `pcd/<i>.pcd` + `pose.txt` (writes `once_save/`) and then backward over `once_save/` (writes `twice_save/`,
  `once_scan.pcd`, `twice_scan.pcd`). Launch: `launch/load_cloud_rgb.launch`, params `config/load_config_avia.yaml`.
- `livox_ros_driver/` — vendored Livox driver v1 (needs Livox-SDK); only a build dependency of `m_detector`.

## Dependencies / build

Ubuntu 20.04 + Noetic, Eigen 3.3.7, GTSAM 4.0.3 (borglab PPA; not the develop branch), Ceres >= 2.1, GSL, TBB
(C++17 `<execution>`), libdw (backward-cpp), OpenCV/cv_bridge, PCL. `catkin_make` in a workspace containing the repo.
M-detector's CMakeLists includes `/usr/share/cmake/Modules/TBBBuild.cmake` and calls `tbb_build()` (from a
hand-installed TBB source tree); the Docker image provides a no-op stub and uses Debian's TBBConfig.cmake.

## Data

Authors' `test_data.zip` (Google Drive, 10.5 GB, no account needed): three KITTI00 sessions (1455/1439/1646
scans, ~4 MB each, FAST-LIO-like drifting odometry), `pose_correct/` (authors' own output), and a 500-scan
HeLiPR sample for M-detector. `docker/fetch_test_data.py OUT --step K` downloads only every K-th scan of the
sessions (+ the HeLiPR sample) via HTTP range requests and writes `<s>.idx` with the original scan indices.

## Docker (replication)

- `Dockerfile` — `ros:noetic-ros-base-focal` + deps + Ceres 2.1.0 + Livox-SDK v2.3.0, catkin_make -j3. CPU only.
- `docker/run_demo.sh` (CMD) — headless: map merging of all sessions found in `/data` (thresholds that count
  key frames, `skip_near_num` and `frame_num_threshold`, are divided by the subsampling step), ATE vs. KITTI00 GT
  with `docker/eval_merge.py`, then M-detector on `/data/M-Detector`; prints `[demo] RESULT: PASS|FAIL`.
  `DEMO_PARTS=merge|mdet` selects one part. ROS master on port 11300+ROS_DOMAIN_ID.
- `docker/demo_merge.launch`, `docker/demo_mdet.launch` — rviz-free copies of the upstream launch files.

```
python3 docker/fetch_test_data.py ./lamm_data --step 4          # ~1.9 GB download
docker build --progress=plain -t osrr/hku-mars__lamm:demo .
docker run --rm --name osrr_lamm -e ROS_DOMAIN_ID=215 -v $PWD/lamm_data/test_data:/data osrr/hku-mars__lamm:demo
```
The demo writes into the mounted data dir (`pose_correct/`, `M-Detector/once_save|twice_save`).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hku-mars__lamm:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hku-mars__lamm:demo osrr/hku-mars__lamm:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
