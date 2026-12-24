# CLAUDE.md

## What this is

KISS-Matcher (ICRA 2025, arXiv 2409.15615): global registration of point clouds without an initial guess. Pipeline:
voxel sampling, Faster-PFH descriptors, mutual matching with a ratio test, k-core outlier pruning (ROBIN), and a
graduated non-convexity solver for SO(3) or for yaw only (Quatro). C++17 core, Python bindings, a ROS 2 folder.

## Build

- C++: `make cppinstall` (cmake on `cpp/kiss_matcher`; downloads ROBIN and, unless `USE_SYSTEM_TBB=ON`, TBB).
- Python: `pip3 install ./python` after upgrading pip and packaging, or `pip install kiss-matcher`.
- Examples: `cpp/examples` needs PCL and TEASER++ and opens a viewer window; its cmake downloads the example clouds.
- ROS 2: `ros/` (colcon, needs GTSAM and small_gicp).

## Architecture

- `cpp/kiss_matcher/core/kiss_matcher/KISSMatcher.*`: facade. `match()` = voxelize, features, matching and pruning;
  `solve()` = GNC solver; `estimate()` = both. `KISSMatcherConfig(voxel_size, ...)` derives all radii from the voxel size.
- `FasterPFH.*`: one radius search shared by normals and features. `ROBINMatching.*`: FLANN matching, k-core.
- `GncSolver.*`: rotation (GNC-TLS or Quatro) and component-wise translation.
- `python/kiss_matcher/pybind`: bindings; `python/kiss_matcher/io_utils.py`: PCD, PLY and BIN readers.

The library has no ground removal. The paper's "geometric suppression" is Patchwork, run by the caller.

## Docker (replication)

- `Dockerfile`: ROS 2 Humble image (Patchwork includes rclcpp), TEASER++ and Patchwork pinned, library, benchmark.
- `docker/kitti_benchmark/kitti_benchmark.cpp`: registers scan pairs with KISS-Matcher, FPFH + TEASER++ and G-ICP; writes transforms.
- `docker/kitti_benchmark/fetch_kitti.py`: reads single scans out of the public KITTI archive with range requests; poses.
- `docker/kitti_benchmark/evaluate.py`: ground truth preparation, success rate, RTE, RRE, verdict against Table I.
- `docker/kitti_benchmark/run_benchmark.sh`: all steps; `PAIRS=556` for the full list.

`docker build -t kiss-matcher:kitti . && docker run --rm kiss-matcher:kitti`

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/mit-spark__kiss-matcher:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/mit-spark__kiss-matcher:demo osrr/mit-spark__kiss-matcher:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
