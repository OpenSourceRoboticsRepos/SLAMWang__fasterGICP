# CLAUDE.md

## What this is

FasterGICP (Wang, Xu, Farzin, Dai, Chen, "FasterGICP: Acceptance-Rejection Sampling Based 3D Lidar
Odometry", IEEE RA-L 7(1), 2022, doi 10.1109/LRA.2021.3124072). A fork of
[fast_gicp](https://github.com/SMRT-AIST/fast_gicp) (koide3) that adds a two-step point filter based on
acceptance-rejection sampling to GICP lidar odometry:

1. first-step filter (`use_sampling_`, in covariance estimation): each source point is rejected with
   probability 1 - exp(-s3^2/0.25), s3 = smallest normalized singular value of its local covariance, so
   non-planar points are mostly dropped;
2. second-step filter (`use_kernal_`, "probability kernel", in the linearization): a correspondence with
   Mahalanobis error e is skipped with probability exp(-e^2/0.01), i.e. already well-aligned points are
   mostly dropped.

Both filters only act after scan 50 (`index_ > 50`) and draw from `rand()` inside OpenMP loops, so runs
are not bit-for-bit repeatable.

Fewer points means faster registration, which in turn allows scan-to-model matching in real time.

## Build

Plain CMake (no ROS). Dependencies: PCL (1.8), Eigen3, OpenCV 3 (`include/utility.h` includes
`<opencv/cv.h>`, removed in OpenCV 4), Boost, OpenMP. CUDA is optional (`-DBUILD_VGICP_CUDA=ON`, needs
thirdparty/nvbio, which is not in the repository) and is not used by the KITTI program.

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j3            # -> libfast_gicp.so, gicp_kitti
```

## Run

`build/gicp_kitti` reads `../include/settings.txt` (relative to the working directory):
`resolution_source/target`, `use_prob_kernal` (second filter), `use_sampling` (first filter),
`use_scan2model` (`s` scan-to-scan, `m` scan-to-model), `kitti_path` (expects
`<kitti_path>sequences/<seq>/velodyne/*.bin`), `kitti_sequence`, `save_path`. It writes
`traj<seq>_...txt` (KITTI-format poses, cam0 frame through a hard-coded velo->cam matrix, the one of the
2011_10_03 drives, seq 00-02), `pose_errors_...txt` (per-frame relative error vs ground truth, then fps
and filter statistics) and `errors_...txt` (matching errors). It shows the trajectory in a
`PCLVisualizer` window, so it needs a display (Xvfb in Docker). `run.sh` passes command-line arguments
that the program ignores.

Upstream bug: `gt_pose_path` is never assigned, so the ground-truth file cannot be read and
`transpose.at(i)` throws `std::out_of_range` on the first scan. The Docker image patches its copy of
`src/kitti.cpp` to read `gt_pose_path` from `settings.txt`, and to print the time of each `gicp.align()`
call (`[align_ms] <scan> <ms>` on stderr; kitti.cpp measures it but never prints it).

## Architecture

- `include/fast_gicp/gicp/` and `src/fast_gicp/gicp/`: GICP/VGICP from fast_gicp, with the FasterGICP
  additions in `fast_gicp.hpp` / `impl/fast_gicp_impl.hpp` (`use_sampling_`, `use_kernal_`,
  `setSourceSortedCloud`, `setTargetsortedCloud`, `setInit_Guess`, `get_matchingerror`).
- `src/kitti.cpp`: KITTI odometry driver (`gicp_kitti`), scan-to-scan or scan-to-model (local map of
  the last keyframes).
- `src/imageProjection.cpp`, `include/utility.h`: LeGO-LOAM style range-image projection, linked but
  only used in commented-out code. `src/campus.cpp`, `src/align.cpp`, `src/featureAssociation.cpp`: not
  built.
- `src/fast_gicp/cuda/`: CUDA VGICP/NDT from fast_gicp (optional, unused).

## Docker

`Dockerfile` (Ubuntu 18.04, CPU only) builds `gicp_kitti` with `make -j3` and runs
`docker/run_demo.sh`: KITTI odometry seq 04 (271 scans) with FasterGICP (`use_sampling=1`,
`use_prob_kernal=1`) and with the fast_gicp baseline (both 0), KITTI odometry metric for each
(`docker/eval_kitti.py`), `[demo] RESULT: PASS|FAIL`. Data: `docker/fetch_kitti.py` extracts only the
Velodyne scans from the public KITTI raw-data mirror with HTTP range requests, plus ground-truth poses.

```bash
docker build -t fastergicp .
docker run --rm --cpus=3 -v "$PWD/kitti:/data" fastergicp
docker run --rm --cpus=3 -v "$PWD/kitti:/data" -e MATCHING=m fastergicp   # scan-to-model
```
