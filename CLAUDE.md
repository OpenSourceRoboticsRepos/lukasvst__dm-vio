# CLAUDE.md

## What this is

DM-VIO (von Stumberg & Cremers, RA-L 2022): monocular visual-inertial odometry built on Direct Sparse
Odometry (DSO). Photometric bundle adjustment (DSO) is coupled with IMU preintegration factors in a GTSAM
factor graph; the paper's contributions are *delayed marginalization* (a second, delayed marginalization
prior that can be readvanced), a pose-graph bundle adjustment (PGBA) IMU initializer, marginalization
replacement when the scale changes, and a dynamic photometric weight.

## Build

Dependencies: Eigen3, SuiteSparse, Boost, yaml-cpp, OpenCV, **GTSAM 4.2a6** (README: "newer versions might not
work"; commit `a738529a` for the exact realtime paper timings) built with
`-DGTSAM_POSE3_EXPMAP=ON -DGTSAM_ROT3_EXPMAP=ON -DGTSAM_USE_SYSTEM_EIGEN=ON`, and **Pangolin v0.6** (required
to build `dmvio_dataset`, even though it can run with `nogui=1`).

    mkdir build && cd build && cmake .. && make -j3      # -> build/bin/dmvio_dataset, build/lib/libdmvio.a

Optional: librealsense (`dmvio_t265` live demo), googletest submodule (`test/`), ziplib.

## Run

    bin/dmvio_dataset files=<imgdir> calib=<camera.txt> imuFile=<imu.txt> tsFile=<times.txt> \
        [gamma=.. vignette=.. mode=0 | mode=1] imuCalib=<camchain.yaml> settingsFile=configs/euroc.yaml \
        preset=0|1 nogui=1 quiet=1 resultsPrefix=<out>/ start=<frame> end=<frame>

- `preset=1` = realtime (paper main results), `preset=0` = non-realtime; `nomt=1` disables multithreading.
- Outputs in `resultsPrefix`: `result.txt` (TUM format, IMU frame, metric after init), `resultKFs.txt`,
  `scalesdso.txt` (estimated scale used for evaluation), `usedSettingsdso.txt`.
- IMU file needs one sample at every image timestamp (EuRoC: true; others: `interpolate_imu_file.py`).
- EuRoC needs no `imuCalib` (defaults in `IMUCalibration::initDefault` are EuRoC's T_cam_imu).
- Running/evaluating datasets is done with https://github.com/lukasvst/dm-vio-python-tools
  (`download_euroc.py` prepares times/camera/imu files, `run_dmvio.py`, `trajectory_evaluation/evaluate.py`).

## Architecture

- `src/main_dmvio_dataset.cpp` – dataset runner (reader, preload, threads, output).
- `src/dso/` – modified DSO (FullSystem, CoarseTracker, OptimizationBackend, IOWrapper).
- `src/IMU/` – IMU integration, `BAIMULogic` (IMU factors in BA), `CoarseIMULogic` (IMU in coarse tracking),
  `IMUSettings` (noise values, T_cam_imu).
- `src/GTSAMIntegration/` – DSO Hessian -> GTSAM factors, `DelayedMarginalization`, `Marginalization`,
  `FEJValues`, Sim(3)/pose transformations.
- `src/IMUInitialization/` – coarse IMU init, PGBA, state machine (`IMUInitializer*`).
- `src/live/` – Realsense T265 live version, IMU interpolation, frame skipping.
- `configs/` – IMU noise yaml for EuRoC / TUM-VI / 4Seasons, TUM-VI and 4Seasons calibrations, ablations.

## Docker (replication)

- `Dockerfile` (Ubuntu 20.04): GTSAM 4.2a6 + Pangolin v0.6 from source, DM-VIO (RelWithDebInfo),
  dm-vio-python-tools pinned at `4d26603`. Build: `docker build --progress=plain --build-arg JOBS=3 -t osrr/lukasvst__dm-vio:demo .`
- `docker/fetch_euroc.sh <data> SEQ...` – EuRoC ASL zips range-extracted from the ETH Research Collection
  (the robotics.ethz.ch URLs used by `download_euroc.py` are dead), via `docker/remote_zip.py`.
- `docker/run_demo.sh` (default CMD) – prepares each sequence like `download_euroc.py` (outside the read-only
  dataset), runs `dmvio_dataset` headless `ITERS` times with the DSO start/end frames and `configs/euroc.yaml`,
  then `docker/eval_euroc.py` calls the authors' `evaluate_run` (SE(3) alignment with the estimated scale) and
  compares the per-sequence median RMSE ATE with paper Table I; prints `[demo] RESULT: PASS|FAIL`
  (PASS = every evaluated sequence finished with median <= 3x the paper value).
- Run: `docker run --rm --cpus=3 --name osrr_dmvio -v <data>:/data:ro -v <out>:/out -e ITERS=3 osrr/lukasvst__dm-vio:demo`
  (env `SEQS`, `ITERS`, `PRESET` (0/1), `EXTRA_ARGS`).
- CPU only; no GPU code in the project.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/lukasvst__dm-vio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/lukasvst__dm-vio:demo osrr/lukasvst__dm-vio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
