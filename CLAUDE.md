# CLAUDE.md

COVINS-G (ICRA 2023) and COVINS (ISMAR 2021): server back-end for collaborative visual-inertial SLAM. C++, ROS 1 (Melodic or Noetic).
Several agents run their own VIO front-end and send keyframes by TCP (port 9033) to one back-end, which finds loops between and within the
agents, merges the maps and runs pose graph optimization.

## Layout

- `covins_backend/`: server. `placerec_gen_be.cpp` + `RelNonCentralPosSolver.cpp` = COVINS-G place recognition (17-point algorithm on 2D keypoints,
  sampled covariance); `placerec_be.cpp` + `Se3Solver.cpp` = COVINS (PnP on map points); `optimization_be.cpp` = PGO and GBA; `map_be.cpp` = maps, merge, trajectory files.
- `covins_comm/`: communication library and `config/config_comm.yaml` (server address).
- `covins_frontend/`: ROS wrapper (`covins_frontend_node`): image + odometry topics -> keyframes, for any VIO.
- `orb_slam3/`: modified ORB-SLAM3 front-end (changes under the macro `COVINS_MOD`).
- The authors' VINS-Fusion front-end is a second repository: `manthan99/VINS-COVINS-adaptation`.

`placerec.type` in `covins_backend/config/config_backend.yaml` selects `COVINS_G` or `COVINS`. Config, vocabulary and output paths come from `__FILE__`
at compile time, so the sources must stay where they were built.

## Build

`install_file.sh <jobs>` in a catkin workspace (see `readme.md`), or the Docker files below.

## Docker

- `docker/Dockerfile` (upstream) builds COVINS and ORB-SLAM3 on ROS Melodic.
- `docker/osrr/Dockerfile` adds, on top of that image, the VINS front-end, OpenVINS, SVO-Pro, measurement output and the headless demo. Build and run commands are in its header.
- `docker/osrr/run_demo.sh`: default demo (MH01-MH03, three ORB-SLAM3 agents in parallel, COVINS-G), prints each row and `[demo] RESULT`; `FULL=1` runs six rows, `STRICT=1` also asks for all of them.
- `docker/osrr/run_scenario.py`: any combination of sequences, front-ends (`orb`, `vins`, `openvins`, `svo`, `svovio`), back-end and playback rate.
- `docker/osrr/evaluate.py`: joint-trajectory RMSE (one alignment for all agents) and loop-transform errors.
- `docker/osrr/instrumentation.patch`: only adds log lines and the switch `COVINS_FIXED_LOOP_WEIGHT`.
- `docker/osrr/fetch_euroc.sh`, `remote_zip.py`: get single EuRoC bags.

With five ORB-SLAM3 agents on 3 CPUs use `--rate 0.4 --stagger 50`: when all start together, the full inertial BA ("VIBA 2") of agent 0 blocks tracking for longer than `orb.imu_stamp_max_diff` (2 s) and the agent stops. A lower `--rate` makes it worse (0.25 with `--stagger 80` still failed in 3 of 5 runs).

The back-end writes a trajectory only every 50 keyframes and after each loop. `rosservice call /covins_gba 0 100` runs one more PGO and writes all keyframes.
