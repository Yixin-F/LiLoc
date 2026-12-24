---
venue: ICRA
year: 2025
repo: Yixin-F__LiLoc
url: https://github.com/Yixin-F/LiLoc
commit: ba95710
paper: "LiLoc: Lifelong Localization Using Adaptive Submap Joining and Egocentric Factor Graph"
languages: "C++, Python"
ros: ROS 1 Noetic
upstream_docker: none
replication_files: "Dockerfile, docker/ (fetch_nclt.sh, convert_all.sh, nclt_to_bag.py, headless.launch, play.py, run_demo.sh, evaluate.py)"
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: NCLT 2013-01-10 (complete, 1.8 GB) and the first part of NCLT 2012-01-15 (3.4 of 22 GB), LiDAR packets, IMU and ground truth, public S3 bucket"
demo: "lio mode maps the first 1000 s of nclt_120115, relo mode localises the complete nclt_130110 in that map (2 runs), ATE against the ground truth"
run_command: "docker build -t liloc:demo . && docker/fetch_nclt.sh <data> full && docker run --rm --user \"$(id -u):$(id -g)\" -v <data>:/data liloc:demo /opt/demo/convert_all.sh && docker run --rm --cpus=3 --user \"$(id -u):$(id -g)\" -e FULL=1 -v <data>:/data:ro -v <out>:/out liloc:demo"
result: partial
result_detail: "RESULT: FAIL. relo on complete nclt_130110: ATE xyz 4.09 and 2.48 m (2 runs, limit 1.54; paper Table III 1.232 m) with a prior map from 1000 s of nclt_120115 (1099 key frames; paper: 6459 nodes); 0.88 and 0.87 m until 805 s, then a slip of about 5-8 m outside the prior map in both runs. lio mode alone on nclt_130110: 1.06 m. lio mode on nclt_120115 lost track at 1080 s (paper: complete session, 2.079 m)"
fixes: "no source change; GTSAM 4.2a9 with gtsam_unstable from source; packages.ros.org instead of snapshots.ros.org; own NCLT to bag converter (one scan per LiDAR turn); headless launch; measured point times instead of nclt.yaml's azimuth estimate; player that waits for each processed scan; relo works on a copy of the prior map because save_map deletes it"
image_size: 4.37 GB
build_minutes: 11
work_minutes: 295
date: "2026-12-24"
---

## Summary

LiLoc has two modes. `lio` is LiDAR-inertial SLAM and saves a prior map. `relo` localises a new session in that map, and extends the map where the new session leaves it.

Both modes build and run unchanged on ROS Noetic. I ran the multi-session experiment of the paper's Table III, NCLT 2013-01-10 localised in a map of NCLT 2012-01-15, with a shorter prior map.

- The position error on the complete new session was 4.09 m and 2.48 m in two runs. The paper reports 1.232 m, and my limit, set before the runs, was 1.54 m. The demo ends with `RESULT: FAIL`.
- Until 805 s of 1022 s the error was 0.88 m and 0.87 m. In both runs the estimate then slipped by several metres at the same place (a third run, with the point-time setting of `nclt.yaml`, did the same: 4.05 m), about 40 m from the nearest part of the prior map.
- `lio` mode alone, without the prior map, reached 1.06 m on the same session.

Result: **partial**. The method ran on the paper's data, but the prior map was much smaller than the paper's, and the error is 2 to 3.3 times larger.

## Repository

- `src/imageProjection.cpp` (deskew), `src/imuPreintegration.cpp` (IMU odometry), `src/mapOptmization.cpp` (scan-to-map, key frames, save services).
- `include/dataManager/dataLoader.hpp` (prior map and submaps), `include/egoOptimization/anchorOptimize.hpp` (joint factor graph).
- Configurations for NCLT, M2DGR and the authors' two datasets. No sample data, NCLT converter, evaluation script or Docker files. The pose initialization of the paper (Table I) is not in the repository: the README says to set the pose by hand in RViz.

## Steps

1. **Target.** Tables II and III use NCLT 120115, 120122, 120202 and M2DGR s1, s2, and for multi-session NCLT 120115 as the prior with 120429, 120615, 120511 and 130110 as new sessions. I took 130110: it is the shortest (1.14 km). 
2. **Prior map.** The LiDAR archive of 2012-01-15 is 22 GB, over the download limit of this study, so I downloaded the first 3.4 GB. From the two ground truths, 65 % of the new session is within 5 m of the first 1500 s of the prior session, 60 % within 5 m of the first 1000 s, and 89 % within 5 m of the complete session.
3. **Pass criterion, written before the first run and not changed:** relo mode on the complete nclt_130110, 2 runs, each with an ATE xyz (RMSE after SE(3) alignment) of at most 1.54 m (1.25 x 1.232 m), and at least 95 % of the scans that pass LiLoc's 0.2 s filter processed.
4. **Build.** GTSAM needs `gtsam_unstable`, which `include/utility.h` includes. No source change was needed. Builds used at most 2 jobs.
5. **Data conversion.** The authors do not publish their converter (open issue #12). The extrinsic in `config/nclt.yaml` is the identity with a z offset of 0.28 m, and `imuGravity` is positive, so points and IMU are both given in x forward, y left, z up axes.
6. **Point times.** `nclt.yaml` has `have_ring_time_channel: false`: LiLoc then estimates the time of each point from its azimuth, for a LiDAR that turns clockwise seen from +z. In the z-up axes this LiDAR turns the other way, and the estimate is wrong by 20-25 ms on average (3 scans). In NCLT's own z-down axes the estimate is right (0.2-2 ms), but then the IMU gravity has the wrong sign for the configuration. The axes of the authors' bag are not known. I decided before the first run to use the measured packet times (`true`). Step 11 has the comparison.
7. **Scans.** The first converter wrote one message per 0.1 s, the 10 Hz that the paper gives. In the packets the LiDAR makes 7.63 turns/s, so such a message covers only 275 degrees. With it, `lio` mode on nclt_120115 slipped by 2-3 m after 66 s (ATE 1.11 m over 110 s), and one longer run diverged after about 95 s. With one message per turn the ATE over the same 110 s was 0.15 m. I changed the converter to one message per turn.
8. **Player.** Three longer runs then failed or were stopped for reasons outside the method:
   - The disk of the computer was busy with other work, so the bag stopped for seconds (43 % of the scans processed; `lio` diverged at 455 s, and the IMU node crashed). The next run hung on opening the bag. I moved the data to the SSD.
   - I had changed the player to wait for each processed scan, so that a busy computer slows the playback and drops nothing. The first version waited for the wrong scans and was stopped. The corrected version was used in all the runs below: 3864 of 3865 scans processed.
9. **Prior map, 1500 s.** With all scans processed (4275 of 4276), `lio` mode lost track at 1080-1092 s, while the robot turned in place at the end of a long straight stretch: the estimate slid 19 m along it, and "Large velocity, reset IMU-preintegration!" followed. Before that, the ATE in windows of 60 s was 0.07-0.60 m. This was one run. The paper reports 2.079 m for this mode on the complete session. I shortened the prior to 1000 s. This choice was made after that failure, and before any relo run in a map of nclt_120115.
10. **Demo.** The prior map has 1099 key frames (1098 of them within the time of the ground truth), ATE 0.93 m over 1169 m. The initial pose came from the two ground truths, rounded to 0.1 m and 1 degree; it replaces the click in RViz. Two relo runs and one `lio` run on nclt_130110, all at up to 1x, on 3 CPUs.
11. **Point times as in `nclt.yaml` (`false`),** one relo run in the same prior map: ATE 4.05 m on the complete session and 0.87 m until 805 s, with the slip at the same place. So the choice of point times does not explain the failure. An earlier run with this setting was stopped after about 150 s to change the setup, without a result.
12. **Evaluator.** `docker/evaluate.py` gives the same four numbers as evo on two short runs (0.125 / 2.831 / 0.125 / 0.127 m).

## Result

```
[demo] relo_1: ATE xyz 4.090 m (limit 1.54), scans processed 100.0 % (limit 95 %): NOT ok
[demo] relo_2: ATE xyz 2.481 m (limit 1.54), scans processed 100.0 % (limit 95 %): NOT ok
[demo] RESULT: FAIL
```

| nclt_130110, ATE xyz (m) | this study | paper |
|---|---|---|
| relo, prior from nclt_120115 | 4.09 / 2.48 (1099 key frames) | 1.232 (6459 nodes), 1.377 (8994), 2.486 (4218) |
| the same, first 805 s only | 0.88 / 0.87 | - |
| lio mode, no prior map | 1.06 (first 805 s: 0.78) | - |

| other values | this study | paper |
|---|---|---|
| xyz_rpy, relo on nclt_130110 | 4.97 / 3.76 (same axes: 4.09 / 2.48) | 2.881 |
| time per scan, relo | 151 / 150 ms (3 CPUs of a shared computer) | 47.26 ms (R9-7940HS) |
| time per scan, lio | 41 ms | 26.7-33.2 ms (Table II, NCLT) |

- **Where it goes wrong.** The local error (windows of 30 s) of both relo runs is 0.04-0.17 m in the whole session except at 810-840 s, where the robot moves slowly with stops. There the estimate drifts by about 8 m and 8 degrees in run 1, and 5 m and 6 degrees in run 2. Later the robot comes back to the prior path (0.7 m at 900 s), but the estimate is then 7-10 m too high, no prior node is within the 5 m search radius, and the prior map is not used again.
- **In the prior map** (53 % of the scans had at least two prior nodes within 5 m) the error in the frame of the prior map is 1.04 m in both runs, close to the error of the prior map itself (0.93 m).
- **xyz_rpy.** NCLT's body axes have z down. With LiLoc's z-up axes this leaves a constant 180 degree rotation, which adds sqrt(8) = 2.828 to the full-transformation error of evo: a short run with 0.125 m gives 2.831. So our xyz_rpy is given in both forms.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Yixin-F__LiLoc.git
cd Yixin-F__LiLoc
docker build --progress=plain -t liloc:demo .
docker/fetch_nclt.sh <data>        # about 5.5 GB; <data> needs 40 GB, on a fast disk
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data liloc:demo /opt/demo/convert_all.sh
mkdir -p <out>
docker run --rm --cpus=3 --user "$(id -u):$(id -g)" -e LIO_ON_NEW=1 \
    -v <data>:/data:ro -v <out>:/out liloc:demo        # about 95 minutes
```

The scripts next to this file are a later version: a short demo is the default, `docker/fetch_nclt.sh <data> full`
and `-e FULL=1` give the experiment of this log, every criterion is printed with the same limits, and the exit code
covers the working parts (`-e STRICT=1`: all criteria).

`PRIOR_SECONDS=1500` repeats the failure of step 9, `POINT_TIMES=false` the comparison of step 11.

## Limitations / notes

- The prior map is the main difference from the paper: 1000 s of a session of 6706 s. The new session leaves it at about 595 s. The complete prior session passes within 5 m of nearly the whole path until 950 s, and within 0.5 m of the place of the slip (at 6086 s of that session). So with the paper's prior map LiLoc would have had prior constraints there. This experiment cannot say whether the slip would then have happened.
- The authors' bags are not public, so axes, scan rate and point times of this study may differ from theirs.
- One new session of four, no comparison method, and not Table I, whose method is not in the repository.
- Findings in the code, seen in the source; the first one also in the runs:
  - `save_map` in relo mode deletes `savePCDDirectory` (`mapOptmization.cpp:431`), the directory that holds the prior map, and writes an empty pose graph there: 0 bytes after both relo runs. The map cannot be loaded again. `save_session` is not affected.
  - The weights from the registration error are computed (`anchorOptimize.hpp:449`), but the factors use the constant `matchNoise_` (`:457`). The paper says that the prior constraints are weighted by the registration error.
  - `margilization()` (`anchorOptimize.hpp:197`) computes three covariances and does not use them (also open issue #20).
  - The 0.2 m filter of the prior submaps has no effect: line 336 of `dataLoader.hpp` copies the unfiltered cloud over the filtered one.
  - In relo mode every processed scan becomes a key frame (the check is commented out in `saveRELOKeyFramesAndFactor`), in lio mode one per metre. This does not explain the slip, see the next section.
- Open issues with related reports: #11 (bad results on M2DGR), #12 (NCLT conversion, large velocities), #18 (drift on NCLT).
- One 1x run of the first converter on nclt_130110 also diverged at about 80 s, while four others at 1x passed that place; the disk problem may have been the cause, but this is not confirmed.

## Additional tests (2026-12-24)

One run each, with test switches in a copy of the code. The released code is unchanged in the image.

- **The slip at 815-840 s.** Offset of the estimate at 828 s and 860 s, after an alignment on 745-805 s:

  | run | at 828 s (m) | at 860 s (m) | ATE, complete (m) |
  |---|---|---|---|
  | relo 1 / 2 | 6.4 / 4.5 | 8.3 / 5.7 | 4.09 / 2.48 |
  | relo, point times estimated | 4.3 | 9.9 | 4.05 |
  | relo, key-frame check restored | 2.4 | 10.4 | 2.83 |
  | lio, no prior map | 1.1 | 4.6 (height) | 1.06 |
  | relo started at 530 s | 1.5 | 4.4 | - |
  | the same, key-frame check restored | 1.6 | 1.5 | - |

  All runs, also lio mode, have trouble at this place, and the key-frame check does not avoid it. The NDT factor is not used there: outside the prior map the optimisation takes a few ms per scan, except when a new submap is made. The cause was not found. Our data conversion cannot be excluded.
- **`save_map` in relo mode.** On a copy of the prior map, the next start in relo mode loads 0 nodes and ends with a segmentation fault. When relo mode writes to a subdirectory (`/current_session`) the prior map stays, and the next start loads its 1099 nodes. `save_session` writes the updated central session, but not the trajectory of the current session. A start in relo mode with that directory as the prior map loads its 1611 nodes and works.
- **First 240 s of the new session**, released code: ATE 0.380 m. With the weights from the registration error: 0.387 m (the score is at its upper limit of 2 for more than half of the factors). With the filtered submaps: 0.376 m, 32 % fewer points in the submaps, and 164 instead of 182 ms for the optimisation on a busy computer.

- **Short demo** (default of the scripts in this branch: 300 s of the prior session, 240 s of the new one), run as the default user of the image: ATE 0.38 m, 99.9 % of the scans, 13 minutes, exit code 0. On the two complete relo runs above, the new verdict gives exit code 0, and 1 with `STRICT=1`.

## Reviewer note (2026-12-24)

- The ATE of all runs was computed again with a separate script (interpolated ground truth, SE(3) alignment): 4.09 and 2.48 m on the complete session, 0.88 and 0.87 m until 805 s,
  1.06 m for `lio` mode, 4.05 m with the other point times, 0.93 m for the prior map. Same values as above.
- The source lines were read: the directory removed before saving (`mapOptmization.cpp:431`), the unused weights (`anchorOptimize.hpp:449` and `:457`) and the overwritten filter result (`dataLoader.hpp:336`).
- `partial`: both modes run on the data of the paper, but with a prior map of 1000 s instead of 6706 s, so Table III could not be compared under equal conditions.
- The disk load that spoiled one early run came from other work on the same computer; that run is not used for the results.
