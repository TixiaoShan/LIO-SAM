---
venue: IROS
year: 2020
repo: TixiaoShan__LIO-SAM
url: https://github.com/TixiaoShan/LIO-SAM
commit: 0be1fbe
paper: "LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping"
languages: C++
ros: ROS 1 Kinetic
upstream_docker: "Dockerfile works unchanged (Kinetic, GTSAM 4.0.3 from the borglab PPA)"
replication_files: docker/Dockerfile.demo, docker/demo/ (run_demo.sh, demo.launch, recorder.py, evaluate.py, campus.yaml, campus_small_ends.txt)
base_image: osrf/ros:kinetic-desktop-full-xenial (through the upstream Dockerfile)
gpu_required: "no"
data: "authors' campus_small bag (1.75 GB) and M2DGR street_08 (5.4 GB), both already available from earlier replications; the bags of the paper's tables were not downloaded (robots.txt of the hosts excludes automatic clients)"
demo: "campus_small bag at 1x through the unmodified nodes, without RViz, as LIO-odom, LIO-GPS and LIO-SAM; RMSE against GPS, end-to-end error, mapping time, PASS/FAIL"
run_command: "docker build -t liosam-kinetic-xenial . && docker build -f docker/Dockerfile.demo -t lio-sam:demo docker && docker run --rm --cpus=3 -v <data>:/data:ro -v <out>:/out lio-sam:demo"
result: partial
result_detail: "authors' campus_small bag (not a row of the paper's tables), 9 runs at 1x on 3 CPUs: all stable, RMSE to GPS 0.39-0.40 m, mapping 53-59 ms per scan, but demo FAIL: LIO-SAM end-to-end error 0.36 / 0.26 / 0.32 m against a limit of 0.30 m, and no better than LIO-odom (means 0.31 and 0.32 m), because no loop was closed before the bag ends; same accuracy at 3x, diverges at 5x and 10x on 3 CPUs, but not on 8 CPUs (one run each; paper: 10x). M2DGR street_08, one run each: RMSE 0.34 m, 0.21 m with loop closure. The paper's Campus and Park bags were not obtained"
fixes: "none in the authors' code or Dockerfile; added a layer without RViz, a recorder and an evaluator (upstream has none), and a reference for the end position by scan registration, because the bag stops 8 m from its start"
image_size: "3.74 GB"
build_minutes: 3
work_minutes: 120
date: "2026-12-31"
---

## Summary

LIO-SAM builds with its own Dockerfile, unchanged, and runs in real time on 3 CPUs of an i7-11700KF.
On the authors' `campus_small` recording, nine runs at 1x (three each of LIO-odom, LIO-GPS and LIO-SAM) were stable:
no restart, no reset of the IMU preintegration, at least 2018 of 2022 scans mapped, and an RMSE against GPS of 0.39 to 0.40 m.

The demo still prints **FAIL**, and the result is **partial**:

- Two of three LIO-SAM runs miss the end-to-end limit written before the first run (0.36 and 0.32 m, limit 0.30 m).
- LIO-SAM is not better than LIO-odom here (0.31 against 0.32 m). No loop was closed: the recording stops 8 m before its
  start, and the ICP score of every loop candidate was still above the threshold of the code. So this bag cannot show the paper's main
  result, the gain from loop closure (9.44 m to 0.12 m on Campus).
- `campus_small` is not a row of the paper's tables. The bags of the tables were not downloaded (see Steps, 2).

## Repository

- One catkin package with four nodes: `imageProjection`, `featureExtraction`, `mapOptmization`, `imuPreintegration`.
- GPS goes through `robot_localization`. GPS factors are off by default (`gpsTopic: "odometry/gpsz"`).
- No tests, no evaluation script, no ground truth (issue 389).

## Steps

1. **Upstream Dockerfile**, tried first: it builds without changes in about 3 minutes. It installs GTSAM 4.0.3 (`ppa:borglab/gtsam-release-4.0`), the version
   that the README asks for, so no other version was used. ROS packages came from `snapshots.ros.org`, which answered normally for Kinetic.
   The Dockerfile clones the repository from GitHub; the clone was at the replicated commit, 0be1fbe.
   Its `catkin_make` has no job limit, so this one compilation (86 s) used more than 3 jobs.
2. **Data.** The README links a public Google Drive folder with all the bags. Its listing opens without a login, but the
   `robots.txt` of the download host (`drive.usercontent.google.com`) disallows all automatic clients. Older
   versions of the README (until February 2021) have Dropbox links; `robots.txt` of Dropbox disallows `/s/`. I stopped there.
   No bag was requested. I had requested one listing page that `drive.google.com/robots.txt` also excludes (`/embeddedfolderview`), before reading that file.
   - `campus_small_dataset.bag` was already available (replication of LIO-PPF). It has 4043 scans in 408 s, a 547 m path, 203912 IMU messages (500 Hz on average) and GPS at 5 Hz.
   - The paper's Campus sequence has 9865 scans and 1437 m, so it is another recording.
3. **Criteria**, written before the first run of LIO-SAM and not changed. Paper values are from Tables II to IV, read from the page images of arXiv 2007.00258v3.
   - C1: no restart, no IMU reset, at least 95 % of the scans that the 0.15 s rule of the code selects are mapped.
   - C2: RMSE against GPS, without z: LIO-SAM at most 1.44 m, LIO-GPS at most 1.64 m (1.5 times the paper's Park values).
   - C3: end-to-end error: LIO-SAM at most 0.30 m; LIO-GPS 2.7 m and LIO-odom 3.7 m (the paper's Campus values scaled by path length).
   - C4: mean mapping time at most 100 ms per scan (paper: 97.8 ms).
   - C5: mean end-to-end error of LIO-SAM below those of LIO-GPS and LIO-odom.
4. **End-to-end reference.** The bag does not end where it starts: GPS and scan registration both give 7.7 m. The reference position of the last scans
   comes from point-to-plane registration to the first scan (`register_ends.py`, in the `osrr-replication` branch of our fork), without LIO-SAM. Its own scatter is about 0.1 m
   (0.04 to 0.07 m per axis), so it cannot confirm an error as small as the paper's 0.12 m.
5. **Runs** at 1x, then stress runs at 2x, 3x, 5x and 10x, one each. The 5x run was the first of all and also tested the scripts.
6. **Why no loop was closed** (separate diagnostic run at 1x): six candidates were found in the last 5 s, none was accepted. I recomputed the ICP score from the published
   clouds with a small ICP of my own (not PCL's): 0.58, 0.63, 0.58, 0.56, 0.50 and 0.32, against `historyKeyframeFitnessScore: 0.3`. It was falling as the
   sensor came near the start, so the recording seems to end just before a loop would be accepted.
7. **Exploratory run, after the FAIL** (not part of the result): the same LIO-SAM configuration with `historyKeyframeFitnessScore: 1.0`. Six loop factors were
   accepted. End-to-end error 0.26 m, RMSE 0.36 m, which is about the same as without loops. So the threshold is what stopped the loops, and closing them this late changes little.
8. The final image differs from the one of the nine runs in two points: file permissions (0.5 GB smaller) and one extra line in the summary. The run in step 7 used the final image.

## Result

`campus_small`, 1x, `--cpus=3`, host load 1.8 to 5.8 on 16 threads:

| Run | Mapped / selected scans | RMSE 2D, m | End-to-end, m / deg | Mapping, ms (95 %) | CPUs used | Criteria |
|---|---|---|---|---|---|---|
| LIO-odom 1 | 2018 / 2022 | 0.39 | 0.32 / 0.77 | 53.5 (86.0) | 0.95 | ok |
| LIO-odom 2 | 2020 / 2022 | 0.39 | 0.29 / 0.74 | 57.1 (101.9) | 0.98 | ok |
| LIO-odom 3 | 2020 / 2022 | 0.40 | 0.36 / 0.79 | 54.3 (102.7) | 0.95 | ok |
| LIO-GPS 1 | 2020 / 2022 | 0.39 | 0.26 / 0.71 | 54.7 (86.8) | 0.97 | ok |
| LIO-GPS 2 | 2020 / 2022 | 0.40 | 0.30 / 0.78 | 58.0 (100.9) | 0.98 | ok |
| LIO-GPS 3 | 2020 / 2022 | 0.39 | 0.30 / 0.75 | 56.0 (96.9) | 0.96 | ok |
| LIO-SAM 1 | 2020 / 2022 | 0.40 | 0.36 / 0.79 | 58.0 (107.9) | 0.99 | C3 failed |
| LIO-SAM 2 | 2020 / 2022 | 0.39 | 0.26 / 0.72 | 58.3 (106.4) | 0.99 | ok |
| LIO-SAM 3 | 2020 / 2022 | 0.40 | 0.32 / 0.78 | 59.0 (109.6) | 0.99 | C3 failed |

```
[demo] C5 mean end-to-end error: odom 0.32, gps 0.29, sam 0.31 m: failed
[demo] RESULT: FAIL
```

Beside the paper (other sequences, so not a direct comparison):

| Quantity | Paper | Here, campus_small |
|---|---|---|
| End-to-end error, LIO-odom / LIO-GPS / LIO-SAM | Campus: 9.44 / 6.87 / 0.12 m | 0.32 / 0.29 / 0.31 m (means) |
| RMSE against GPS, LIO-odom / LIO-GPS / LIO-SAM | Park: 23.96 / 1.09 / 0.96 m | 0.39 / 0.39 / 0.40 m (means) |
| Mapping time per scan, LIO-SAM | Campus: 97.8 ms (i7-10710U) | 58.4 ms (i7-11700KF, 3 CPUs) |

**GPS factors work.** The RMSE above is after a 2D alignment. Without alignment it is 30.7 m for LIO-odom, whose heading is 24 degrees
off, and 0.81 to 0.86 m for LIO-GPS and LIO-SAM: the GPS factors place the path in the east-north frame.

Stress test, LIO-SAM, one run each on 3 CPUs (paper: 10x on Campus):

| Playback asked / achieved | Mapped scans | IMU resets | RMSE 2D, m | End-to-end, m | CPUs used |
|---|---|---|---|---|---|
| 2x / 1.99x | 2004 / 2022 | 0 | 0.38 | 0.24 | 1.97 |
| 3x / 2.98x | 1865 / 2022 | 0 | 0.39 | 0.33 | 2.69 |
| 5x / 4.95x | 624 / 2022 | 82 | 456 | 1199 | 2.97 |
| 10x / 9.79x | 162 / 2022 | 39 | 1632 | 2106 | 2.96 |

At 3x, the rate in the README, the accuracy is the same as at 1x. At 5x and 10x the 3 CPUs are fully used and the estimate diverges. The paper's laptop has 6 cores;
for runs with 8 CPUs see "Test of this branch".

### Supplementary: M2DGR street_08

This sequence is not in the paper. It has a Velodyne HDL-32, a 9-axis IMU at 144 Hz and an independent ground truth; the local bag has no GPS. Settings: the LIO-SAM file
of the M2DGR authors (not included here, because the repository that it comes from has no licence). One run each at 1x, no pass criterion. The four errors are the KITTI and KISS-ICP metrics, over all mapped scans.

| Run | Mapped / selected | Loops | rel. % | rel. deg/100 m | ATE, m | ATE, deg | Keyframe RMSE 2D, m | Mapping, ms (95 %) |
|---|---|---|---|---|---|---|---|---|
| no loop closure | 2110 / 2456 | 0 | 1.22 | 2.46 | 2.61 | 3.62 | 0.34 | 217 (426) |
| loop closure | 1991 / 2456 | 117 | 1.22 | 1.73 | 2.29 | 1.79 | 0.21 | 236 (490) |
| LIO-SAM in the LIO-EKF paper, Table I, no loop closure | - | - | 3.73 | 5.78 | 4.21 | 6.36 | - | 60 (average of its M2DGR sequences) |

- Loop closure works here: 117 loop factors, and a lower position and heading error in this pair of runs.
- With 32 rings the mapping does not keep up on 3 CPUs: 14 % and 19 % of the selected scans were dropped. No run diverged.
- Our errors are lower than those in the LIO-EKF paper. Its LIO-SAM settings are not published, so the reason is not known.

### The code and the paper

The paper matches each scan to the 25 most recent keyframes. The released code uses the keyframes within 50 m of the
current position, old ones included, plus those of the last 10 s (`src/mapOptmization.cpp`, lines 862 to 897). When the sensor comes back to its start, LIO-odom is therefore
matched to the first keyframes again. This may be why LIO-odom has such a small end-to-end error here; it was not tested.

The history of the repository explains the difference. `extractForLoopClosure()`, which takes the most recent keyframes, is still in the file. In the first commit it was
called when the loop closure was enabled; since commit 24ac9f2 (29 July 2020) that call is commented out and `extractNearby()` is always used. So two comments in
`config/params.yaml`, "when loop closure disabled" (line 79) and "when loop closure enabled" (line 84), describe the first version, and `surroundingKeyframeSize` has no effect now.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TixiaoShan__LIO-SAM.git
cd TixiaoShan__LIO-SAM
docker build -t liosam-kinetic-xenial .                  # the authors' Dockerfile
docker build -f docker/Dockerfile.demo -t lio-sam:demo docker
# download campus_small_dataset.bag by hand from the dataset folder in README.md into <data>
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 --memory=24g -v <data>:/data:ro -v <out>:/out lio-sam:demo                 # 22 minutes
docker run --rm --cpus=3 --memory=24g -v <data>:/data:ro -v <out>:/out -e REPEATS=3 lio-sam:demo    # the nine runs
docker run --rm --cpus=3 --memory=24g -v <data>:/data:ro -v <out>:/out -e CONFIGS=sam -e RATE=3 lio-sam:demo
# M2DGR street_08: LiDAR + IMU bag and ground truth as in the LIO-EKF replication (docker/fetch_data.py there).
# m2dgr.yaml, dump_ends.py and register_ends.py are only in this osrr-replication branch.
docker run --rm --cpus=3 --memory=24g -v <data>:/data:ro -v <out>:/out -e BAG=/data/street_08_lidar_imu.bag \
  -e GT=/data/street_08_gt.txt -e SETTINGS=/opt/demo/m2dgr.yaml -e CONFIGS="odom loop" lio-sam:demo
```

`<data>` and `<out>` are absolute paths. A PASS/FAIL is given only for `campus_small`.

## Limitations / notes

- None of the paper's five sequences was run (Rotation, Walking, Campus, Park, Amsterdam). With the Park and Campus bags, downloaded by hand,
  Tables II and III could be tried; `evaluate.py` would need the end reference of the Campus bag. The Amsterdam bag is not in the folder.
- The baselines LOAM and LIOM were not run.
- The paper keeps only consistent GPS for Campus, and only some regions for Park. That selection is not published. Here all the fixes of the bag were offered to the code.
- The GPS of the bag is the reference for the RMSE and also an input of LIO-GPS and LIO-SAM, as in the paper.
- The mapping time is measured outside the nodes, from the arrival of the features to the arrival of the pose. It includes message transport and waiting.
- The clock of the ROS nodes is wall time, as in the README (no `--clock`).
- A short evaluation container (1 CPU) ran beside the diagnostic run. All other runs were alone.

## Reviewer note (2026-12-31)

Recomputed with separate code from the saved trajectories, the GPS messages of the bag and the ground truth of M2DGR: the 2D RMSE of all 14 `campus_small` runs and
of both street_08 runs is the same (0.39 to 0.40 m at 1x, 0.38 and 0.39 m at 2x and 3x, 456 and 1632 m at 5x and 10x, 0.34 and 0.21 m for street_08). The end-to-end
errors agree within 0.03 m; without the filter that the evaluator applies to its reference poses, all three LIO-SAM runs but one are still above the limit of 0.30 m, and
two of three LIO-GPS runs give 0.32 m, so differences of this size between the three configurations have no meaning. The search of old keyframes within a radius was
read in `extractNearby`. The result stays `partial`: no sequence of the paper's tables was run.

## Test of this branch

Files changed for this branch, compared with the image of the results above: `m2dgr.yaml`, `dump_ends.py` and `register_ends.py` are left out, `run_demo.sh` prints the
commit of LIO-SAM in the image, and some comments were changed. No criterion was changed.

**Final test** (2026-12-31), from a fresh clone. The authors' Dockerfile was built again without cache (2 minutes, on 3 CPU cores, although `catkin_make` starts
`make -j16`). It clones `master` from GitHub: 0be1fbe. Then the default demo, `--cpus=3 --memory=24g`, host load 1.2 to 2.0, 22 minutes:

| Run | Mapped / selected scans | RMSE 2D, m | End-to-end, m / deg | Mapping, ms (95 %) | Criteria |
|---|---|---|---|---|---|
| LIO-odom | 2020 / 2022 | 0.39 | 0.31 / 0.76 | 56.0 (99.6) | ok |
| LIO-GPS | 2020 / 2022 | 0.39 | 0.27 / 0.70 | 58.4 (105.1) | ok |
| LIO-SAM | 2020 / 2022 | 0.40 | 0.32 / 0.78 | 56.1 (103.6) | C3 failed (limit 0.30 m) |

C5 failed too (LIO-SAM is not better than the other two), so the demo ends with `RESULT: FAIL`, as before.

**Addition: 5x and 10x with 8 CPUs** (2026-12-31, not part of the criteria). LIO-SAM, one run each with the earlier demo image, `--cpus=8`, on the same i7-11700KF
(8 cores, 16 threads), host load 0.3 to 3.2:

| Playback asked / achieved | Mapped scans | IMU resets | RMSE 2D, m | End-to-end, m | Mapping, ms (95 %) | CPUs used |
|---|---|---|---|---|---|---|
| 5x / 4.95x | 1404 / 2022 | 0 | 0.38 | 0.16 | 65.7 (109.0) | 3.50 |
| 10x / 9.82x | 730 / 2022 | 0 | 0.35 | 0.10 | 60.5 (96.2) | 4.34 |

Neither run diverged, and the RMSE is about the same as at 1x. So the divergence with 3 CPUs most likely comes from our CPU limit. The demo prints FAIL for both, because C1 asks
for 95 % of the selected scans, and at these speeds scans are dropped. The paper also calls a speed good when the performance is similar to 1x. The lower
end-to-end errors are within the scatter of the reference and of single runs; they do not show that faster playback is more accurate.
