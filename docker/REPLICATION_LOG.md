---
venue: IROS
year: 2024
repo: mikihiroikura__RATE
url: https://github.com/mikihiroikura/RATE
commit: 369f674
paper: "RATE: Real-time Asynchronous Feature Tracking with Event Cameras"
languages: C++
ros: ROS 1 Melodic
upstream_docker: Dockerfile works (osrf/ros:melodic-desktop-full, libcaer, Ceres 2.1.0; builds unchanged in about 14 min)
replication_files: docker/Dockerfile.demo, docker/rate_headless.launch, docker/run_demo.sh, docker/haste_bag_to_tracks.py, docker/eval_tracks.py
base_image: osrf/ros:melodic-desktop-full (via the upstream Dockerfile image)
gpu_required: "no"
data: downloaded Event Camera Dataset boxes_6dof.bag (1.8 GB)
demo: plays the first 25 s of boxes_6dof into the SAE corner detector and the RATE tracker headless, records the tracks and scores the first 30 trackers against KLT tracks on the DAVIS frames with rpg_feature_tracking_analysis (Table IV protocol)
run_command: docker build -t rate:latest . && docker build -f docker/Dockerfile.demo -t rate:demo . && docker run --rm --cpus=3 -v <data>:/data:ro rate:demo
result: partial
result_detail: "boxes_6dof first 25 s, first 30 trackers, Eq.(4): error 0.79 / 0.93 px and feature age 0.84 / 0.83 s in two runs vs Table IV 0.79 px, 0.76 s (PASS both); tracker output lag median 34 ms at 1x on 3 CPUs; Eq.(5) run 1.67 px, 1.71 s vs Table V 1.70 px, 1.22 s"
fixes: git submodules cloned at the recorded commits (URLs switched from git@ to https); headless launch without dvs_renderer, tracking_renderer and image_view; rpg_feature_tracking_analysis first-tracks-only filter replaced so asynchronously started tracks are scored (the paper's modification is not published); haste_track times shifted back to absolute event time
image_size: 3.5 GB
build_minutes: 15
work_minutes: 80
date: "2026-12-21"
---

## Summary

RATE (event-only continuous corner detection + HASTE tracking with a sub-image tracking manager)
builds with the authors' unchanged Dockerfile and runs headless on the Event Camera Dataset
sequence `boxes_6dof`, the paper's own data. With the protocol of Table IV (first 25 s,
first 30 trackers, error against KLT tracks on the DAVIS frames computed with
`uzh-rpg/rpg_feature_tracking_analysis`) two runs gave an average error of 0.79 and 0.93 px and
a feature age of 0.84 and 0.83 s; the paper reports 0.79 px and 0.76 s. A supplementary run with
the lifespan selection function (Eq. 5) gave 1.67 px / 1.71 s against Table V's 1.70 px / 1.22 s.
The tracker kept up with 1x playback on 3 CPUs (median output lag 34 ms).

## Repository

- `my_events/` – node `ev_feature_detection`: SAE, time-slice Shi-Tomasi corners with PCA line
  rejection, publishes seeds on `/ev_feature_detection/seeds` (event topic fixed to `/dvs/events`).
- `haste_ros/` – node `haste_ros` (`src/haste_ros.cpp`): the RATE tracking manager around the
  bundled HASTE library (30x30 sub-images, removal threshold 0.1 at `haste_ros.cpp:109`, selection
  `best_tracker_func` = alignment_score (Eq. 4) / lifespan (Eq. 5) / hybrid (Eq. 6)). Publishes
  `[id, t, x, y, theta]` on `/haste_track`, `t` relative to the first event (`haste_ros.cpp:73-76`, 83, 120).
- `gen_seeds/`, `tracking_renderer/`; submodules `rpg_dvs_ros`, `catkin_simple`, `event_array_msgs`
  (empty in a plain clone; `.gitmodules` uses `git@github.com:` URLs).
- No evaluation code is included; the paper says the authors modified `rpg_feature_tracking_analysis`
  to evaluate tracks starting at different times. That modification is not published.

## Steps

1. Read the paper (authors' PDF, linked in the README; text extracted for reference).
   Target: Table IV, dataset "boxes_6dof (first 25 s)", RATE: average error 0.79 px, average
   lifespan 0.76 s, first 30 trackers, error vs KLT on frames via rpg_feature_tracking_analysis.
   Table III (RT-ratio) uses the "bicycles" sequence, which is not part of the public Event Camera
   Dataset download page; not attempted.
2. **Pass criterion, written before the first run:** boxes_6dof first 25 s, first 30 trackers,
   default Eq. (4): average error <= 1.58 px (2 x 0.79) and feature age in [0.38, 1.52] s
   (0.76 s halved / doubled). Unchanged afterwards.
3. Built the upstream `Dockerfile` unchanged (build log of 2625 lines, ending with
   the image being tagged). The image's ROS source
   `snapshots.ros.org/melodic/final` still answered (no 403 for this image), libcaer from GitLab
   master (3.3.17) and Ceres 2.1.0 compiled on Ubuntu 18.04 (single-threaded `make`, ~14 min,
   including the Ceres tests). The upstream image copies the repo but does not build it.
4. `docker/Dockerfile.demo` (FROM the upstream image via `BASE_IMAGE`): clones the three
   submodules at the commits recorded in the tree (https instead of `git@` URLs) and
   rpg_feature_tracking_analysis at af8496e, installs python-tqdm/tabulate/scipy/matplotlib,
   builds `dvs_msgs my_events haste_ros gen_seeds tracking_renderer` with
   `catkin build -p 1 -j 3` Release (22 s, "All 7 packages succeeded"), ends with `USER rate`.
   CMake warns that `FindEigen3.cmake` is missing for haste_ros; harmless, the bundled Eigen path
   is set explicitly.
5. Data: `boxes_6dof.bag` (1,824,397,508 bytes) from rpg.ifi.uzh.ch. A single connection gave
   ~0.3 MB/s, so it was fetched as 16 HTTP ranges in parallel and concatenated; sizes checked;
   `rosbag info` reads it (59.8 s, 1794 EventArray, 1298 images).
6. `docker/rate_headless.launch`: the two nodes of `haste_fd_timeslice_sae.launch` with the same
   parameters, without the renderer and image_view nodes. `docker/run_demo.sh`: roscore,
   launch, `rosbag record /haste_track /ev_feature_detection/seeds`,
   `rosbag play --clock -u 25 --topics /dvs/events` (1x), then
   `haste_bag_to_tracks.py` (adds the first event time back to `t`, measures lag between bag clock
   at receipt and event time) and `eval_tracks.py`.
7. `eval_tracks.py` uses big_pun from rpg_feature_tracking_analysis as is (TrackerInitializer,
   KLT Tracker 21x21 / 1 level, getTrackData, compareTracks) and replaces only
   `filter_first_tracks`, which keeps tracks starting at the very first timestamp, by a filter
   that keeps every track (still dropping tracks with < 3 samples, as the tool does). Average
   error and feature age follow `plot_num_features()` (`plotting/plot_tracks.py:192-223`,
   tracks cut where the error first exceeds 10 px). "First 30 trackers" = the 30 smallest tracker
   ids in the output; the tool drops the ones with fewer than 3 updates (4 or 6 of 30).
   The authors' evaluation outputs are not published, so the evaluator could not be validated on
   them.
8. Runs (all `--cpus=3`, `NVIDIA_VISIBLE_DEVICES=void`): run1 and run2 default (Eq. 4), run3
   `BEST_TRACKER=lifespan` (Eq. 5) for Table V.

## Result

| Run | Selection | Evaluated tracks | Error [px] | Feature age [s] | Raw lifespan [s] | Paper (error / lifespan) | Output lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| run1 | Eq. (4) alignment score | 26 of 30 | 0.79 | 0.84 | 0.84 | 0.79 px / 0.76 s (Table IV) | run 1, lines 23-25 |
| run2 | Eq. (4) alignment score | 24 of 30 | 0.93 | 0.83 | 0.83 | 0.79 px / 0.76 s (Table IV) | run 2, lines 23-25 |
| run3 | Eq. (5) lifespan | 26 of 30 | 1.67 | 1.71 | 1.78 | 1.70 px / 1.22 s (Table V) | run 3, lines 23-25 |

run1 output (excerpt):

```
[demo] bag playback finished, wall time 26.5 s
[demo] tracker log lines with state updates: 87000
[demo] tracking failures removed by Eq.(3): 16
[tracks] 86584 updates, 1897 trackers, span 24.88 s
[tracks] output lag behind bag clock: median 0.034 s, p95 0.046 s, max 0.166 s
[eval] evaluated tracks: 26 (of 30; tracks with < 3 updates dropped by the tool)
[eval] error samples: 472, average error 0.79 px (median 0.52)
[eval] average feature age (error threshold 10 px): 0.84 s
[demo] paper (Table IV, boxes_6dof first 25 s, RATE): error 0.79 px, lifespan 0.76 s
[demo] RESULT: PASS (error 0.790 px <= 1.58; age 0.836 s in [0.38, 1.52])
```

run2: `RESULT: PASS (error 0.928 px <= 1.58; age 0.829 s in [0.38, 1.52])`. run3 (Eq. 5) prints
FAIL against the Table IV thresholds, which do not apply to it; its numbers are compared with
Table V above (error matches, lifespan 1.4x longer). Real time: output lag median 33-35 ms and
max 0.17-0.18 s in all three runs (line 7 of each run's output), so the detector + tracker kept up with 1x
playback on 3 CPUs; the paper's RT-ratio (Table III, bicycles) was not measured.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mikihiroikura__RATE.git
cd mikihiroikura__RATE
docker build -t rate:latest .                         # upstream Dockerfile
docker build -f docker/Dockerfile.demo -t rate:demo .
curl -L -o <data>/boxes_6dof.bag https://rpg.ifi.uzh.ch/datasets/davis/boxes_6dof.bag   # 1.8 GB
docker run --rm --cpus=3 -v <data>:/data:ro rate:demo
# options: -e BEST_TRACKER=lifespan|hybrid, -e RATE=0.5 (playback), -e OUT_DIR=/out -v <out>:/out
```

## Limitations / notes

- The authors' modified evaluation code is not published; `docker/eval_tracks.py` changes only
  the first-tracks filter of rpg_feature_tracking_analysis. Whether the authors also changed the
  error/age computation (e.g. counting tracks with < 3 updates, or a different error threshold)
  is not known; the run1 error equals the paper's 0.79 px, which suggests a similar protocol.
- Run-to-run variation is real (0.79 vs 0.93 px; 1897 vs 1514 trackers created): the nodes are
  asynchronous and seed arrival order depends on timing.
- `/haste_track` is published with queue size 1; the recorder got 86584 of 87000 logged updates
  (99.5 %) in run1.
- `haste_ros` busy-spins (`while(ros::ok()) ros::spinOnce()`, `haste_ros.cpp:338`), so it uses a
  full core even when idle; CPU time cannot be used as processing time.
- Table III/II (RT-ratio on "bicycles") and the baselines (EKLT, Zhu'17, HASTE-100/20) were not run.
- Ubuntu 18.04 / ROS Melodic image relies on `snapshots.ros.org/melodic/final`, which still
  answered on 2026-12-21; libcaer is cloned from GitLab master (unpinned) by the upstream file.

## Reviewer note (2026-12-21)

Checked: the pass criterion (fixed before any run) and the outputs of run1 / run2: `RESULT: PASS` with error 0.790 / 0.928 px and age 0.836 / 0.829 s against Table IV's 0.79 px / 0.76 s; run3 (Eq. 5) prints 1.666 px / 1.712 s against Table V's 1.70 px / 1.22 s, and FAIL only because the demo applies the Table IV thresholds to it.

**Downgraded from success to partial** (review rules: own metric implementation; only some experiments run). The evaluation uses rpg_feature_tracking_analysis with the agent's own replacement of `filter_first_tracks`, standing in for the authors' unpublished modification, and could not be checked against any authors' output; "first 30 trackers" is the agent's reading. Only the boxes_6dof row of Table IV and one Table V setting were run: the real-time-ratio tables (bicycles sequence not public) and all baselines were not. In the Eq. 5 run the lifespan is about 1.4× the paper's.
