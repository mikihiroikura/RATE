#!/usr/bin/env python
"""KLT-on-frames evaluation of RATE feature tracks (paper Sec. IV-C, Table IV).

Uses uzh-rpg/rpg_feature_tracking_analysis (big_pun) unchanged, except that its
"first tracks only" filter is replaced so that tracks initialised at different times are
evaluated too (the paper states that the authors modified the tool for this; their
modification is not published). The first N trackers (smallest tracker ids) are evaluated.
For each track, KLT (21x21 window, 1 pyramid level, the tool's defaults) is started on the
first frame at or after the track start and the error is the distance between the
interpolated track and the KLT track at every frame. Average error and feature age follow
plot_num_features() of the tool (tracks cut where the error first exceeds the threshold).
"""
from __future__ import print_function

import argparse
import os
import sys
import tempfile

import numpy as np
import yaml


def keep_all_tracks(tracks, filter_too_short=False):
    """Replacement for big_pun.tracker_utils.filter_first_tracks: keep every track id."""
    ids = np.unique(tracks[:, 0]).astype(int)
    if filter_too_short:
        counts = np.array([np.sum(tracks[:, 0] == i) for i in ids])
        short = ids[counts < 3]
        tracks = tracks[~np.isin(tracks[:, 0], short)]
        ids = ids[counts >= 3]
    return ids, tracks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tracks", required=True)
    parser.add_argument("--bag", required=True, help="dataset bag with /dvs/image_raw")
    parser.add_argument("--image_topic", default="/dvs/image_raw")
    parser.add_argument("--first", type=int, default=30)
    parser.add_argument("--error_threshold", type=float, default=10.0)
    parser.add_argument("--analysis_dir", default=os.environ.get("RPG_FTA_DIR", ""))
    parser.add_argument("--out_dir", default="")
    args = parser.parse_args()

    sys.path.insert(0, args.analysis_dir)
    import big_pun.tracker_utils as tu
    import big_pun.tracker_init as ti
    from big_pun.tracker import Tracker

    tu.filter_first_tracks = keep_all_tracks
    ti.filter_first_tracks = keep_all_tracks

    out_dir = args.out_dir or tempfile.mkdtemp(prefix="rate_eval_")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    all_tracks = np.genfromtxt(args.tracks)
    ids = np.unique(all_tracks[:, 0]).astype(int)[:args.first]
    sel = all_tracks[np.isin(all_tracks[:, 0], ids)]
    sel_file = os.path.join(out_dir, "tracks.txt")
    np.savetxt(sel_file, sel, fmt=["%i", "%.9f", "%.4f", "%.4f"])
    print("[eval] first %d tracker ids: %s..%s, %d updates" % (len(ids), ids[0], ids[-1], len(sel)))

    dataset_yaml = os.path.join(out_dir, "dataset.yaml")
    with open(dataset_yaml, "w") as f:
        yaml.safe_dump({"type": "bag", "name": os.path.basename(args.bag),
                        "image_topic": args.image_topic}, f)

    init = ti.TrackerInitializer(os.path.dirname(os.path.abspath(args.bag)), dataset_yaml,
                                 config={"tracks_csv": sel_file, "type": "tracks"})
    tracker = Tracker({"type": "KLT", "window_size": 21, "num_pyramidal_layers": 1})
    gt = tracker.track(init.tracks_obj, init.tracker_params)
    gt_file = sel_file + ".gt.txt"
    np.savetxt(gt_file, gt, fmt=["%i", "%.8f", "%.4f", "%.4f"])

    est = tu.getTrackData(sel_file, filter_too_short=True)
    gtd = tu.getTrackData(gt_file)
    errors = tu.compareTracks(est, gtd)
    np.savetxt(sel_file + ".errors.txt", errors, fmt=["%i", "%.8f", "%.4f", "%.4f"])

    # same computation as plotting/plot_tracks.py: plot_num_features()
    err_stack, ages, raw_life = [], [], []
    for i in sorted(est.keys()):
        track = est[i]
        err = errors[errors[:, 0] == i, 1:]
        raw_life.append(track[-1, 0] - track[0, 0])
        if len(err) == 0:
            continue
        eu = np.hypot(err[:, 1], err[:, 2])
        bad = np.where(eu > args.error_threshold)[0]
        if len(bad) != 0:
            err = err[:bad[0]]
            eu = eu[:bad[0]]
            if len(err) == 0:
                ages.append(0.0)
                continue
            track = track[track[:, 0] <= err[-1, 0]]
        ages.append(track[-1, 0] - track[0, 0] if len(track) else 0.0)
        err_stack.append(eu)
    eu_all = np.concatenate(err_stack)
    avg_err = float(np.mean(eu_all))
    avg_age = float(np.mean(ages))
    print("[eval] evaluated tracks: %d (of %d; tracks with < 3 updates dropped by the tool)" % (len(est), len(ids)))
    print("[eval] error samples: %d, average error %.2f px (median %.2f)" % (len(eu_all), avg_err, np.median(eu_all)))
    print("[eval] average feature age (error threshold %.0f px): %.2f s" % (args.error_threshold, avg_age))
    print("[eval] average raw lifespan (first to last update): %.2f s" % np.mean(raw_life))
    print("[eval] outputs in %s" % out_dir)
    print("METRICS error_px=%.3f age_s=%.3f lifespan_s=%.3f n=%d" % (avg_err, avg_age, np.mean(raw_life), len(est)))


if __name__ == "__main__":
    main()
