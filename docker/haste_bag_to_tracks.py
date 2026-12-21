#!/usr/bin/env python
"""Convert the recorded /haste_track topic of a RATE run into a feature-track file.

haste_ros publishes std_msgs/Float32MultiArray [id, t, x, y, theta] where t is relative
to the first event it received. This script adds back the timestamp of the first event of
the dataset bag, so the tracks share the clock of the frames used for the KLT ground truth,
and writes "id t x y" lines (the format of rpg_feature_tracking_analysis).
It also prints how far the tracker output lagged behind the played bag (receive time minus
event time), a proxy for real-time operation.
"""
from __future__ import print_function

import argparse

import numpy as np
import rosbag


def first_event_time(dataset_bag, topic):
    with rosbag.Bag(dataset_bag) as bag:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            if len(msg.events) > 0:
                return msg.events[0].ts.to_sec()
    raise RuntimeError("no events found on %s" % topic)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record", required=True, help="bag recorded during the run")
    parser.add_argument("--dataset", required=True, help="dataset bag that was played")
    parser.add_argument("--event_topic", default="/dvs/events")
    parser.add_argument("--out", required=True, help="output tracks.txt")
    args = parser.parse_args()

    t0 = first_event_time(args.dataset, args.event_topic)
    rows = []
    lags = []
    with rosbag.Bag(args.record) as bag:
        for _, msg, t_rec in bag.read_messages(topics=["/haste_track"]):
            tid, t, x, y = msg.data[0], msg.data[1], msg.data[2], msg.data[3]
            rows.append((int(round(tid)), t0 + float(t), float(x), float(y)))
            lags.append(t_rec.to_sec() - (t0 + float(t)))
    if not rows:
        raise RuntimeError("no /haste_track messages in %s" % args.record)
    data = np.array(rows, dtype=np.float64)
    data = data[np.argsort(data[:, 1], kind="mergesort")]
    np.savetxt(args.out, data, fmt=["%i", "%.9f", "%.4f", "%.4f"])
    lags = np.array(lags)
    print("[tracks] first event time %.6f" % t0)
    print("[tracks] %d updates, %d trackers, span %.2f s" % (
        len(data), len(np.unique(data[:, 0])), data[-1, 1] - data[0, 1]))
    print("[tracks] output lag behind bag clock: median %.3f s, p95 %.3f s, max %.3f s" % (
        np.median(lags), np.percentile(lags, 95), np.max(lags)))


if __name__ == "__main__":
    main()
