"""Reject detections of which only a small part has depth within range (numpy only)."""
import numpy as np


def reject_far_instances(labels, ids, in_range, object_labels, min_ratio):
    """Find detections with too few mask pixels in range.

    Pixels beyond valid_range_threshold are dropped before an object is placed. For a chair
    10 m away that leaves only the few pixels with a wrong, near depth, and the object is put
    there (2026-12-23 16:08: two chairs under a far tent became landmarks inside the field).
    So compare each mask's pixels in range with all its pixels, before the far ones are dropped.

    labels, ids, in_range: one value per image pixel. Returns (boolean array of the pixels of
    rejected detections, [(id, pixels in range, mask pixels, rejected), ...]).
    """
    rejected = np.zeros(labels.shape[0], dtype=bool)
    report = []
    if min_ratio <= 0:
        return rejected, report
    objects = np.isin(labels, object_labels) & (ids > 0)
    for k in np.unique(ids[objects]):
        mask = objects & (ids == k)
        total, near = int(mask.sum()), int((mask & in_range).sum())
        bad = near < min_ratio * total
        if bad:
            rejected |= mask
        report.append((int(k), near, total, bad))
    return rejected, report
