"""Peer proposals, independent geometric ballots and common-frame hypotheses."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.distance import cdist

from .registration import cross_match
from .se2 import compose, inverse, wrap


@dataclass(frozen=True)
class Candidate:
    pair: tuple
    measurement: np.ndarray
    alignment: np.ndarray
    score: float


def nominate(number, own_descriptors, remote_descriptors, neighbors):
    distances = cdist(own_descriptors, remote_descriptors)
    nearest = np.argsort(distances, axis=1, kind='stable')[:, :neighbors]
    pairs = {(i, int(j)) for i, matches in enumerate(nearest) for j in matches}
    return pairs if number == 0 else {(j, i) for i, j in pairs}


def geometric_ballot(peer, remote_frames, proposals):
    return {pair: cross_match(remote_frames[pair[1 - peer.number]], peer.points[pair[peer.number]])
            for pair in proposals}


def passes(match, cfg):
    return match.overlap >= cfg['minimum_overlap'] and match.rmse <= cfg['maximum_rmse_m']


def near(left, right, translation, yaw):
    return (np.linalg.norm(left[:2] - right[:2]) <= translation
            and abs(wrap(left[2] - right[2])) <= yaw)


def mean_pose(poses, weights):
    array = np.asarray(poses)
    xy = np.average(array[:, :2], axis=0, weights=weights)
    s, c = [np.average(fn(array[:, 2]), weights=weights) for fn in (np.sin, np.cos)]
    return np.r_[xy, np.arctan2(s, c)]


def hypothesis(pair, measurement, score, local_frames):
    i, j = pair
    pose_left, pose_right = local_frames[0][i], local_frames[1][j]
    alignment = compose(compose(pose_left, measurement), inverse(pose_right))
    return Candidate(pair, measurement, alignment, score)


def independent(candidates, local_frames, separation):
    chosen = []
    for candidate in sorted(candidates, key=lambda item: (-item.score, item.pair)):
        if all(all(np.linalg.norm(poses[old.pair[r], :2] - poses[candidate.pair[r], :2]) >= separation
                   for r, poses in enumerate(local_frames)) for old in chosen):
            chosen.append(candidate)
    return chosen


def minor_span(candidates, local_frames):
    if len(candidates) < 3:
        return 0.
    spreads = []
    for robot, poses in enumerate(local_frames):
        centers = poses[[item.pair[robot] for item in candidates], :2]
        singular = np.linalg.svd(centers - centers.mean(axis=0), compute_uv=False)
        spreads.append(singular[-1] / np.sqrt(len(centers)))
    return float(min(spreads))


def choose_loop_edges(ballots, local_frames, cfg, mode):
    first, second = ballots
    candidates = []
    for pair, forward in first.items():
        if not passes(forward, cfg):
            continue
        reverse = second[pair]
        if mode == 'single':
            candidates.append(hypothesis(pair, forward.pose, forward.score, local_frames))
        elif passes(reverse, cfg) and near(forward.pose, inverse(reverse.pose),
                                          cfg['reciprocal_translation_m'], cfg['reciprocal_yaw_rad']):
            measurement = mean_pose([forward.pose, inverse(reverse.pose)], [1., 1.])
            candidates.append(hypothesis(pair, measurement, (forward.score + reverse.score) / 2, local_frames))
    if mode == 'single':
        return sorted(candidates, key=lambda item: (-item.score, item.pair))[:1], len(candidates), 0.

    groups = []
    best_attempt_support = 0
    best_attempt_span = 0.
    for reference in candidates:
        similar = [item for item in candidates if near(item.alignment, reference.alignment,
                   cfg['agreement_translation_m'], cfg['agreement_yaw_rad'])]
        distinct = independent(similar, local_frames, cfg['keyframe_separation_m'])
        span = minor_span(distinct, local_frames)
        best_attempt_support = max(best_attempt_support, len(distinct))
        best_attempt_span = max(best_attempt_span, span)
        if len(distinct) >= cfg['minimum_support'] and span >= cfg['minimum_minor_span_m']:
            groups.append((distinct, span))
    if not groups:
        return [], best_attempt_support, best_attempt_span
    strongest, span = max(groups, key=lambda group: (len(group[0]), group[1], sum(item.score for item in group[0])))
    return strongest[:cfg['maximum_constraints']], len(strongest), span
