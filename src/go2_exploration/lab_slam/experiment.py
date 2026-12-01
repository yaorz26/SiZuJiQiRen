"""Simulate point-to-point exchanges while each peer owns its pose graph."""

from dataclasses import dataclass, field

import numpy as np

from .consensus import choose_loop_edges, geometric_ballot, mean_pose, nominate, passes
from .graph import Peer
from .se2 import between, compose, inverse, wrap


@dataclass
class Link:
    interval: tuple | None
    log: list = field(default_factory=list)

    def online(self, tick):
        return self.interval is None or not (self.interval[0] <= tick < self.interval[1])

    def send(self, tick, sender, kind, payload, count):
        delivered = self.online(tick)
        self.log.append(dict(round=tick, sender=sender + 1, receiver=2 - sender,
                             kind=kind, items=int(count), delivered=delivered))
        return payload if delivered else None

    def exchange(self, tick, kind, payloads, counts):
        sent = [self.send(tick, i, kind, payload, counts[i]) for i, payload in enumerate(payloads)]
        return sent[::-1]


def collect(records, lidar, cfg, resolution):
    peers = [Peer(i, lidar.angles, lidar.maximum, resolution) for i in range(len(records))]
    prefix = []
    for tick in range(cfg['discovery_round']):
        low, high = tick * cfg['frames_per_round'], (tick + 1) * cfg['frames_per_round']
        for peer, stream in zip(peers, records, strict=True):
            peer.ingest(stream[low:high])
        prefix.append((tuple(len(peer.points) for peer in peers),
                       tuple(int(np.count_nonzero(peer.mapper.grid)) for peer in peers)))
    if prefix[-1][0] != tuple(map(len, records)):
        raise ValueError('The discovery round begins before all observations have been processed')
    return peers, [peer.finish_local() for peer in peers], prefix


def discover(peers, link, tick, cfg, cache):
    summaries = [peer.summary() for peer in peers]
    other_summaries = link.exchange(tick, 'descriptors', summaries, [len(d) for d, _ in summaries])
    nominations = [nominate(i, summaries[i][0], other_summaries[i][0], cfg['descriptor_neighbors'])
                   for i in range(2)]
    other_nominations = link.exchange(tick, 'candidate_ids', nominations, list(map(len, nominations)))
    candidates = [sorted(nominations[i] | other_nominations[i]) for i in range(2)]
    point_messages = [peer.keyframes({pair[i] for pair in candidates[i]}) for i, peer in enumerate(peers)]
    remote_points = link.exchange(tick, 'submap_points', point_messages,
                                  [sum(map(len, frames.values())) for frames in point_messages])
    if not cache:
        cache.extend(geometric_ballot(peer, remote_points[i], candidates[i]) for i, peer in enumerate(peers))
    incoming_ballots = link.exchange(tick, 'geometric_ballots', cache, list(map(len, cache)))
    local_frames = [[summaries[0][1], other_summaries[0][1]], [other_summaries[1][1], summaries[1][1]]]
    endpoints = [[cache[0], incoming_ballots[0]], [incoming_ballots[1], cache[1]]]
    return endpoints, local_frames


def peer_optimize(peers, chosen, link, start, rounds):
    edges = [[(*item.pair, item.measurement) for item in candidates] for candidates in chosen]
    states = [{}, {}]
    trace = []
    for offset in range(rounds + 1):
        tick = start + offset
        msgs = [peer.state_message(edges[i]) for i, peer in enumerate(peers)]
        incoming = link.exchange(tick, 'boundary_poses', msgs, list(map(len, msgs)))
        for i, received in enumerate(incoming):
            if received is not None:
                states[i] = received
            if offset < rounds and states[i]:
                peers[i].step(edges[i], states[i])
        residual = [between(peers[0].poses[i], peers[1].poses[j]) - measurement
                    for i, j, measurement in edges[0]]
        errors = np.array(residual)
        trace.append(dict(round=tick, step=offset, online=link.online(tick),
                          boundary_rmse_m=float(np.sqrt(np.mean(np.sum(errors[:, :2] ** 2, axis=1)))),
                          boundary_yaw_rmse_deg=float(np.rad2deg(np.sqrt(np.mean(wrap(errors[:, 2]) ** 2))))))
    return trace


def variant(peers, local, prefix, cfg, mode, cache):
    network = 'outage' if mode == 'outage' else 'nominal'
    link = Link(tuple(cfg['outage_rounds']) if mode == 'outage' else None)
    voting = 'single' if mode == 'single' else 'vote'
    link_history = []
    for peer, poses in zip(peers, local, strict=True):
        peer.poses = poses.copy()
    start = cfg['discovery_round']
    reconnect = max(start, link.interval[1] if link.interval else start)
    for tick in range(reconnect + 1):
        counts, known = prefix[min(tick, len(prefix) - 1)]
        fresh = counts if tick == 0 else tuple(current - previous for current, previous in
                zip(counts, prefix[min(tick - 1, len(prefix) - 1)][0], strict=True))
        link.exchange(tick, 'tracking_status', counts, (1, 1))
        if tick >= start and not link.online(tick):
            link.exchange(tick, 'discovery_request', (True, True), (1, 1))
        link_history.append(dict(round=tick, online=link.online(tick), robot_1_keyframes=counts[0],
                                 robot_2_keyframes=counts[1], robot_1_new=fresh[0], robot_2_new=fresh[1],
                                 robot_1_known_cells=known[0], robot_2_known_cells=known[1]))

    ballots, frames = discover(peers, link, reconnect, cfg['registration'], cache)
    choices = [choose_loop_edges(ballots[i], frames[i], cfg['registration'], voting) for i in range(2)]
    chosen = [choice[0] for choice in choices]
    votes = [tuple(item.pair for item in edges) for edges in chosen]
    received = link.exchange(reconnect, 'support_vote', votes, list(map(len, votes)))
    if votes != received:
        raise ValueError('The two peers chose different loop edges')
    trace = []
    initial = None
    if chosen[1]:
        initial = mean_pose([item.alignment for item in chosen[1]], [item.score for item in chosen[1]])
        peers[1].poses = compose(initial, peers[1].poses)
        trace = peer_optimize(peers, chosen, link, reconnect, cfg['optimization_rounds'])
    return dict(mode=mode, network=network, candidates=cache, chosen=chosen[0], support=choices[0][1],
                minor_span=choices[0][2], registration_round=reconnect,
                accepted_round=reconnect if chosen[0] else None, initialization=initial,
                estimates=[peer.poses.copy() for peer in peers], accepted_boundary=trace,
                messages=link.log, observation_trace=link_history)


def pose_errors(reference, estimate):
    offset = np.linalg.norm(estimate[:, :2] - reference[:, :2], axis=1)
    yaw = np.rad2deg(wrap(estimate[:, 2] - reference[:, 2]))
    return float(np.sqrt(np.mean(offset ** 2))), float(np.sqrt(np.mean(yaw ** 2)))


def candidate_truth(pair, predicted, truth):
    i, j = pair
    relative = between(truth[0][i], truth[1][j])
    residual = between(relative, predicted)
    position = float(np.linalg.norm(residual[:2]))
    yaw = float(abs(np.rad2deg(residual[2])))
    distance = float(np.linalg.norm(relative[:2]))
    return position, yaw, distance, position <= .30 and yaw <= 12. and distance <= 1.5


def match_rows(choice, truth, cfg):
    first, second = choice['candidates']
    accepted = {candidate.pair: candidate.measurement for candidate in choice['chosen']}
    rows = []
    for (i, j), left in first.items():
        pair = i, j
        right = second[pair]
        is_chosen = pair in accepted
        measurement = accepted[pair] if is_chosen else left.pose
        position, yaw, distance, correct = candidate_truth(pair, measurement, truth)
        disagreement = between(left.pose, inverse(right.pose))
        rows.append(dict(robot_1_frame=i, robot_2_frame=j, forward_overlap=left.overlap,
                         reverse_overlap=right.overlap, forward_rmse_m=left.rmse, reverse_rmse_m=right.rmse,
                         forward_score=left.score, forward_pass=passes(left, cfg), reverse_pass=passes(right, cfg),
                         inverse_disagreement_m=float(np.linalg.norm(disagreement[:2])),
                         inverse_disagreement_deg=float(abs(np.rad2deg(disagreement[2]))),
                         chosen=is_chosen, correct_under_truth=correct, ground_distance_m=distance,
                         translation_error_m=position, yaw_error_deg=yaw, rel_x_m=float(measurement[0]),
                         rel_y_m=float(measurement[1]), rel_yaw_rad=float(measurement[2])))
    return rows


def measure(choice, truth, odometry, local, cfg):
    nominal_ref = [between(truth[0][0], track) for track in truth]
    comparisons = [between(track[0], track) for track in truth]
    odom_err = [pose_errors(ref, path)[0] for ref, path in zip(comparisons, odometry)]
    local_err = [pose_errors(ref, path)[0] for ref, path in zip(comparisons, local)]
    matches = match_rows(choice, truth, cfg['registration'])
    accepted = [match for match in matches if match['chosen']]
    correct = sum(match['correct_under_truth'] for match in accepted)
    anchor_errors = None
    optimized = [None, None]
    optimized_yaw = [None, None]
    if accepted:
        error = between(nominal_ref[1][0], choice['estimates'][1][0])
        anchor_errors = float(np.linalg.norm(error[:2])), float(abs(np.rad2deg(error[2])))
        for i in range(2):
            optimized[i], optimized_yaw[i] = pose_errors(nominal_ref[i], choice['estimates'][i])
    missed = [message for message in choice['messages'] if not message['delivered']]
    local_frames_during_outage = [sum(row[f'robot_{i}_new'] for row in choice['observation_trace']
                                     if not row['online']) for i in (1, 2)]
    last_boundary = choice['accepted_boundary'][-1] if choice['accepted_boundary'] else None
    metrics = dict(mode=choice['mode'], network=choice['network'],
                   candidate_pairs=len(matches), accepted_edges=len(accepted), correct_edges=correct,
                   false_edges=len(accepted) - correct, supporting_pairs=choice['support'],
                   minor_span_m=choice['minor_span'], accepted_round=choice['accepted_round'],
                   withheld_packets=len(missed), robot_1_frames_during_outage=local_frames_during_outage[0],
                   robot_2_frames_during_outage=local_frames_during_outage[1],
                   r1_odom_ate_m=odom_err[0], r2_odom_ate_m=odom_err[1], r1_local_ate_m=local_err[0],
                   r2_local_ate_m=local_err[1], r1_final_ate_m=optimized[0], r2_final_ate_m=optimized[1],
                   r1_final_yaw_rmse_deg=optimized_yaw[0], r2_final_yaw_rmse_deg=optimized_yaw[1],
                   r2_first_pose_error_m=anchor_errors[0] if anchor_errors else None,
                   r2_first_pose_error_deg=anchor_errors[1] if anchor_errors else None,
                   final_boundary_rmse_m=last_boundary['boundary_rmse_m'] if last_boundary else None)
    return metrics, matches
