"""Regression checks for planar transform convention and two-peer loop acceptance."""

import numpy as np

from src.go2_exploration.lab_slam.consensus import choose_loop_edges
from src.go2_exploration.lab_slam.experiment import Link
from src.go2_exploration.lab_slam.records import read_settings
from src.go2_exploration.lab_slam.registration import Match
from src.go2_exploration.lab_slam.se2 import between, compose, inverse


def test_relative_pose_is_expressed_in_the_first_frame():
    first = np.array([2., 3., np.pi / 2])
    second = np.array([2., 4., 0.])
    delta = between(first, second)
    np.testing.assert_allclose(delta, [1, 0, -np.pi / 2], atol=1e-12)
    np.testing.assert_allclose(compose(first, delta), second, atol=1e-12)


def test_consensus_requires_two_geometric_checks_and_non_collinear_support():
    cfg = read_settings()['registration']
    relation = np.array([0., 0., .3])
    first = {(i, i): Match(np.zeros(3), .93, .04) for i in range(3)}
    second = dict(first)
    own = np.array([[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]])
    remote = compose(inverse(relation), own)
    chosen, _, _ = choose_loop_edges([first, second], [own, remote], cfg, 'vote')
    assert len(chosen) == 3
    bad = dict(second)
    bad[1, 1] = Match(np.zeros(3), .0, .20)
    assert choose_loop_edges([first, bad], [own, remote], cfg, 'vote')[0] == []
    own[2, :2] = [4., 0.]
    remote = compose(inverse(relation), own)
    assert choose_loop_edges([first, second], [own, remote], cfg, 'vote')[0] == []
    assert len(choose_loop_edges([first, second], [own, remote], cfg, 'single')[0]) == 1


def test_link_drops_payloads_until_recovery():
    link = Link((5, 8))
    assert link.exchange(5, 'frames', ('a', 'b'), (1, 1)) == [None, None]
    assert link.exchange(8, 'frames', ('a', 'b'), (1, 1)) == ['b', 'a']
    assert [row['delivered'] for row in link.log] == [False, False, True, True]
