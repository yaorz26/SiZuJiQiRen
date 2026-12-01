"""Regression checks for the paired lab experiment."""

import numpy as np

from src.go2_exploration.lab_sim.model import Lab, LocalMap, read_protocol
from src.go2_exploration.lab_sim.simulate import Simulation


def test_rotated_local_source_projects_to_same_lab_cells():
    lab = Lab(read_protocol(), 'branches')
    mapping = LocalMap(lab, lab.frames[1])
    free = np.array([[3, 4], [5, 6], [3, 4]])
    hits = np.array([[7, 8], [5, 6], [-3, 11]])
    mapping.integrate(free, hits)
    projected = mapping.project()
    np.testing.assert_array_equal(mapping.frame.to_world(mapping.frame.to_local(free)), free)
    assert (projected[4, 3], projected[6, 5], projected[8, 7]) == (-1, 3, 3)
    assert np.count_nonzero(projected) == 3


def test_outage_drops_only_robot_two_updates_and_recovers():
    protocol = read_protocol()
    protocol['duration_ticks'] = 124
    normal = Simulation(protocol, 'branches', 'auction', 11)
    outage = Simulation(protocol, 'branches', 'auction', 11, outage=True)
    result = outage.run()
    normal.run()
    assert outage.timeseries[:50] == normal.timeseries[:50]
    assert len(outage.timeseries) == 125
    assert result['maps_missed'] == 15
    assert result['min_separation_m'] >= 2 * protocol['robot_radius_m'] + .06
    assert outage.timeseries[50]['robots_online'] == 1
    assert outage.timeseries[110]['robots_online'] == 2
    assert outage.timeseries[110]['maps_received'] - outage.timeseries[109]['maps_received'] == 2
    for robot in (1, 2):
        points = np.array([(r['x_m'], r['y_m']) for r in outage.trajectory if r['robot'] == robot])
        assert np.any(np.diff(points, axis=0))
