from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from radar_interfaces.msg import Cluster

from tracking.association import assign
from tracking.tracker_node import State, Track, TrackerNode, TrackerParams


def test_hungarian_leaves_forbidden_edges_unmatched():
    costs = [[0.01, 0.2], [0.2, np.inf], [np.nan, 2.0]]
    assert assign(costs, "hungarian", 1.0) == [(0, 1), (1, 0)]
    assert assign(costs, "greedy", 1.0) == [(0, 0)]


def test_disabled_roi_and_zero_coasting():
    params = TrackerParams(confirm_hits=1, max_coast_frames=0,
                           publish_stationary_targets=True, target_roi_enabled=False)
    track = Track(Cluster(), 1.0, params, track_id=1)
    node = SimpleNamespace(params=params, tracks=[track])
    assert TrackerNode.select_primary(node) is track
    track.miss(1.1, params)
    assert track.state == State.LOST
    assert TrackerNode.select_primary(node) is None


def test_height_jitter_and_short_dropout_do_not_imply_driving():
    params = TrackerParams(confirm_hits=1, max_coast_frames=3)
    cluster = Cluster()
    track = Track(cluster, 1.0, params, track_id=1)
    track.moved_before = True
    for i, z in enumerate([0.5, 0.1, 0.6, 0.3], 1):
        cluster.centroid.z = z
        track.predict(1 + i / 10, params)
        if i == 3:
            track.miss(1.3, params)
        else:
            track.update(cluster, 1 + i / 10, params)
            assert track.state == State.STATIONARY


def test_oscillation_inside_stationary_area_then_translation():
    params = TrackerParams(dynamic_enter_distance=0.35)
    cluster = Cluster()
    track = Track(cluster, 1.0, params, track_id=1)
    for i, x in enumerate([0.27, 0.24, -0.1, 0.0, 0.2, 0.4, 0.6, 0.8], 1):
        cluster.centroid.x = x
        stamp = 1.0 + i / 10.0
        track.predict(stamp, params)
        track.update(cluster, stamp, params)
        if 2 <= i <= 5:
            assert track.state == State.STATIONARY
    assert track.state == State.DYNAMIC


def test_node_local_ids_and_parameter_overrides():
    rclpy.init(args=[])
    try:
        for hits in (1, 3):
            node = TrackerNode(parameter_overrides=[Parameter("confirm_hits", value=hits)])
            try:
                node.associate([Cluster(), Cluster()], 1.0)
                assert [track.id for track in node.tracks] == [1, 2]
                expected = State.STATIONARY if hits == 1 else State.TENTATIVE
                assert all(track.state == expected for track in node.tracks)
                node.on_clock_jump(None)
                node.associate([Cluster()], 2.0)
                assert node.tracks[0].id == 3
            finally:
                node.destroy_node()
    finally:
        rclpy.shutdown()
