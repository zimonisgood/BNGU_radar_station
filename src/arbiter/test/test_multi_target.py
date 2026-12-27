from radar_interfaces.msg import ResolvedTarget, ResolvedTargetArray, Track, TrackArray

from arbiter.multi_target import MultiTarget, stamp_ns


def observation():
    item = ResolvedTarget(team="B", robot_id=1, identity_valid=True, identity_confidence=0.8)
    item.target.header.frame_id = "field"
    item.target.header.stamp.sec = 10
    item.identity_stamp = item.target.header.stamp
    item.target.valid = True
    item.target.track_id = 5
    item.target.status = "DYNAMIC"
    item.target.source = "fused"
    return item


def test_invalid_pose_cannot_seed_radar_identity():
    arbiter = MultiTarget("field", 0.4, 0.4, 1.0)
    item = observation()
    header = item.target.header
    item.target.pose.covariance[0] = -1.0
    arbiter.push("fusion", ResolvedTargetArray(header=header, targets=[item]), stamp_ns(header))
    radar = Track(header=header, id=5, status="DYNAMIC")
    arbiter.push("radar", TrackArray(header=header, tracks=[radar]), stamp_ns(header))
    selected, = arbiter.select(header.stamp).targets
    assert selected.target.source == "lidar"
    assert not selected.identity_valid


def test_duplicate_identity_and_expiry():
    arbiter = MultiTarget("field", 0.4, 0.4, 1.0)
    first, second = observation(), observation()
    second.target.track_id = 6
    header = first.target.header
    message = ResolvedTargetArray(header=header, targets=[first, second])
    arbiter.push("fusion", message, stamp_ns(header))
    targets = arbiter.select(header.stamp).targets
    assert len(targets) == 2
    assert not any(t.identity_valid for t in targets)
    assert not arbiter.select(type(header.stamp)(sec=11)).targets


def test_identity_fallback_and_clock_reset():
    arbiter = MultiTarget("field", 0.4, 0.4, 1.0)
    item = observation()
    header = item.target.header
    arbiter.push("fusion", ResolvedTargetArray(header=header, targets=[item]), stamp_ns(header))
    track = Track(id=5, status="COASTING")
    track.header.frame_id = "field"
    track.header.stamp.sec = 10
    track.header.stamp.nanosec = 500_000_000
    radar = TrackArray(header=track.header, tracks=[track])
    arbiter.push("radar", radar, stamp_ns(track.header))
    selected, = arbiter.select(track.header.stamp).targets
    assert selected.identity_valid and selected.identity_age == 0.5
    assert selected.target.source == "lidar"
    arbiter.reset()
    arbiter.push("radar", radar, stamp_ns(track.header))
    selected, = arbiter.select(track.header.stamp).targets
    assert not selected.identity_valid


def test_new_scan_updates_position_without_refreshing_identity():
    arbiter = MultiTarget("field", 0.4, 1.0, 1.0)
    item = observation()
    header = item.target.header
    arbiter.push("fusion", ResolvedTargetArray(header=header, targets=[item]), stamp_ns(header))
    for ns, valid in [(300_000_000, True), (1_100_000_000, False)]:
        track = Track(id=5, status="DYNAMIC")
        track.header.frame_id = "field"
        track.header.stamp.sec = 10 + ns // 10**9
        track.header.stamp.nanosec = ns % 10**9
        track.pose.pose.position.x = ns * 1e-9
        arbiter.push("radar", TrackArray(header=track.header, tracks=[track]), stamp_ns(track.header))
        selected, = arbiter.select(track.header.stamp).targets
        assert selected.target.pose.pose.position.x == track.pose.pose.position.x
        assert selected.identity_valid == valid
        if valid:
            assert selected.identity_stamp == header.stamp
            assert selected.measurement_age == 0
