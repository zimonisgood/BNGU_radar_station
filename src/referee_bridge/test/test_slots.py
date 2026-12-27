from radar_interfaces.msg import ResolvedTarget, ResolvedTargetArray

from referee_bridge.node import validate_slots


def test_one_track_cannot_fill_two_slots():
    msg = ResolvedTargetArray()
    msg.header.frame_id = "field"
    msg.header.stamp.sec = 1
    for robot in (1, 2):
        item = ResolvedTarget(team="B", robot_id=robot, identity_valid=True)
        item.target.track_id = 4
        item.target.valid = True
        item.target.header = msg.header
        item.identity_stamp = msg.header.stamp
        msg.targets.append(item)
    assert validate_slots(msg, 10**9, "field", 0.6, None) == ({}, {"duplicate_track": 2})
    msg.targets.pop()
    slots, rejected = validate_slots(msg, 10**9, "field", 0.6, None)
    assert list(slots) == ["B1"] and not rejected


def test_identity_and_position_have_separate_expiry():
    msg = ResolvedTargetArray()
    msg.header.frame_id = "field"
    msg.header.stamp.sec = 10
    item = ResolvedTarget(team="R", robot_id=3, identity_valid=True)
    item.target.valid = True
    item.target.track_id = 1
    item.target.header.frame_id = "field"
    item.target.header.stamp.sec = 10
    item.identity_stamp.sec = 9
    item.identity_stamp.nanosec = 200_000_000
    msg.targets.append(item)

    def accepted():
        return "R3" in validate_slots(msg, 10**10, "field", 0.6, None, 1.0)[0]

    assert accepted()
    item.target.header.stamp.sec = 9
    assert not accepted()
    item.target.header.stamp.sec = 10
    item.identity_stamp.sec = 8
    assert not accepted()
