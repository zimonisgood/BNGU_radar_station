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
