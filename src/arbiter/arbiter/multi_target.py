"""Field-frame target aggregation for the existing arbiter."""

from collections import Counter
from copy import deepcopy
import math

from radar_interfaces.msg import ResolvedTarget, ResolvedTargetArray, TargetPosition


def stamp_ns(header_or_stamp):
    stamp = getattr(header_or_stamp, "stamp", header_or_stamp)
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def identity_key(item):
    if (item.identity_valid and item.team in ("B", "R") and 1 <= item.robot_id <= 7
            and math.isfinite(item.identity_confidence) and 0 <= item.identity_confidence <= 1):
        return item.team, item.robot_id
    return None


def clear_identity(item):
    item.identity_valid = False
    item.team = ""
    item.robot_id = 0
    item.identity_confidence = 0.0
    item.identity_stamp.sec = 0
    item.identity_stamp.nanosec = 0
    item.identity_age = -1.0


class MultiTarget:
    def __init__(self, frame, radar_age, fusion_age, identity_age):
        self.frame = frame
        self.radar_age = radar_age
        self.fusion_age = fusion_age
        self.identity_age = identity_age
        if not all(math.isfinite(x) and x > 0 for x in (radar_age, fusion_age, identity_age)):
            raise ValueError("Multi-target timeouts must be finite and positive")
        self.reset()

    def reset(self):
        self.radar = None
        self.fusion = None
        self.identities = {}

    @staticmethod
    def age(now, stamp):
        return (now - stamp_ns(stamp)) * 1e-9

    def push(self, source, message, now):
        if message.header.frame_id != self.frame or not 0 <= self.age(now, message.header) <= 2.0:
            return
        previous = getattr(self, source)
        if previous is not None and stamp_ns(message.header) <= stamp_ns(previous.header):
            return
        setattr(self, source, message)
        if source == "fusion":
            self.note_identities(message, now)

    def note_identities(self, message, now):
        keys = Counter(identity_key(item) for item in message.targets if item.target.valid)
        duplicate_tracks = Counter(item.target.track_id for item in message.targets)
        for item in message.targets:
            key = identity_key(item)
            track = item.target.track_id
            if not item.target.valid or not track or key is None:
                continue
            if keys[key] != 1 or duplicate_tracks[track] != 1:
                for other, known in list(self.identities.items()):
                    if identity_key(known) == key or other == track:
                        del self.identities[other]
                continue
            if not 0 <= self.age(now, item.identity_stamp) <= self.identity_age:
                continue
            conflicts = [
                other for other, known in self.identities.items()
                if (other == track) != (identity_key(known) == key)
                and self.age(now, known.identity_stamp) <= self.identity_age
            ]
            if conflicts:
                for other in conflicts:
                    self.identities.pop(other)
                continue
            self.identities[track] = item

    def usable_target(self, item, now, limit):
        position = item.pose.pose.position
        return (item.valid and item.track_id > 0 and item.header.frame_id == self.frame
                and item.status in ("STATIONARY", "DYNAMIC", "COASTING")
                and 0 <= self.age(now, item.header) <= limit
                and all(math.isfinite(v) for v in (
                    position.x, position.y, position.z, item.confidence)))

    def select(self, time):
        now = stamp_ns(time)
        self.identities = {
            key: value for key, value in self.identities.items()
            if 0 <= self.age(now, value.identity_stamp) <= self.identity_age
        }
        output = ResolvedTargetArray()
        output.header.frame_id = self.frame
        output.header.stamp = time
        selected = {}
        if self.fusion and 0 <= self.age(now, self.fusion.header) <= self.fusion_age:
            counts = Counter(item.target.track_id for item in self.fusion.targets)
            selected.update((item.target.track_id, deepcopy(item)) for item in self.fusion.targets
                            if counts[item.target.track_id] == 1
                            and self.usable_target(item.target, now, self.fusion_age))
        if self.radar and 0 <= self.age(now, self.radar.header) <= self.radar_age:
            counts = Counter(item.id for item in self.radar.tracks)
            for track in self.radar.tracks:
                if track.id in selected or counts[track.id] != 1:
                    continue
                target = TargetPosition(
                    header=track.header, track_id=track.id, pose=track.pose, twist=track.twist,
                    confidence=track.confidence, valid=True, status=track.status, source="lidar")
                if self.usable_target(target, now, self.radar_age):
                    selected[track.id] = ResolvedTarget(target=target)
        for track, item in sorted(selected.items()):
            known = self.identities.get(track)
            if known is not None and (item.target.source == "lidar"
                                     or identity_key(item) == identity_key(known)):
                item.identity_valid = True
                item.team = known.team
                item.robot_id = known.robot_id
                item.identity_confidence = known.identity_confidence
                item.identity_stamp = known.identity_stamp
                item.identity_age = self.age(now, known.identity_stamp)
            else:
                clear_identity(item)
            item.measurement_age = self.age(now, item.target.header)
            output.targets.append(item)
        return output
