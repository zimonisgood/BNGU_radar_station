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


def invalid_reason(msg, min_confidence):
    pose = msg.pose.pose
    twist = msg.twist.twist
    vectors = (pose.position, twist.linear, twist.angular)
    values = [value for vec in vectors for value in (vec.x, vec.y, vec.z)]
    values += [pose.orientation.x, pose.orientation.y, pose.orientation.z,
               pose.orientation.w, msg.confidence]
    for covariance in (msg.pose.covariance, msg.twist.covariance):
        if any(covariance[index] < 0 for index in (0, 7, 14, 21, 28, 35)):
            return "invalid_covariance"
        values.extend(covariance)
    if not all(math.isfinite(value) for value in values):
        return "non_finite"
    if not min_confidence <= msg.confidence <= 1.0:
        return "confidence"
    return None


class MultiTarget:
    def __init__(self, frame, radar_age, fusion_age, identity_age, min_confidence=0.0, future=0.0):
        self.min_confidence = min_confidence
        self.future = future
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
        limit = self.fusion_age if source == "fusion" else self.radar_age
        if (message.header.frame_id != self.frame or stamp_ns(message.header) <= 0
                or not -self.future <= self.age(now, message.header) <= limit):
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
            if key is None or not self.usable_target(item.target, now, self.fusion_age):
                continue
            if keys[key] != 1 or duplicate_tracks[track] != 1:
                for other, known in list(self.identities.items()):
                    if identity_key(known) == key or other == track:
                        del self.identities[other]
                continue
            if (stamp_ns(item.identity_stamp) <= 0 or
                    not -self.future <= self.age(now, item.identity_stamp) <= self.identity_age):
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
        return (item.valid and item.track_id > 0 and item.header.frame_id == self.frame
                and item.status in ("STATIONARY", "DYNAMIC", "COASTING")
                and stamp_ns(item.header) > 0 and -self.future <= self.age(now, item.header) <= limit
                and invalid_reason(item, self.min_confidence) is None)

    def select(self, time):
        now = stamp_ns(time)
        self.identities = {
            key: value for key, value in self.identities.items()
            if -self.future <= self.age(now, value.identity_stamp) <= self.identity_age
        }
        output = ResolvedTargetArray()
        output.header.frame_id = self.frame
        output.header.stamp = time
        selected = {}
        if self.fusion and -self.future <= self.age(now, self.fusion.header) <= self.fusion_age:
            counts = Counter(item.target.track_id for item in self.fusion.targets)
            selected.update((item.target.track_id, deepcopy(item)) for item in self.fusion.targets
                            if counts[item.target.track_id] == 1
                            and self.usable_target(item.target, now, self.fusion_age))
        if self.radar and -self.future <= self.age(now, self.radar.header) <= self.radar_age:
            counts = Counter(item.id for item in self.radar.tracks)
            for track in self.radar.tracks:
                if counts[track.id] != 1:
                    continue
                # A camera match establishes identity at exposure time. Do not
                # freeze the position while newer scans of that track arrive.
                fused = selected.get(track.id)
                if fused and stamp_ns(track.header) <= stamp_ns(fused.target.header):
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
                item.identity_age = max(0.0, self.age(now, known.identity_stamp))
            else:
                clear_identity(item)
            item.measurement_age = max(0.0, self.age(now, item.target.header))
            output.targets.append(item)
        return output
