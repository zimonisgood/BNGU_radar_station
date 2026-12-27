"""RMUC 2027 V1.0.0, table 1-36, radar to player minimap."""
import math
import struct

OFFSETS = {1: 0, 3: 8, 4: 12, 7: 20}


def crc(data, initial, polynomial):
    """Reflected CRCs from the referee protocol appendix."""
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def encode_frame(positions, own_team, seq):
    """Pack validated team/robot keys and centimetre pairs. Reserved slots stay zero."""
    if own_team not in ("R", "B"):
        raise ValueError("own_team must be R or B")
    payload = bytearray(48)
    for team in ("R", "B"):
        for robot, offset in OFFSETS.items():
            xy = positions.get(f"{team}{robot}")
            if xy is not None:
                struct.pack_into("<HH", payload, offset + (24 if team == own_team else 0), *xy)
    header = struct.pack("<BHB", 0xA5, len(payload), seq)
    body = header + struct.pack("<BH", crc(header, 0xff, 0x8c), 0x0305) + payload
    return body + struct.pack("<H", crc(body, 0xffff, 0x8408))


def project_slots(slots, transform):
    """Rotate in the source plane, then translate into the 28 x 15 m field."""
    dx, dy, yaw_deg = transform
    yaw = math.radians(yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    positions, rejected = {}, {}
    for key, slot in slots.items():
        if int(key[1:]) not in OFFSETS:
            rejected[key] = "unsupported_id"
            continue
        x, y = slot["x_m"], slot["y_m"]
        u, v = dx + c * x - s * y, dy + s * x + c * y
        if not (-1e-9 <= u <= 28 + 1e-9 and -1e-9 <= v <= 15 + 1e-9):
            rejected[key] = "outside_field"
            continue
        xy = round(u * 100), round(v * 100)
        if xy == (0, 0):
            rejected[key] = "reserved_origin"
            continue
        positions[key] = xy
    return positions, rejected
