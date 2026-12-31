"""The three scenarios of the control project: geometry only, no controller.

Distances in metres, angles in radians, time in seconds, in the world frame.
Robot footprint (simulated ROSbot 2R, skid-steer): 0.197 long, 0.228 wide over the wheels.
"""
import math

ROBOT_LENGTH, ROBOT_WIDTH = 0.197, 0.228

# 1. Delivery lap. Difficulty: target speed. Start at (0, 0, 0), drive the corners in order,
# and return to the first one.
LAP_CORNERS = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]

# 2. Docking. Difficulty: bay width. Start at DOCK_START, end at (0, 0, 0) inside the bay.
DOCK_START = (-0.575, -0.9, math.pi / 2)


def dock_walls(width, aisle=0.65, t=0.05):
    """Walls as (x_min, x_max, y_min, y_max). The bay opens towards -x on an aisle."""
    h = width / 2
    return [(0.20, 0.20 + t, -h - t, h + t),
            (-0.25, 0.20, h, h + t), (-0.25, 0.20, -h - t, -h),
            (-0.25, -0.25 + t, h + t, 1.5), (-0.25, -0.25 + t, -1.5, -h - t),
            (-0.25 - aisle - t, -0.25 - aisle, -1.5, 1.5)]


# Practice room (worlds/room.sdf): the lap starts at (0, 0, 0) and a bay of 0.45 m has its centre here.
ROOM_BAY = (4.3, 1.25, 0.0)


# 3. Follow the leader. Difficulty: room at the corner. Start at (0, 0, 0), keep FOLLOW_GAP.
FOLLOW_GAP, FOLLOW_GAP_MIN = 0.6, 0.25
LEADER_SPEED, LEADER_STOP = 0.4, 10.0
_STRAIGHT, _RADIUS = 1.6, 0.25


def leader_position(t):
    """Virtual leader: 1.6 m straight, a left turn of 0.25 m radius, an instant stop at 10 s.
    It starts with an acceleration of 1 m/s^2."""
    ramp, t = LEADER_SPEED / 1.0, min(max(t, 0.0), LEADER_STOP)
    s = 0.5 * t * t if t < ramp else LEADER_SPEED * (t - ramp / 2)
    x0 = FOLLOW_GAP + _STRAIGHT
    if s < _STRAIGHT:
        return FOLLOW_GAP + s, 0.0
    a = (s - _STRAIGHT) / _RADIUS
    if a < math.pi / 2:
        return x0 + _RADIUS * math.sin(a), _RADIUS * (1 - math.cos(a))
    return x0 + _RADIUS, _RADIUS + s - _STRAIGHT - _RADIUS * math.pi / 2


def keep_out_zone(room):
    """Zone taped on the floor, (x_min, x_max, y_min, y_max). The leader's centre passes it
    at distance `room`."""
    return 0.0, FOLLOW_GAP + _STRAIGHT + _RADIUS - room, room, 4.0
