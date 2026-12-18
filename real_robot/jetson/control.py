"""Small robot-frame waypoint controller used by the physical-robot prototype."""

from __future__ import annotations

import math


def velocity_from_trajectory(
    trajectory,
    *,
    waypoint_index: int = 4,
    waypoint_spacing_m: float = 0.1,
    waypoint_dt_s: float = 1.0 / 3.0,
    max_linear_mps: float = 0.10,
    max_angular_rps: float = 0.25,
) -> tuple[float, float]:
    """Select one [forward, left, heading_x, heading_y] model waypoint.

    This is the same basic conversion used in simulation, deliberately kept
    separate so physical control limits can be tuned without changing Isaac.
    """
    if not trajectory or not 0 <= waypoint_index < len(trajectory):
        raise ValueError("Missing trajectory or invalid waypoint index")
    if waypoint_spacing_m <= 0 or waypoint_dt_s <= 0:
        raise ValueError("Waypoint spacing and time must be positive")
    if max_linear_mps <= 0 or max_angular_rps <= 0:
        raise ValueError("Velocity limits must be positive")
    chosen = trajectory[waypoint_index]
    if len(chosen) != 4 or not all(math.isfinite(float(v)) for v in chosen):
        raise ValueError("Expected a finite four-component waypoint")
    dx = float(chosen[0]) * waypoint_spacing_m
    dy = float(chosen[1]) * waypoint_spacing_m
    hx, hy = float(chosen[2]), float(chosen[3])

    if abs(dx) < 1e-8 and abs(dy) < 1e-8:
        linear = 0.0
        angular = math.atan2(hy, hx) / waypoint_dt_s
    elif abs(dx) < 1e-8:
        linear = 0.0
        angular = math.copysign(math.pi / (2.0 * waypoint_dt_s), dy)
    else:
        linear = dx / waypoint_dt_s
        angular = math.atan2(dy, dx) / waypoint_dt_s

    # A200 cannot strafe. The lateral waypoint steers its yaw rate.
    linear = max(0.0, min(linear, max_linear_mps))
    angular = max(-max_angular_rps, min(angular, max_angular_rps))
    return linear, angular
