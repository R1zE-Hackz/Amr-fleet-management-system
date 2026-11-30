"""Dedicated return-to-depot path planner for Hospital AMR V31.

This module deliberately does NOT contain a fixed return route.  It asks the
same map-based A* planner used for dispatching to calculate a fresh path from
the AMR's current position to that AMR's own home/charging pad.

It can be used by the Webots controller or run directly as a small offline test:
    python return_planner.py AMR_1 2.45 -9.0
"""

from __future__ import annotations

import sys
from typing import Dict, List, Tuple

from navigation_planner import Point, path_length, plan_path, segment_is_free

HOME_POSES: Dict[str, Point] = {
    "AMR_1": (-8.2, 10.0),
    "AMR_2": (-6.9, 10.0),
    "AMR_3": (-5.6, 10.0),
}


def home_for(amr_name: str) -> Point:
    try:
        return HOME_POSES[amr_name]
    except KeyError as exc:
        raise ValueError(f"Unknown AMR name: {amr_name}") from exc


def plan_return_path(start: Point, amr_name: str) -> List[Point]:
    """Plan a fresh collision-free route from *start* to the AMR's home pad."""
    goal = home_for(amr_name)
    path = plan_path(start, goal)

    # Defensive validation: every returned segment must remain in free space.
    for a, b in zip(path, path[1:]):
        if not segment_is_free(a, b):
            raise RuntimeError(f"Unsafe return segment generated for {amr_name}: {a} -> {b}")
    return path


def verify_return_paths(destination_poses: List[Point] | None = None) -> List[str]:
    """Verify return planning from representative hospital destination poses."""
    if destination_poses is None:
        destination_poses = [
            (2.45, -9.0),  # ICU dock
            (2.45, 0.0),   # Ward dock
            (2.45, 9.0),   # Pathology dock
        ]

    lines: List[str] = []
    for amr_name in HOME_POSES:
        for start in destination_poses:
            path = plan_return_path(start, amr_name)
            lines.append(
                f"{amr_name} <- {start}: {len(path)} points, "
                f"{path_length(path):.2f} m, safe=True"
            )
    return lines


if __name__ == "__main__":
    if len(sys.argv) == 4:
        amr_name = sys.argv[1]
        start = (float(sys.argv[2]), float(sys.argv[3]))
        path = plan_return_path(start, amr_name)
        print(f"{amr_name} return plan: {start} -> {home_for(amr_name)}")
        print(f"points={len(path)} length={path_length(path):.2f} m")
        print([tuple(round(v, 2) for v in p) for p in path])
    else:
        print("V31 RETURN PLANNER TEST")
        for line in verify_return_paths():
            print(line)
        print("RETURN PLANNER CHECK PASSED")
