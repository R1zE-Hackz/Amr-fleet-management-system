"""Offline V30 planner verification. No Webots installation required."""
from navigation_planner import plan_path, path_length, segment_is_free

HOME = {
    'AMR_1A': (-8.2, 10.0), 'AMR_1B': (-8.2, 12.0),
    'AMR_2A': (-6.9, 10.0), 'AMR_2B': (-6.9, 12.0),
    'AMR_3A': (-5.6, 10.0), 'AMR_3B': (-5.6, 12.0),
}
DEST = {'ICU_DOCK': (2.45, -9.0), 'WARD_DOCK': (2.45, 0.0), 'PATH_DOCK': (2.45, 9.0)}

for name, start in HOME.items():
    for dest_name, goal in DEST.items():
        path = plan_path(start, goal)
        safe = all(segment_is_free(a, b) for a, b in zip(path, path[1:]))
        print(f'{name} -> {dest_name}: {len(path)} points, {path_length(path):.2f} m, safe={safe}')
        print('   ', [tuple(round(v, 2) for v in p) for p in path])
