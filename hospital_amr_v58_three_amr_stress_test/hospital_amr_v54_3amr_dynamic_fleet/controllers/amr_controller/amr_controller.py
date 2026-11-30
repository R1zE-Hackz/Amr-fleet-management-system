from controller import Supervisor
import json
import math
import os
import sys
import time

from navigation_planner import (
    plan_path,
    path_length,
    segment_is_free,
    lookahead_target,
    safe_lookahead_target,
    point_is_free,
)
from return_planner import plan_return_path, home_for

# V35: destination-based dispatch + dedicated return-path planning with exact collision-segment checks.
# The AMR is told WHERE to go, not WHICH coordinates to follow.
# A* builds a collision-free path from the current pose to the destination;
# path simplification + look-ahead steering produce a clean continuous trajectory.
# Webots Supervisor pose control is intentionally retained from V28/V29.

robot = Supervisor()
DT = int(robot.getBasicTimeStep())
NAME = robot.getName()
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CMD_DIR = os.path.join(ROOT, 'runtime', 'commands')
STATE_DIR = os.path.join(ROOT, 'runtime', 'states')
TRAFFIC_DIR = os.path.join(ROOT, 'runtime', 'traffic')
TRAFFIC_LOCK = os.path.join(TRAFFIC_DIR, 'fleet.lock')
os.makedirs(CMD_DIR, exist_ok=True)
os.makedirs(STATE_DIR, exist_ok=True)
os.makedirs(TRAFFIC_DIR, exist_ok=True)

self_node = robot.getSelf()
translation_field = self_node.getField('translation')
rotation_field = self_node.getField('rotation')

gps = robot.getDevice('gps')
gps.enable(DT)
front = robot.getDevice('tof_front')
front.enable(DT)

HOME = {
    'AMR_1': (-8.2, 10.0),
    'AMR_2': (-6.9, 10.0),
    'AMR_3': (-5.6, 10.0),
}

# Destination dock centers as represented by the colored destination pads in the world.
DESTINATIONS = {
    'ICU_DOCK': (2.45, -9.0),
    'WARD_DOCK': (2.45, 0.0),
    'PATH_DOCK': (2.45, 9.0),
}


SPEED = 0.72
GOAL_TOL = 0.12
LOOKAHEAD = 0.85
MIN_LOOKAHEAD = 0.12
OBSTACLE_STOP = 0.22
TOF_DEBUG_INTERVAL = 0.5
FINAL_APPROACH_DISTANCE = 2.0
BATTERY_START = 100.0
BATTERY_LOW = 28.0
BATTERY_CRITICAL = 12.0
PAYLOAD_CAPACITY_KG = 10.0
BATTERY_BASE_PER_M = 0.50
CHARGE_RATE_PCT_PER_SEC = 1.0  # 1%/s demo charging rate
NAV_UPDATE_EVERY = 2
MAX_VISUAL_TURN_RATE = 4.5

# Dynamic AMR-vs-AMR collision avoidance. Static A* already handles walls and
# furniture; these live clearances handle other moving robots.
OTHER_AMRS = ('AMR_1', 'AMR_2', 'AMR_3')
# Conservative live-fleet separation. These are controller-center distances.
ROBOT_HARD_CLEARANCE = 0.95
ROBOT_PATH_CLEARANCE = 1.15
ROBOT_TRAFFIC_CLEARANCE = 1.15
YIELD_RETREAT_STEP = 0.28
YIELD_AFTER = 1.20
ROBOT_PRIORITY = {name: i for i, name in enumerate(OTHER_AMRS)}


def read_json(path, default=None):
    try:
        with open(path, 'r') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def session_id():
    d = read_json(os.path.join(CMD_DIR, 'session.json'))
    return d.get('id') if d and d.get('armed') else None


def command(sid):
    d = read_json(os.path.join(CMD_DIR, NAME + '.json'), {})
    return d if d.get('session') == sid else {'command': 'STANDBY'}


def write_state(current_state):
    x, y = pose()
    data = {
        'session': sid,
        'amr': NAME,
        'state': current_state,
        'mission_id': mission,
        'mission_type': mission_type,
        'origin': pickup_destination_name or 'DEPOT',
        'destination': destination_name,
        'delivery_destination': delivery_destination_name or destination_name,
        'x': round(x, 3),
        'y': round(y, 3),
        'home': list(home_for(NAME)),
        'battery_pct': round(battery_pct, 1),
        'payload_kg': round(payload_kg, 2),
        'payload_capacity_kg': payload_capacity_kg,
        'return_reason': return_reason,
        'load_factor': round(payload_kg / max(payload_capacity_kg, 0.1), 3),
        'timestamp': robot.getTime(),
    }
    path = os.path.join(STATE_DIR, NAME + '.json')
    tmp = path + '.tmp'
    try:
        with open(tmp, 'w') as f:
            json.dump(data, f, indent=2)
        last_exc = None
        for _ in range(4):
            try:
                os.replace(tmp, path)
                return
            except OSError as exc:
                last_exc = exc
        # If Windows briefly locks the destination while PLC reads it, fall back
        # to an in-place write rather than losing telemetry completely.
        with open(path, 'w') as f:
            json.dump(data, f, indent=2)
    except OSError as exc:
        print(NAME, 'STATE WRITE ERROR', exc, flush=True)


def pose():
    p = gps.getValues()
    return float(p[0]), float(p[1])


visual_heading = 0.0

def set_heading(dx, dy, smooth=True):
    # Visual front is +global Y. Smooth the rendered yaw so multiple AMRs do not
    # snap their orientation at every tiny lookahead update. Position control
    # remains deterministic; this only damps the visual/kinematic heading.
    global visual_heading
    if math.hypot(dx, dy) < 1e-9:
        return
    target = math.atan2(-dx, dy)
    if not smooth:
        visual_heading = target
    else:
        delta = (target - visual_heading + math.pi) % (2.0 * math.pi) - math.pi
        max_step = MAX_VISUAL_TURN_RATE * DT / 1000.0
        if abs(delta) > max_step:
            delta = math.copysign(max_step, delta)
        visual_heading += delta
    rotation_field.setSFRotation([0.0, 0.0, 1.0, visual_heading])


def set_xy(x, y):
    translation_field.setSFVec3f([float(x), float(y), 0.16])


def other_robot_pose(name):
    """Read another AMR's live Supervisor pose without using its controller state."""
    try:
        node = robot.getFromDef(name)
        if node is None:
            return None
        field = node.getField('translation')
        if field is None:
            return None
        v = field.getSFVec3f()
        return float(v[0]), float(v[1])
    except Exception:
        return None


def other_robot_state(name):
    """Read the controller state for another AMR from its telemetry JSON."""
    st = read_json(os.path.join(STATE_DIR, name + '.json'), {}) or {}
    return str(st.get('state', 'STANDBY')).upper()


def other_robot_is_parked(name, p):
    """A home-pad AMR that has not been dispatched is not a moving obstacle.

    The depot contains three adjacent parking pads. Treating every parked AMR as
    a right-of-way blocker can deadlock the first robot leaving the depot before
    the next robot is even active. Physical separation at the pads is still
    protected by the launch geometry and the static map.
    """
    st = other_robot_state(name)
    if st not in ('STANDBY', 'READY', 'CHARGING'):
        return False
    hp = home_for(name)
    return math.dist(p, hp) <= 0.40


def point_segment_distance(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    denom = vx * vx + vy * vy
    if denom <= 1e-12:
        return math.dist(p, a)
    t = ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / denom
    t = max(0.0, min(1.0, t))
    q = (a[0] + vx * t, a[1] + vy * t)
    return math.dist(p, q)


def _segment_segment_distance(a, b, c, d):
    """Minimum 2-D distance between two line segments."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_segment(p, q, r):
        return (min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9 and
                min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9)

    o1, o2 = orient(a, b, c), orient(a, b, d)
    o3, o4 = orient(c, d, a), orient(c, d, b)
    if ((o1 > 1e-9 and o2 < -1e-9) or (o1 < -1e-9 and o2 > 1e-9)) and \
       ((o3 > 1e-9 and o4 < -1e-9) or (o3 < -1e-9 and o4 > 1e-9)):
        return 0.0
    if abs(o1) <= 1e-9 and on_segment(a, c, b): return 0.0
    if abs(o2) <= 1e-9 and on_segment(a, d, b): return 0.0
    if abs(o3) <= 1e-9 and on_segment(c, a, d): return 0.0
    if abs(o4) <= 1e-9 and on_segment(c, b, d): return 0.0
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def dynamic_motion_allowed(a, b):
    """Collision guard with deterministic right-of-way and deadlock escape.

    A robot may leave an already-tight situation when its proposed step increases
    separation from the blocker. This is important because two AMRs can otherwise
    both see the other's hard-clearance bubble and freeze forever. Lower-priority
    AMRs yield at crossings; higher-priority AMRs may proceed only when their next
    center position remains outside the hard bubble.
    """
    my_priority = ROBOT_PRIORITY.get(NAME, 99)
    for other in OTHER_AMRS:
        if other == NAME:
            continue
        p = other_robot_pose(other)
        if p is None:
            continue
        if other_robot_is_parked(other, p):
            continue
        current_dist = math.dist(a, p)
        next_dist = math.dist(b, p)
        separating = next_dist > current_dist + 0.015

        # Never enter another AMR's hard bubble. If we are already too close,
        # allow a step that clearly moves away so the deadlock can unwind.
        if next_dist < ROBOT_HARD_CLEARANCE:
            if separating:
                continue
            return False, other, 'HARD_CLEARANCE'

        corridor_dist = point_segment_distance(p, a, b)
        if corridor_dist < ROBOT_PATH_CLEARANCE and current_dist < 2.20:
            other_priority = ROBOT_PRIORITY.get(other, 99)
            # Lower priority yields. Higher priority owns the crossing provided
            # the actual next center point is still safely separated.
            if my_priority > other_priority and not separating:
                return False, other, 'RIGHT_OF_WAY'
    return True, None, ''


def choose_destination(cmd):
    explicit = str(cmd.get('delivery_destination') or cmd.get('destination') or '').upper().strip()
    if explicit in DESTINATIONS or explicit == 'DEPOT':
        return explicit
    return 'ICU_DOCK'


def resolve_location(name):
    name = str(name or '').upper().strip()
    if name == 'DEPOT':
        return home_for(NAME)
    if name in DESTINATIONS:
        return DESTINATIONS[name]
    return None


def make_plan(start, goal):
    p = plan_path(start, goal)
    print(NAME, 'PLAN', tuple(round(v, 2) for v in start), '->', tuple(round(v, 2) for v in goal),
          'points=', len(p), 'length=', round(path_length(p), 2),
          'path=', [tuple(round(v, 2) for v in q) for q in p], flush=True)
    return p


sid = None
last_cmd = None
state = 'STANDBY'
mission = ''
mission_type = ''
pickup_destination_name = ''
delivery_destination_name = ''
interdept_stage = ''
destination_name = ''
destination = None
path = []
returning = False
battery_pct = BATTERY_START
payload_kg = 0.0
requested_payload_kg = 0.0
payload_capacity_kg = PAYLOAD_CAPACITY_KG
charge_requested = False
return_reason = ''
arrived_time = None
last_debug = -10.0
last_tof_debug = -10.0
last_progress_time = 0.0
last_progress_pose = None
cached_target = None
control_counter = 0
blocked_since = None
blocked_by = None
blocked_reason = ''

def traffic_retreat(blocker):
    """Back a yielding AMR away from a nearby blocker to break deadlock.

    The retreat is deliberately short and only executed when the current robot
    has lower fleet priority than the blocker. It is validated against the static
    map and live AMR separation before the translation is applied.
    """
    if blocker not in OTHER_AMRS:
        return False
    if ROBOT_PRIORITY.get(NAME, 99) <= ROBOT_PRIORITY.get(blocker, 99):
        return False
    bp = other_robot_pose(blocker)
    if bp is None:
        return False
    x, y = pose()
    vx, vy = x - bp[0], y - bp[1]
    n = math.hypot(vx, vy)
    if n < 1e-6:
        return False
    step = YIELD_RETREAT_STEP
    candidate = (x + vx / n * step, y + vy / n * step)
    if not point_is_free(candidate) or not segment_is_free((x, y), candidate):
        return False
    allowed, _, _ = dynamic_motion_allowed((x, y), candidate)
    if not allowed:
        return False
    set_heading(vx, vy)
    set_xy(*candidate)
    return True

print(NAME, 'READY - V54 3-AMR DESTINATION-BASED A* FLEET', flush=True)

while robot.step(DT) != -1:
    new_sid = session_id()
    if new_sid != sid:
        sid = new_sid
        last_cmd = None
        state = 'STANDBY'
        mission = ''
        mission_type = ''
        pickup_destination_name = ''
        delivery_destination_name = ''
        interdept_stage = ''
        destination_name = ''
        destination = None
        path = []
        returning = False
        arrived_time = None
        battery_pct = BATTERY_START
        payload_kg = 0.0
        requested_payload_kg = 0.0
        charge_requested = False
        return_reason = ''
        set_xy(*home_for(NAME))
        set_heading(0.0, 1.0)
        write_state('STANDBY')

    if not sid:
        continue

    c = command(sid)
    cmd = str(c.get('command', 'STANDBY')).upper()

    if cmd != last_cmd:
        if cmd == 'DISPATCH':
            mission = str(c.get('mission_id', ''))
            mission_type = str(c.get('mission_type', 'STANDARD_DELIVERY')).upper().strip()
            pickup_destination_name = str(c.get('pickup_destination', '')).upper().strip()
            delivery_destination_name = str(c.get('delivery_destination') or c.get('destination') or '').upper().strip()
            destination_name = choose_destination(c)
            final_destination = resolve_location(delivery_destination_name or destination_name)
            if final_destination is None:
                print(NAME, 'DISPATCH REJECTED invalid destination', delivery_destination_name, flush=True)
                state = 'STANDBY'
                last_cmd = cmd
                continue
            return_reason = ''
            try:
                requested_payload_kg = float(c.get('payload_kg', 4.0) or 0.0)
            except (TypeError, ValueError):
                requested_payload_kg = 0.0
            if requested_payload_kg > payload_capacity_kg:
                print(NAME, 'DISPATCH REJECTED payload exceeds capacity', requested_payload_kg, flush=True)
                state = 'STANDBY'
                last_cmd = cmd
                continue
            payload_kg = 0.0 if pickup_destination_name and pickup_destination_name != 'DEPOT' else requested_payload_kg
            if pickup_destination_name and pickup_destination_name != 'DEPOT':
                pickup_goal = resolve_location(pickup_destination_name)
                if pickup_goal is None:
                    print(NAME, 'DISPATCH REJECTED invalid pickup', pickup_destination_name, flush=True)
                    state = 'STANDBY'
                    last_cmd = cmd
                    continue
                destination_name = pickup_destination_name
                destination = pickup_goal
                interdept_stage = 'TO_PICKUP'
            else:
                destination_name = delivery_destination_name or destination_name
                destination = final_destination
                interdept_stage = ''
            x, y = pose()
            path = make_plan((x, y), destination)
            state = 'NAVIGATING'
            returning = False
            arrived_time = None
            last_progress_pose = None
            cached_target = None
            blocked_since = None
            blocked_by = None
            blocked_reason = ''
            last_progress_time = robot.getTime()
            write_state('NAVIGATING')
            print(NAME, 'DISPATCH', mission, 'FROM=', pickup_destination_name or 'DEPOT',
                  'TO=', delivery_destination_name or destination_name, flush=True)
        elif cmd == 'RETURN':
            return_reason = str(c.get('reason', 'MANUAL')).upper()
            destination_name = NAME + '_HOME'
            destination = home_for(NAME)
            x, y = pose()
            path = plan_return_path((x, y), NAME)
            print(NAME, 'RETURN PLAN', tuple(round(v, 2) for v in (x, y)), '->', destination,
                  'points=', len(path), 'length=', round(path_length(path), 2),
                  'path=', [tuple(round(v, 2) for v in q) for q in path], flush=True)
            state = 'RETURNING'
            returning = True
            payload_kg = 0.0
            arrived_time = None
            last_progress_pose = None
            cached_target = None
            blocked_since = None
            blocked_by = None
            blocked_reason = ''
            last_progress_time = robot.getTime()
            write_state('RETURNING')
        elif cmd == 'CHARGE':
            # Charging is simulated only when the AMR is back on its home pad.
            x, y = pose()
            if math.dist((x, y), home_for(NAME)) <= 0.25:
                state = 'CHARGING'
                path = []
                arrived_time = None
                returning = False
                charge_requested = True
                write_state('CHARGING')
                print(NAME, 'CHARGING battery=', round(battery_pct,1), flush=True)
            else:
                print(NAME, 'CHARGE REJECTED: not at home', flush=True)
        elif cmd == 'STOP':
            state = 'STANDBY'
            path = []
            arrived_time = None
            returning = False
            cached_target = None
            blocked_since = None
            blocked_by = None
            blocked_reason = ''
            write_state('STANDBY')
            print(NAME, 'STOPPED', flush=True)
        else:
            state = 'STANDBY'
            path = []
            arrived_time = None
            returning = False
            write_state('STANDBY')
        last_cmd = cmd

    if state == 'PICKUP_WAIT':
        # Simulated origin confirmation / cargo-door lock for a generic FROM->TO mission.
        write_state('PICKUP_WAIT')
        if robot.getTime() - arrived_time >= 2.0:
            payload_kg = max(requested_payload_kg, 1.0 if mission_type == 'ICU_TO_PATH_BLOOD' else requested_payload_kg)
            destination_name = delivery_destination_name or 'PATH_DOCK'
            destination = resolve_location(destination_name)
            if destination is None:
                print(NAME, 'PICKUP COMPLETE but final destination is invalid', destination_name, flush=True)
                state = 'FAULT'
                write_state('FAULT')
                continue
            x, y = pose()
            path = make_plan((x, y), destination)
            interdept_stage = 'TO_DELIVERY'
            state = 'NAVIGATING'
            last_progress_time = robot.getTime()
            last_progress_pose = None
            cached_target = None
            write_state('NAVIGATING')
            print(NAME, 'PICKUP CONFIRMED - CARGO LOADED ->', destination_name, flush=True)
        continue

    if state == 'DELIVERED':
        # Hold at the destination until the supervisory PLC explicitly issues RETURN.
        if robot.getTime() - last_debug > 0.5:
            write_state('DELIVERED')
            last_debug = robot.getTime()
        continue

    if state == 'LOW_BATTERY':
        # Supervisory PLC will issue RETURN. Keep the mission ID so the PLC can
        # requeue the unfinished job after this AMR reaches its home pad.
        write_state('LOW_BATTERY')
        continue

    if state == 'CHARGING':
        battery_pct = min(100.0, battery_pct + CHARGE_RATE_PCT_PER_SEC * DT / 1000.0)
        write_state('CHARGING')
        if battery_pct >= 99.5:
            battery_pct = 100.0
            state = 'READY'
            charge_requested = False
            write_state('READY')
            print(NAME, 'CHARGE COMPLETE -> READY', flush=True)
        continue

    if state not in ('NAVIGATING', 'RETURNING') or not path or destination is None:
        continue

    x, y = pose()
    goal_dist = math.dist((x, y), destination)

    if goal_dist <= GOAL_TOL:
        set_xy(*destination)
        if state == 'NAVIGATING':
            # A custom mission whose final destination is the depot is complete
            # when the AMR reaches its home pad; begin automatic charging.
            if destination_name == 'DEPOT':
                state = 'CHARGING'
                charge_requested = True
                interdept_stage = 'DELIVERED'
                write_state('CHARGING')
                print(NAME, 'DEPOT DESTINATION REACHED -> AUTO CHARGING', flush=True)
            elif interdept_stage == 'TO_PICKUP':
                interdept_stage = 'PICKUP_WAIT'
                state = 'PICKUP_WAIT'
                arrived_time = robot.getTime()
                write_state('PICKUP_WAIT')
                print(NAME, 'ORIGIN PICKUP ARRIVED', destination_name, 'mission=', mission, flush=True)
            else:
                state = 'DELIVERED'
                payload_kg = 0.0
                interdept_stage = 'DELIVERED'
                arrived_time = robot.getTime()
                write_state('DELIVERED')
                print(NAME, 'DESTINATION REACHED', destination_name, 'mission=', mission, flush=True)
        else:
            set_xy(*home_for(NAME))
            set_heading(0.0, 1.0)
            state = 'CHARGING'
            returning = False
            arrived_time = None
            path = []
            cached_target = None
            charge_requested = True
            write_state('CHARGING')
            print(NAME, 'HOME REACHED', home_for(NAME), '-> AUTO CHARGING battery=', round(battery_pct,1), flush=True)
        continue

    # Plan the next safe local target first. Recompute every second control tick
    # to reduce CPU churn and visual jitter when several AMRs are active.
    control_counter += 1
    if cached_target is None or control_counter % NAV_UPDATE_EVERY == 0:
        chosen = None
        target_mode = 'LOOKAHEAD'

        if goal_dist <= FINAL_APPROACH_DISTANCE and segment_is_free((x, y), destination):
            chosen = destination
            target_mode = 'FINAL_APPROACH'
        else:
            for factor in (1.0, 0.70, 0.45, 0.25, 0.12):
                candidate = safe_lookahead_target((x, y), path, max(MIN_LOOKAHEAD, LOOKAHEAD * factor))
                if segment_is_free((x, y), candidate):
                    chosen = candidate
                    break

            if chosen is None:
                try:
                    if state == 'NAVIGATING':
                        path = make_plan((x, y), destination)
                    else:
                        path = plan_return_path((x, y), NAME)
                    for factor in (0.70, 0.45, 0.25, 0.12):
                        candidate = safe_lookahead_target((x, y), path, max(MIN_LOOKAHEAD, LOOKAHEAD * factor))
                        if segment_is_free((x, y), candidate):
                            chosen = candidate
                            break
                except Exception as exc:
                    print(NAME, 'REPLAN FAILED', exc, 'pos=', (round(x,2), round(y,2)), flush=True)

        if chosen is None:
            print(NAME, 'NO SAFE LOCAL TARGET', 'state=', state,
                  'pos=', (round(x,2), round(y,2)), 'goal=', (round(destination[0],2), round(destination[1],2)), flush=True)
            cached_target = None
        else:
            cached_target = chosen
    else:
        chosen = cached_target
        target_mode = 'CACHED'

    if chosen is None:
        continue

    # Only override the planned path for a genuine unmapped obstacle. A wall that
    # is already accounted for by the map must not prevent traversal through a
    # valid doorway/corner.
    sensor = float(front.getValue())
    planned_segment_clear = segment_is_free((x, y), chosen)
    if 0.02 < sensor < OBSTACLE_STOP and not planned_segment_clear:
        if robot.getTime() - last_tof_debug > TOF_DEBUG_INTERVAL:
            print(NAME, 'TOF EMERGENCY STOP sensor=', round(sensor, 3),
                  'pos=', (round(x, 2), round(y, 2)),
                  'planned_target=', (round(chosen[0], 2), round(chosen[1], 2)), flush=True)
            last_tof_debug = robot.getTime()
        continue

    dx, dy = chosen[0] - x, chosen[1] - y
    d = math.hypot(dx, dy)
    if d < 1e-9:
        cached_target = None
        continue

    set_heading(dx, dy)
    step_dist = min(SPEED * DT / 1000.0, d)
    nx = x + dx / d * step_dist
    ny = y + dy / d * step_dist

    if not segment_is_free((x, y), (nx, ny)) or not point_is_free((nx, ny)):
        continue

    allowed, blocker, reason = dynamic_motion_allowed((x, y), (nx, ny))
    if not allowed:
        now_block = robot.getTime()
        if blocked_by != blocker:
            blocked_since = now_block
            blocked_by = blocker
            blocked_reason = reason
        elif blocked_since is None:
            blocked_since = now_block
        if blocker and now_block - blocked_since >= YIELD_AFTER:
            if traffic_retreat(blocker):
                print(NAME, 'YIELD RETREAT', 'blocker=', blocker,
                      'reason=', reason, 'pos=', (round(x,2), round(y,2)), flush=True)
                blocked_since = None
                blocked_by = None
                blocked_reason = ''
                cached_target = None
                try:
                    path = make_plan(pose(), destination) if state == 'NAVIGATING' else plan_return_path(pose(), NAME)
                except Exception:
                    pass
                continue
        if robot.getTime() - last_tof_debug > TOF_DEBUG_INTERVAL:
            print(NAME, 'DYNAMIC OBSTACLE WAIT', 'blocker=', blocker, 'reason=', reason,
                  'blocked_for=', round(now_block - (blocked_since or now_block), 2),
                  'pos=', (round(x, 2), round(y, 2)), flush=True)
            last_tof_debug = robot.getTime()
        continue


    blocked_since = None
    blocked_by = None
    blocked_reason = ''

    set_xy(nx, ny)
    if math.dist((nx, ny), chosen) < 0.08:
        cached_target = None

    # Distance/load-aware battery model. Heavier payloads consume slightly more.
    load_factor = 1.0 + 0.35 * (payload_kg / max(payload_capacity_kg, 0.1))
    battery_pct = max(0.0, battery_pct - (step_dist * BATTERY_BASE_PER_M * load_factor))

    # Universal fleet battery policy: any AMR can be recalled for charging.
    # The PLC keeps the unfinished mission queued and another available AMR takes it.
    if battery_pct <= BATTERY_LOW and state == 'NAVIGATING':
        state = 'LOW_BATTERY'
        path = []
        cached_target = None
        write_state('LOW_BATTERY')
        print(NAME, 'LOW BATTERY -> REQUEST RETURN', 'battery=', round(battery_pct,1),
              'mission=', mission, flush=True)
        continue

    # Progress watchdog: when the AMR has not moved meaningfully for one second,
    # rebuild the route from its live pose instead of waiting forever on a stale
    # path segment. This is still destination-based motion planning, not a fixed route.
    now = robot.getTime()
    current_pose = (nx, ny)
    if last_progress_pose is None:
        last_progress_pose = current_pose
        last_progress_time = now
    elif math.dist(current_pose, last_progress_pose) > 0.08:
        last_progress_pose = current_pose
        last_progress_time = now
    elif now - last_progress_time > 1.0:
        try:
            path = make_plan((nx, ny), destination)
            last_progress_pose = current_pose
            last_progress_time = now
            print(NAME, 'REPLAN AFTER STALL', state, 'from=', tuple(round(v, 2) for v in current_pose), flush=True)
        except Exception as exc:
            print(NAME, 'REPLAN FAILED', exc, flush=True)
        
    if now - last_debug > 0.5:
        write_state(state)

    if now - last_debug > 1.0:
        print(NAME, 'DRIVE', state,
              'pos=', (round(nx, 2), round(ny, 2)),
              'target=', (round(chosen[0], 2), round(chosen[1], 2)),
              'mode=', target_mode, 'goal_dist=', round(goal_dist, 2),
              'tof=', round(sensor, 3), flush=True)
        last_debug = robot.getTime()
