import navigation_planner as nav
from navigation_planner import safe_lookahead_target, segment_is_free, plan_path, path_length
from return_planner import plan_return_path


def choose_local_target(position, path, goal):
    x, y = position
    goal_dist = ((x-goal[0])**2 + (y-goal[1])**2) ** 0.5
    if goal_dist <= 2.0 and segment_is_free(position, goal):
        return goal, "FINAL_APPROACH"
    for factor in (1.0, 0.70, 0.45, 0.25, 0.12):
        c = safe_lookahead_target(position, path, max(0.12, 0.75*factor))
        if segment_is_free(position, c):
            return c, "LOOKAHEAD"
    raise RuntimeError("no safe target")


if __name__ == "__main__":
    stuck=(1.19,-8.04)
    goal=(2.45,-9.0)
    assert not nav.segment_is_free(stuck, goal), "Long direct segment incorrectly classified as free"
    print("LONG_SEGMENT_ALIAS_REGRESSION PASS: direct stuck->goal correctly blocked")
    p=plan_path(stuck, goal)
    target, mode=choose_local_target(stuck, p, goal)
    assert mode == "LOOKAHEAD"
    assert segment_is_free(stuck, target), (stuck,target)
    print("DOORWAY REGRESSION PASS:", "stuck=", stuck, "target=", tuple(round(v,3) for v in target), "mode=", mode)
    print("Planner path:", p)
    rp=plan_return_path(goal, "AMR_1")
    assert rp[-1] == (-8.2,10.0)
    assert all(segment_is_free(a,b) for a,b in zip(rp,rp[1:]))
    print("RETURN REGRESSION PASS:", rp, "length=", round(path_length(rp),3))

    # Check all destination/home pairs.
    homes={
        "AMR_1":(-8.2,10.0),
        "AMR_2":(-6.9,10.0),
        "AMR_3":(-5.6,10.0),
    }
    for amr, home in homes.items():
        for dest in ((2.45,-9.0),(2.45,0.0),(2.45,9.0)):
            pp=plan_path(home,dest)
            rr=plan_return_path(dest,amr)
            assert all(segment_is_free(a,b) for a,b in zip(pp,pp[1:]))
            assert all(segment_is_free(a,b) for a,b in zip(rr,rr[1:]))
    print("ALL 18 DISPATCH/RETURN MAP CHECKS PASS")


# Offline controller-step regression for the exact Webots stuck pose.
if __name__ == "__main__":
    pos = stuck
    for step_i in range(250):
        dist_goal = ((pos[0]-goal[0])**2 + (pos[1]-goal[1])**2) ** 0.5
        if dist_goal <= 0.12:
            print("MOTION_STEP_REGRESSION PASS: reached ICU dock from stuck pose in", step_i, "steps")
            break
        chosen = None
        if dist_goal <= 2.0 and nav.segment_is_free(pos, goal):
            chosen = goal
        else:
            for factor in (1.0, 0.70, 0.45, 0.25, 0.12):
                c = nav.safe_lookahead_target(pos, p, max(0.12, 0.75*factor))
                if nav.segment_is_free(pos, c):
                    chosen = c
                    break
        assert chosen is not None, ("No safe local target", pos)
        dx, dy = chosen[0]-pos[0], chosen[1]-pos[1]
        d = (dx*dx + dy*dy) ** 0.5
        step = min(0.90*0.032, d)
        nxt = (pos[0] + dx/d*step, pos[1] + dy/d*step)
        assert nav.segment_is_free(pos, nxt), ("Unsafe controller step", pos, nxt)
        pos = nxt
    else:
        raise AssertionError(f"Motion regression stalled at {pos}")
