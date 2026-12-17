"""ObjectID plans only on a grid that contains the robot.

2026-11-13 12:23: the first global costmap was Nav2's default 100x100 at
origin (0, 0) (static layer not yet fed /map); the robot was localized at
(-1.57, -2.99), outside it, and ObjectID planned on that grid anyway (held
from before the localization wait) -> "No perimeter route generated" -> Error.
The grid is now picked after localizing and must contain the robot.

Run with:

    python3 -m pytest test/test_object_id_grid.py -v
"""

from types import SimpleNamespace

import pytest
from nav_msgs.msg import OccupancyGrid

from task_planner_fsm.states import object_id as object_id_mod
from task_planner_fsm.states.object_id import ObjectID
from task_planner_fsm.utils.localization import FIX_KEY


class _Logger:
    def __init__(self):
        self.errors, self.warns = [], []

    def info(self, msg, **kw):
        pass

    debug = info

    def warn(self, msg, **kw):
        self.warns.append(msg)

    def error(self, msg, **kw):
        self.errors.append(msg)


class _Node:
    def __init__(self):
        self.logger = _Logger()

    def get_logger(self):
        return self.logger

    def get_clock(self):
        from rclpy.time import Time
        return SimpleNamespace(now=lambda: Time())


def grid(width, height, ox, oy, res=0.05):
    g = OccupancyGrid()
    g.info.width, g.info.height, g.info.resolution = width, height, res
    g.info.origin.position.x, g.info.origin.position.y = ox, oy
    return g


DEFAULT_COSTMAP = grid(100, 100, 0.0, 0.0)          # Nav2 before /map
REAL_COSTMAP = grid(252, 190, -8.52, -5.57)          # after the static layer
REAL_MAP = grid(252, 190, -8.52, -5.57)


@pytest.fixture
def clock(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(object_id_mod.time, "time", lambda: now[0])
    return now


@pytest.fixture
def state(clock):
    s = ObjectID("ObjectID")
    s._loc_wait = SimpleNamespace(start=lambda: None, poll=lambda ctx: "ok")
    s.planned = []
    s._plan_and_execute = lambda ctx, g, src: s.planned.append((g, src))
    s._get_current_robot_xy = lambda ctx: None
    s.phase = "waiting_grid"
    s.grid_wait_start = clock[0]
    return s


def make_ctx(clock, x=-1.57, y=-2.99):
    return {"node": _Node(), FIX_KEY: {"x": x, "y": y, "stamp": clock[0]}}


def test_waits_out_the_default_costmap_and_plans_on_the_real_one(state, clock):
    ctx = make_ctx(clock)
    state.latest_costmap = DEFAULT_COSTMAP
    state.run(ctx)                      # any grid -> localization
    state.run(ctx)                      # localized -> robot outside the grid
    assert state.phase == "selecting_grid" and state.planned == []
    assert "outside the global costmap" in ctx["node"].logger.warns[-1]

    clock[0] += 5.0
    state.latest_costmap = REAL_COSTMAP  # static layer took /map in
    state.run(ctx)
    assert state.planned == [(REAL_COSTMAP, "/global_costmap/costmap")]


def test_a_costmap_that_already_fits_plans_on_the_localized_tick(state, clock):
    ctx = make_ctx(clock)
    state.latest_costmap = REAL_COSTMAP
    state.run(ctx)
    state.run(ctx)
    assert state.planned == [(REAL_COSTMAP, "/global_costmap/costmap")]


def test_falls_back_to_map_when_the_costmap_never_fits(state, clock):
    ctx = make_ctx(clock)
    state.latest_costmap, state.latest_map = DEFAULT_COSTMAP, REAL_MAP
    state.run(ctx)
    state.run(ctx)
    clock[0] += 19.0
    state.run(ctx)
    assert state.planned == []
    clock[0] += 2.0
    state.run(ctx)
    assert state.planned == [(REAL_MAP, "/map")]


def test_errors_when_no_grid_ever_contains_the_robot(state, clock):
    ctx = make_ctx(clock)
    state.latest_costmap, state.latest_map = DEFAULT_COSTMAP, DEFAULT_COSTMAP
    state.run(ctx)
    state.run(ctx)
    clock[0] += 61.0
    state.run(ctx)
    assert state.planned == [] and state.phase == "error" and ctx["error_triggered"]
    assert "No grid contains the robot" in ctx["node"].logger.errors[-1]


def test_without_a_robot_pose_it_plans_as_before(state, clock):
    ctx = {"node": _Node()}            # no fix, no TF
    state.latest_costmap = DEFAULT_COSTMAP
    state.run(ctx)
    state.run(ctx)
    assert state.planned == [(DEFAULT_COSTMAP, "/global_costmap/costmap")]


# ---------------------------------------------------------------------------
# A room with no cell beyond the inflation radius (2026-11-13 12:42)
# ---------------------------------------------------------------------------

def nav2_room_costmap(room_w_m=6.0, room_h_m=5.0, res=0.05, radius=2.0, factor=4.0,
                      inscribed=0.306):
    """A walled room inflated like nav2's inflation layer (radius 2.0, factor 4)."""
    import math

    import numpy as np
    from scipy import ndimage

    w, h = int(room_w_m / res) + 2, int(room_h_m / res) + 2
    walls = np.zeros((h, w), dtype=bool)
    walls[0, :] = walls[-1, :] = walls[:, 0] = walls[:, -1] = True
    dist = ndimage.distance_transform_edt(~walls) * res
    cost = np.zeros((h, w), dtype=np.int16)
    for (r, c), d in np.ndenumerate(dist):
        if walls[r, c]:
            cost[r, c] = 100
        elif d <= inscribed:
            cost[r, c] = 99
        elif d <= radius:
            cost[r, c] = max(1, int(round(98 * math.exp(-factor * (d - inscribed)))))
    g = grid(w, h, 0.0, 0.0, res)
    g.data = cost.flatten().tolist()
    return g, (room_w_m / 2, room_h_m / 2)


def plan_room(ctx_extra):
    room, (cx, cy) = nav2_room_costmap()
    s = ObjectID("ObjectID")
    ctx = {"node": _Node(), FIX_KEY: {"x": cx, "y": cy, "stamp": object_id_mod.time.time()}}
    ctx.update(ctx_extra)
    return s._compute_coverage_waypoints(ctx, room, "/global_costmap/costmap"), ctx


def test_a_room_inside_the_inflation_radius_still_gets_a_route():
    waypoints, ctx = plan_room({})
    assert len(waypoints) >= 3
    assert any("planned on cost <= 30" in w for w in ctx["node"].logger.warns)


def test_without_fallbacks_that_room_has_no_route():
    waypoints, ctx = plan_room({"object_id_waypoint_max_cost_fallbacks": []})
    assert waypoints == []
    assert "No perimeter route generated" in ctx["node"].logger.errors[-1]
