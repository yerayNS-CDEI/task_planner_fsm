"""ObjectID's arm moves: play, controller gate, deadline.

On 2026-11-13 11:14 ObjectID sent the arm to 'object_id_fsm' right after a
fresh UR driver came up, without pressing play: the passthrough controller was
inactive, rejected the trajectory, and the state waited 225 s for an arrival
that never came. Each move now presses play (real robot), waits for a
trajectory controller, and errors on a deadline.

Run with:

    python3 -m pytest test/test_object_id_arm.py -v
"""

from types import SimpleNamespace

import pytest

from task_planner_fsm.states import object_id as object_id_mod
from task_planner_fsm.states.object_id import ObjectID


class _Logger:
    def __init__(self):
        self.errors = []

    def info(self, msg, **kw):
        pass

    warn = debug = info

    def error(self, msg, **kw):
        self.errors.append(msg)


class _Node:
    def __init__(self):
        self.logger = _Logger()

    def get_logger(self):
        return self.logger


class _Future:
    def __init__(self, success=True, message="ok"):
        self._resp = SimpleNamespace(success=success, message=message)

    def done(self):
        return True

    def result(self):
        return self._resp


class _Gate:
    def __init__(self, ready=True):
        self.is_ready = ready
        self.resets = 0

    def ready(self, node):
        return self.is_ready

    def reset(self):
        self.resets += 1


@pytest.fixture
def plays(monkeypatch):
    calls = []

    def fake_play(host, port):
        calls.append((host, port))
        return True, "Starting program"

    monkeypatch.setattr(object_id_mod, "send_dashboard_play_command", fake_play)
    return calls


@pytest.fixture
def clock(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(object_id_mod.time, "time", lambda: now[0])
    return now


def make_state(gate_ready=True, response=None):
    state = ObjectID("ObjectID")
    state._arm_gate = _Gate(gate_ready)
    sent = []

    def call_async(req):
        sent.append(req.position_name)
        return response or _Future()

    state.position_client = SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)
    state.sent = sent
    state.arm_pose, state.arm_return_pose = "object_id_fsm", "folded_fsm"  # on_enter's defaults
    state.phase = "arm_to_pose"
    return state


def make_ctx(**over):
    ctx = {"node": _Node(), "sim": False, "robot_ip": "10.0.0.1", "robot_port": 29999}
    ctx.update(over)
    return ctx


def tick(state, ctx, pose="object_id_fsm", n=1):
    result = False
    for _ in range(n):
        result = state._drive_arm(ctx, pose)
    return result


def test_play_then_gate_then_goal(plays, clock):
    state, ctx = make_state(gate_ready=False), make_ctx()
    tick(state, ctx)
    assert plays == [("10.0.0.1", 29999)] and state.sent == []
    tick(state, ctx, n=3)                       # controller still inactive
    assert state.sent == [] and len(plays) == 1
    state._arm_gate.is_ready = True
    tick(state, ctx)
    assert state.sent == ["object_id_fsm"]
    assert ctx["arm_folded"] is False


def test_sim_skips_play(plays, clock):
    state, ctx = make_state(), make_ctx(sim=True)
    tick(state, ctx, n=2)
    assert plays == [] and state.sent == ["object_id_fsm"]


def test_arrival_returns_true_and_folded_pose_marks_folded(plays, clock):
    state, ctx = make_state(), make_ctx()
    tick(state, ctx, pose="folded_fsm", n=3)    # play, send, accepted
    ctx["execution_status"] = True
    assert tick(state, ctx, pose="folded_fsm") is True
    assert ctx["arm_folded"] is True


def test_failed_play_is_an_error(monkeypatch, clock):
    monkeypatch.setattr(object_id_mod, "send_dashboard_play_command",
                        lambda host, port: (False, "Connection timeout"))
    state, ctx = make_state(), make_ctx()
    tick(state, ctx)
    assert state.phase == "error" and ctx["error_triggered"]
    assert state.sent == []


def test_a_rejected_trajectory_times_out_instead_of_hanging(plays, clock):
    state, ctx = make_state(), make_ctx(object_id_arm_move_timeout_s=60.0)
    tick(state, ctx, n=3)                       # play, send, accepted; never arrives
    clock[0] += 59.0
    tick(state, ctx)
    assert state.phase == "arm_to_pose"
    clock[0] += 2.0
    assert tick(state, ctx) is False
    assert state.phase == "error" and ctx["error_triggered"]
    assert "timed out" in ctx["node"].logger.errors[-1]


def test_arrival_on_the_deadline_tick_still_counts(plays, clock):
    state, ctx = make_state(), make_ctx(object_id_arm_move_timeout_s=60.0)
    tick(state, ctx, n=3)
    clock[0] += 61.0
    ctx["execution_status"] = True
    assert tick(state, ctx) is True
    assert state.phase == "arm_to_pose"


def test_planner_failure_is_an_error(plays, clock):
    state, ctx = make_state(), make_ctx()
    tick(state, ctx, n=3)
    ctx["planner_goal_failed"] = True
    tick(state, ctx)
    assert state.phase == "error"


def test_the_return_move_presses_play_again_with_a_fresh_deadline(plays, clock):
    state, ctx = make_state(), make_ctx(object_id_arm_move_timeout_s=60.0)
    tick(state, ctx, n=3)
    ctx["execution_status"] = True
    state.run(ctx)                              # arrives -> waiting_grid
    assert state.phase == "waiting_grid"

    clock[0] += 500.0                           # the coverage route
    state._finish_route(ctx)
    assert state.phase == "arm_to_folded"
    state.run(ctx)
    assert len(plays) == 2                      # program may have stopped meanwhile
    state.run(ctx)
    state.run(ctx)
    ctx["execution_status"] = True
    state.run(ctx)
    assert state.phase == "done" and ctx["object_id_ready"]
    assert state.sent == ["object_id_fsm", "folded_fsm"]
