"""ObjectID: drive a wall-following perimeter route over the space while YOLO runs.

This state plans a perimeter (wall-following) route over the already-inflated
nav2 global costmap: the free space is split into its natural connected
components -- each room, corridor or pocket -- and each is lapped once along its
boundary, with the base facing the room interior so a forward camera looks
across the open space. Components too small for a lap still get a single point,
so no free patch is skipped. The route is published as RViz markers for
debugging and executed with Nav2 (sequential NavigateToPose by default).

The geometry comes from ``utils/floor_coverage.build_perimeter_plan``. Two cost
thresholds decide where points go: ``object_id_max_traversable_cost`` is the
permissive *reachability* threshold (it may include the inflation band, so a
patch joined to the room only through inflation still counts as reachable), while
``object_id_waypoint_max_cost`` is the strict *placement* threshold -- set to 0
so every waypoint lands on genuine free space, just inside the free/inflation
seam rather than within the inflation band.

Config is read from ``ctx`` (all keys optional):
  object_id_perimeter_spacing_m   along-lap waypoint spacing in metres (default 2.5)
  object_id_perimeter_min_loop_m  components with a shorter boundary get a single
                                  point instead of a lap (default 1.5)
  object_id_perimeter_min_point_dist_m  minimum spacing between consecutive lap
                                  waypoints; prunes near-duplicate points that
                                  cause back-and-forth motion (default 0.5*spacing)
  object_id_max_traversable_cost  costmap cost <= this is drivable/reachable (default 65)
  object_id_waypoint_max_cost     cost <= this may host a waypoint; 0 keeps points
                                  in free space, off the inflation band (default 0)
  object_id_ensure_pocket_coverage  give every free patch >=1 point, incl. tiny
                                  ones below the min-loop length (default True)
  object_id_skip_start_waypoint   drop a leading waypoint coinciding with the
                                  robot's pose so it moves directly (default True)
  object_id_greedy_nearest        order the route as a pure greedy nearest-neighbour
                                  tour (always go to the closest point) instead of
                                  per-component boundary laps (default True)
  object_id_wall_clearance_m      OPTIONAL extra standoff on top of the costmap
                                  inflation, in metres (default 0)
  object_id_costmap_topic         default "/global_costmap/costmap"
  object_id_map_topic             raw-map fallback, default "/map"
  localization_*                  planning waits until rtabmap has localized the
                                  robot in the loaded map; the knobs are shared
                                  with the Localize state (utils/localization.py)
  object_id_localization_max_age  plan the route from the localization fix only
                                  while it is younger than this, in seconds
                                  (default 60); older, from the current pose
  object_id_dry_run               plan + markers only, skip base and arm motion
  object_id_use_mock              legacy /object_id_sim service path
  object_id_arm_pose              named arm pose (/send_position) taken on entry,
                                  before the base moves (default "object_id_fsm");
                                  "" leaves the arm where it is and skips the
                                  return move too
  object_id_arm_return_pose       named arm pose taken when the route ends, before
                                  the state hands over (default "folded_fsm").
                                  On an error the arm is left where it is.
  object_id_waypoint_max_cost_fallbacks  placement costs tried in turn when the
                                  costmap gives no route at object_id_waypoint_max_cost
                                  (default [30, 50]; [] to disable)
  object_id_grid_cover_timeout_s  once localized, wait this long (default 60 s)
                                  for a costmap (or, after
                                  object_id_costmap_wait_timeout, /map) that
                                  contains the robot before erroring
  object_id_arm_move_timeout_s    each arm move (dashboard play, controller wait,
                                  /send_position, arrival) errors after this many
                                  seconds (default 180)
  object_id_yolo_cmd              optional command to launch YOLO

Wall detection (navi_wall): launched before the coverage route so the robot's
wall-following motion verifies the walls against the STATIC localization-mode map
(no flicker). On exit the lidar-verified (refined/pink) walls are harvested into
``ctx['verified_walls']`` (rich per-wall dicts) and ``ctx['verified_wall_segments']``
(``((x,y,z),(x,y,z))`` map-frame endpoint pairs, the shape downstream wall states
consume) for later use, and the detector is torn down (the nav stack stays up).
  object_id_wall_detection_enabled  launch the detector + aggregator (default True)
  object_id_walls_topic           aggregator persistent-walls topic
                                  (default /wall_aggregator_node/persistent_walls)
  object_id_walls_refined_only    keep only refined/verified walls (default True)
"""

import math
import shlex
import socket
import subprocess
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
import rclpy.time
from action_msgs.msg import GoalStatus
from example_interfaces.srv import SetBool
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from arm_control.srv import SendPosition
from control.remote_DASHBOARD import send_dashboard_play_command

from ..state import State
from ..utils.controller_ready import TrajectoryControllerGate
from ..utils.floor_coverage import build_perimeter_plan
from ..utils.localization import FIX_KEY, LocalizationWait, forget_fix
from task_planner_fsm.states.proc_utils import (
    start_proc,
    stop_proc,
    wait_stack_ready,
    wait_services_ready,
    wait_nav2_active,
    wait_processes_gone,
    kill_stale_stack,
    stop_timeout_for,
    COLLISION_READY_TIMEOUT_S,
    ROBOT_STACK_LAUNCH_SHUTDOWN_ARGS,
    SIM_STACK_PATTERNS,
    STACK_READY_TIMEOUT_S,
)

# The navi_wall wall detector + persistent aggregator, launched by ObjectID before
# the robot starts its coverage route so the motion verifies the walls against the
# STATIC localization-mode map. Not part of SIM_STACK_PATTERNS (they hold no
# hardware resources), so they are swept explicitly: an orphan from a
# previous/crashed run would keep running and, sharing the default node name,
# publish a SECOND set of walls/markers on /wall_aggregator_node/* — making the
# walls flicker and the FSM subscription see two alternating snapshots.
WALL_DETECTION_PATTERNS = [
    "wall_detection.launch.py",
    "wall_detection_node",
    "wall_aggregator_node",
]


class ObjectID(State):
    def __init__(self, name):
        super().__init__(name)

        # Legacy/mock service fields.
        self.client = None
        self.future = None

        # Navigation/action fields.
        self.nav_client = None
        self.use_through_poses = False
        self._send_goal_future = None
        self._get_result_future = None
        self._goal_handle = None
        self._last_poses_remaining = None

        # Sequential (NavigateToPose) execution state.
        self.wp_idx = 0
        self.nav_goal_sent = False
        self.nav_done = False
        self.nav_failed = False
        self.nav_success_count = 0

        # Grid + visualization.
        self.costmap_sub = None
        self.map_sub = None
        self.marker_pub = None
        self.latest_costmap = None
        self.latest_map = None

        # Localization gate: the route is planned only once rtabmap has placed
        # the robot in the map (fsm_node keeps the fix in ctx).
        self._loc_wait = LocalizationWait(name, "planning the coverage route")
        self._grid_select_start = None
        self._grid_select_logged = False
        self._grid_select_xy = None

        self.sim_value = None
        self.phase = "idle"
        self.grid_wait_start = None
        self.generated_waypoints: List[PoseStamped] = []
        self._last_plan_debug = {}

        # Whether we relaxed the Nav2 controller goal tolerances on entry, so
        # on_exit only restores the strict defaults when they were actually
        # changed (avoids noisy 'ros2 param set' failures on paths where the
        # nav stack never came up).
        self._goal_tolerances_relaxed = True

        # Wall detection (navi_wall detector + aggregator) run during the coverage
        # route; the refined (lidar-verified) walls are harvested into ctx on exit.
        self._wall_sub = None
        self._latest_walls = None

        # Arm: taken to object_id_arm_pose before the route and back to
        # object_id_arm_return_pose after it (phases arm_to_pose / arm_to_folded).
        self.position_client = None
        self.arm_pose = ""
        self.arm_return_pose = ""
        self._arm_sent = False
        self._arm_future = None
        self._arm_wait_logged = False
        self._arm_play_sent = False
        self._arm_deadline = None
        # The stack has only just come up (UR driver freshly launched), so give
        # the controller longer than the 15 s default to be re-activated.
        self._arm_gate = TrajectoryControllerGate(timeout_s=30.0)

    # ------------------------------------------------------------------
    # FSM lifecycle
    # ------------------------------------------------------------------
    def on_enter(self, ctx):
        node = ctx["node"]

        ctx["object_id_ready"] = False
        ctx["error_triggered"] = False
        self.phase = "starting"
        self.generated_waypoints = []
        self._last_plan_debug = {}
        self._send_goal_future = None
        self._get_result_future = None
        self._goal_handle = None
        self._last_poses_remaining = None
        self.wp_idx = 0
        self.nav_goal_sent = False
        self.nav_done = False
        self.nav_failed = False
        self.nav_success_count = 0
        self._grid_select_start = None
        self._grid_select_logged = False
        self._grid_select_xy = None
        self._wall_sub = None
        self._latest_walls = None
        self._goal_tolerances_relaxed = False
        self._reset_arm_move()
        # The arm moves only when the base does: not in dry-run (no motion) and
        # not on the mock path (which returns below before reaching the arm).
        self.arm_pose = "" if bool(ctx.get("object_id_dry_run", False)) \
            else str(ctx.get("object_id_arm_pose", "object_id_fsm")).strip()
        self.arm_return_pose = str(ctx.get("object_id_arm_return_pose", "folded_fsm")).strip()

        if not self._start_robot_stack(ctx):
            self.phase = "error"
            return

        self.sim_value = "true" if ctx.get("sim", False) else "false"

        # Legacy mock path for quick FSM-only tests.
        if bool(ctx.get("object_id_use_mock", False)):
            self._start_mock_object_id(ctx)
            return

        self._ensure_grid_subscriptions(ctx)
        self._ensure_marker_publisher(ctx)
        self._start_object_id_detection(ctx)
        self._start_optional_yolo_process(ctx)
        # Bring wall detection up now, before the robot starts its coverage route,
        # so the wall-following motion verifies the walls. The nav stack runs
        # rtabmap in localization mode (static /map), so the aggregator's
        # grid-anchored walls stay put instead of flickering.
        self._start_wall_detection(ctx)

        # Default to sequential NavigateToPose: it is robust to a single hard-to-
        # reach waypoint (it just retries/skips that one), whereas
        # NavigateThroughPoses fails the whole plan if any pose is unreachable,
        # which can leave the base stuck mid-route. Opt back in with
        # object_id_use_nav_through_poses:=True.
        self.use_through_poses = bool(ctx.get("object_id_use_nav_through_poses", False))
        if self.use_through_poses:
            action_type, action_name = NavigateThroughPoses, "/navigate_through_poses"
        else:
            action_type, action_name = NavigateToPose, "/navigate_to_pose"

        if self.nav_client is None:
            self.nav_client = ActionClient(node, action_type, action_name)

        if not bool(ctx.get("object_id_dry_run", False)):
            node.get_logger().info(f"[{self.name}] Waiting for {action_name} action server...")
            if not self.nav_client.wait_for_server(timeout_sec=10.0):
                node.get_logger().error(f"[{self.name}] {action_name} action server not available.")
                ctx["error_triggered"] = True
                self.phase = "error"
                return

            # Relax the Nav2 goal-checker tolerances for the loose wall-following
            # coverage motion: the base only needs to get "near" each waypoint,
            # not settle precisely on it. These match the values
            # global_exploration.launch.py uses for frontier mapping. on_exit
            # restores the strict nav2_params_omni defaults for the navigation
            # states that follow.
            self._goal_tolerances_relaxed = self._set_goal_tolerances(
                ctx,
                float(ctx.get("object_id_relaxed_xy_goal_tolerance", 0.5)),
                float(ctx.get("object_id_relaxed_yaw_goal_tolerance", 3.14)),
            )

        node.get_logger().info(
            f"[{self.name}] Coverage planner ready. Preferred grid: "
            f"{ctx.get('object_id_costmap_topic', '/global_costmap/costmap')} "
            f"(fallback {ctx.get('object_id_map_topic', '/map')})."
        )
        self.grid_wait_start = time.time()
        if self.arm_pose:
            # Put the arm in its ObjectID pose before anything can move the base.
            if self.position_client is None:
                self.position_client = node.create_client(SendPosition, "/send_position")
            self.phase = "arm_to_pose"
        else:
            self.phase = "waiting_grid"

    def run(self, ctx):
        self.set_activity(ctx, "Identifying walls and objects in the map")
        if self.phase == "mock_waiting":
            self._run_mock_object_id(ctx)
            return

        if self.phase in {"idle", "error", "done"}:
            return

        if self.phase == "arm_to_pose":
            if self._drive_arm(ctx, self.arm_pose):
                self._reset_arm_move()
                # The grid-wait timeout starts now, not before the arm move.
                self.grid_wait_start = time.time()
                self.phase = "waiting_grid"
            return

        if self.phase == "arm_to_folded":
            if self._drive_arm(ctx, self.arm_return_pose):
                self._reset_arm_move()
                ctx["object_id_ready"] = True
                self.phase = "done"
            return

        if self.phase == "waiting_grid":
            grid_msg, _ = self._select_grid_for_planning(ctx)
            if grid_msg is None:
                return
            # Gate planning on a good localization fix first. The grid is NOT
            # held over the wait: it is picked afresh once localized (below).
            self._loc_wait.start()
            self.phase = "checking_localization"
            return

        if self.phase == "checking_localization":
            status = self._loc_wait.poll(ctx)
            if status == "pending":
                return
            if status == "bad":
                ctx["error_triggered"] = True
                self.phase = "error"
                return
            self._grid_select_start = time.time()
            self._grid_select_logged = False
            # Taken once, at the fix the gate just accepted: the fix can age past
            # object_id_localization_max_age during the wait below.
            self._grid_select_xy = self._robot_map_xy(ctx)
            self.phase = "selecting_grid"
            # fall through: usually the current costmap already fits

        if self.phase == "selecting_grid":
            grid_msg, grid_source = self._grid_covering_robot(ctx)
            if grid_msg is not None:
                self._plan_and_execute(ctx, grid_msg, grid_source)
            return

        if self.phase == "navigating" and not self.use_through_poses:
            # Sequential mode is driven from run(); through-poses mode is fully
            # asynchronous via its result callback.
            self._run_sequential_navigation(ctx)

    def on_exit(self, ctx):
        if bool(ctx.get("object_id_clear_markers_on_exit", False)):
            self._clear_markers(ctx)
        # Capture the lidar-verified (refined/pink) walls the aggregator confirmed
        # during the coverage route, then tear the detector down. Harvesting here
        # (the single exit choke point) covers every completion path — sequential
        # nav, through-poses, mock and dry-run — and the route-done snapshot is
        # stable because /map is static in localization mode.
        self._harvest_walls(ctx)
        self._stop_wall_detection(ctx)
        # Stop the YOLO object-detection launch when leaving the state. The
        # navigation stack ("nav_sim") is intentionally left running for the
        # following states; only the object-ID process is torn down here. This
        # is a no-op in simulation (the process was never started).
        stop_proc(ctx, "object_id", timeout=10.0)
        if bool(ctx.get("object_id_stop_yolo_on_exit", False)):
            stop_proc(ctx, "object_id_yolo")

        # Restore the strict nav2_params_omni goal tolerances that the following
        # navigation states rely on (ObjectID relaxed them on entry). Only when we
        # actually changed them, so early-exit paths that never touched the
        # controller don't emit spurious 'ros2 param set' warnings.
        if self._goal_tolerances_relaxed:
            self._set_goal_tolerances(
                ctx,
                float(ctx.get("object_id_default_xy_goal_tolerance", 0.25)),
                float(ctx.get("object_id_default_yaw_goal_tolerance", 0.25)),
            )
            self._goal_tolerances_relaxed = False

    def check_transition(self, ctx):
        if ctx.get("object_id_ready"):
            return "WallLinesComputation"
        if ctx.get("error_triggered"):
            return "Error"
        return None

    # ------------------------------------------------------------------
    # Arm moves (object_id_arm_pose on entry, object_id_arm_return_pose at the end)
    # ------------------------------------------------------------------
    def _reset_arm_move(self):
        self._arm_sent = False
        self._arm_future = None
        self._arm_wait_logged = False
        self._arm_play_sent = False
        self._arm_deadline = None
        self._arm_gate.reset()

    def _finish_route(self, ctx):
        """The coverage route is over: fold the arm (if it was moved), then hand over."""
        ctx["object_id_data"] = ctx.get("walls_data")
        if self.arm_pose and self.arm_return_pose:
            ctx["node"].get_logger().info(
                f"[{self.name}] Route done; sending the arm back to '{self.arm_return_pose}'."
            )
            self._reset_arm_move()
            self.phase = "arm_to_folded"
            return
        ctx["object_id_ready"] = True
        self.phase = "done"

    def _arm_error(self, ctx, msg):
        ctx["node"].get_logger().error(f"[{self.name}] {msg}")
        ctx["error_triggered"] = True
        self.phase = "error"
        return False

    def _drive_arm(self, ctx, pose_name) -> bool:
        """Non-blocking /send_position move, one step per tick (as ArmUnfolding).

        Each move: dashboard play (real robot) -> wait for a trajectory controller
        to be active -> /send_position -> wait for /execution_status. The ObjectID
        stack has just launched a fresh UR driver, so without the play the
        External Control program is not running and the trajectory is rejected
        ("Can't accept new trajectories. Controller is not running.") -- and that
        rejection never reaches /planner/goal_failed, so the deadline below is
        what turns it into an error instead of an endless wait (11-13 11:14).

        Returns True once the arm has reached ``pose_name``. On a failed play, a
        rejected request, a service exception, a planner failure or the deadline
        it raises the error and returns False.
        """
        timeout = float(ctx.get("object_id_arm_move_timeout_s", 180.0))
        if self._arm_deadline is None:
            self._arm_deadline = time.time() + timeout

        if self._drive_arm_step(ctx, pose_name):
            return True
        if self.phase == "error" or time.time() <= self._arm_deadline:
            return False

        stage = ("waiting for /send_position or the trajectory controller"
                 if not self._arm_sent else "waiting for the arm to arrive")
        return self._arm_error(
            ctx,
            f"Arm move to '{pose_name}' timed out after {timeout:.0f}s ({stage}). "
            f"If the trajectory was rejected, check the ur_ros2_control log for "
            f"'Controller is not running' and that the UR program is playing."
        )

    def _drive_arm_step(self, ctx, pose_name) -> bool:
        """One tick of _drive_arm, without the deadline."""
        node = ctx["node"]

        if not self._arm_play_sent:
            if ctx.get("sim", False):
                self._arm_play_sent = True
            else:
                robot_ip = str(ctx.get("robot_ip", "192.168.1.102"))
                robot_port = int(ctx.get("robot_port", 29999))
                node.get_logger().info(
                    f"[{self.name}] Starting the UR program (dashboard play at "
                    f"{robot_ip}:{robot_port}) before moving the arm to '{pose_name}'..."
                )
                success, message = send_dashboard_play_command(host=robot_ip, port=robot_port)
                if not success:
                    return self._arm_error(ctx, f"Dashboard play failed: {message}")
                node.get_logger().info(f"[{self.name}] Dashboard play: {message}")
                self._arm_play_sent = True
            return False

        # Play only starts the program; controller_stopper re-activates the
        # trajectory controller about a second later.
        if not self._arm_sent and not self._arm_gate.ready(node):
            return False

        if not self._arm_sent:
            if not self.position_client.service_is_ready():
                if not self._arm_wait_logged:
                    node.get_logger().warn(f"[{self.name}] Waiting for /send_position service...")
                    self._arm_wait_logged = True
                return False
            node.get_logger().info(f"[{self.name}] Sending the arm to '{pose_name}'.")
            request = SendPosition.Request()
            request.position_name = pose_name
            ctx["execution_status"] = False
            ctx["planner_goal_failed"] = False
            # Out of the folded pose from here on, whatever happens next; only
            # an arrival at a folded pose sets it back (see test_folded_handover).
            ctx["arm_folded"] = False
            self._arm_future = self.position_client.call_async(request)
            self._arm_sent = True
            self._arm_wait_logged = False
            return False

        if self._arm_future is not None:
            if not self._arm_future.done():
                return False
            try:
                response = self._arm_future.result()
            except Exception as e:
                return self._arm_error(ctx, f"/send_position exception for '{pose_name}': {e}")
            self._arm_future = None
            if not response.success:
                return self._arm_error(ctx, f"Arm pose '{pose_name}' rejected: {response.message}")
            node.get_logger().info(f"[{self.name}] Arm pose '{pose_name}' accepted: {response.message}")

        if ctx.get("planner_goal_failed"):
            ctx["planner_goal_failed"] = False
            return self._arm_error(ctx, f"Planner reported failure reaching '{pose_name}'.")

        if ctx.get("execution_status") is True:
            ctx["execution_status"] = False
            if pose_name.startswith("folded"):
                ctx["arm_folded"] = True
            node.get_logger().info(f"[{self.name}] Arm at '{pose_name}'.")
            return True

        if not self._arm_wait_logged:
            node.get_logger().info(f"[{self.name}] Waiting for the arm to reach '{pose_name}'...")
            self._arm_wait_logged = True
        return False

    # ------------------------------------------------------------------
    # Planning + execution
    # ------------------------------------------------------------------
    def _plan_and_execute(self, ctx, grid_msg: OccupancyGrid, grid_source: str):
        node = ctx["node"]
        node.get_logger().info(f"[{self.name}] Planning coverage route from {grid_source}.")

        waypoints = self._compute_coverage_waypoints(ctx, grid_msg, grid_source)
        if not waypoints:
            node.get_logger().error(f"[{self.name}] Could not compute any valid coverage waypoints.")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        self.generated_waypoints = waypoints
        ctx["object_id_waypoints"] = waypoints
        ctx["object_id_plan_debug"] = self._last_plan_debug
        self._publish_plan_markers(ctx, waypoints)

        dbg = self._last_plan_debug
        node.get_logger().info(
            f"[{self.name}] Perimeter plan: {dbg.get('room_count', 1)} free patch(es) "
            f"-> {dbg.get('loop_count', 0)} lap(s) + {dbg.get('pocket_count', 0)} pocket point(s) "
            f"= {len(waypoints)} waypoint(s), spacing {dbg.get('spacing_m', 0.0):.2f} m, "
            f"clearance {dbg.get('wall_clearance_m', 0.0):.2f} m, "
            f"placement cost <= {dbg.get('waypoint_max_cost', 0)}, "
            f"reachable cost <= {dbg.get('max_traversable_cost', 0)}."
        )

        if bool(ctx.get("object_id_dry_run", False)):
            node.get_logger().warn(
                f"[{self.name}] dry_run: markers published, skipping base motion. "
                f"Inspect /object_id/coverage_markers in RViz."
            )
            ctx["object_id_ready"] = True
            self.phase = "done"
            return

        self.wp_idx = 0
        self.nav_goal_sent = False
        self.nav_done = False
        self.nav_failed = False
        self.nav_success_count = 0
        if self.use_through_poses:
            self._send_navigate_through_poses_goal(ctx, waypoints)
        self.phase = "navigating"

    def _compute_coverage_waypoints(
        self, ctx, grid_msg: OccupancyGrid, grid_source: str
    ) -> List[PoseStamped]:
        """Build the perimeter route as oriented PoseStamped waypoints."""
        node = ctx["node"]
        info = grid_msg.info
        resolution = float(info.resolution)
        width = int(info.width)
        height = int(info.height)
        if width <= 0 or height <= 0 or resolution <= 0.0:
            node.get_logger().error(f"[{self.name}] Invalid occupancy grid metadata.")
            return []

        grid = np.asarray(grid_msg.data, dtype=np.int16).reshape((height, width))
        origin = (float(info.origin.position.x), float(info.origin.position.y))

        # Reachability (traversable) threshold: permissive so a patch joined to
        # the room only through inflation still counts as reachable. A raw /map
        # (0/100/-1) has no inflation gradient, so it uses a low threshold.
        is_costmap = "costmap" in grid_source.lower()
        if is_costmap:
            max_cost = int(ctx.get("object_id_max_traversable_cost", 99))
        else:
            max_cost = int(ctx.get("object_id_map_occupied_threshold", 50)) - 1

        # Placement threshold: where waypoints may actually land. Default 0 keeps
        # them on genuine free cells, just inside the free/inflation seam.
        waypoint_max_cost = int(ctx.get("object_id_waypoint_max_cost", 0))
        # Give every free patch at least one point, even tiny pockets.
        ensure_pockets = bool(ctx.get("object_id_ensure_pocket_coverage", True))
        # Along-lap waypoint spacing and the minimum boundary length for a lap.
        spacing_m = float(ctx.get("object_id_perimeter_spacing_m", 2.5))
        min_loop_m = float(ctx.get("object_id_perimeter_min_loop_m", 1.5))
        # Minimum spacing between consecutive lap waypoints (default 0.5*spacing):
        # prunes near-duplicate points that otherwise cause back-and-forth motion.
        _mpd = ctx.get("object_id_perimeter_min_point_dist_m", 1.0)
        min_point_dist_m = None if _mpd is None else float(_mpd)
        # Drop a leading waypoint that coincides with the robot's current pose so
        # it starts driving to the first real point instead of to where it stands.
        drop_start_waypoint = bool(ctx.get("object_id_skip_start_waypoint", True))
        # Order the whole route as a pure greedy nearest-neighbour tour (always go
        # to the closest point) instead of following per-component boundary laps.
        greedy_nearest = bool(ctx.get("object_id_greedy_nearest", True))
        # OPTIONAL extra standoff on top of the costmap inflation.
        inflation_m = float(ctx.get("object_id_wall_clearance_m", 0.1))

        start_cell = self._get_start_cell(ctx, info, origin, resolution)

        # Cost-0 cells lie beyond the costmap's whole inflation radius (2.0 m on
        # the robot). A room with no point that far from every obstacle has none,
        # and the cost-0 route is empty (2026-11-13 12:42: max clearance 1.46 m ->
        # "No perimeter route generated" -> Error). Step the placement threshold
        # up instead: with cost_scaling_factor 4, cost 30 is ~0.75 m from the
        # walls and cost 50 ~0.65 m, still well clear of the inscribed footprint.
        # Not for a raw /map: it has no gradient, a higher threshold changes nothing.
        thresholds = [waypoint_max_cost]
        if is_costmap:
            fallbacks = ctx.get("object_id_waypoint_max_cost_fallbacks", [30, 50])
            thresholds += sorted(int(k) for k in (fallbacks or [])
                                 if waypoint_max_cost < int(k) <= max_cost)

        plan, pts = {}, []
        for placement_cost in thresholds:
            plan = build_perimeter_plan(
                grid, origin, resolution, start_cell,
                spacing_m=spacing_m,
                inflation_m=inflation_m,
                max_cost=max_cost,
                waypoint_max_cost=placement_cost,
                ensure_pocket_coverage=ensure_pockets,
                min_loop_len_m=min_loop_m,
                min_point_dist_m=min_point_dist_m,
                drop_start_waypoint=drop_start_waypoint,
                greedy_nearest=greedy_nearest,
            )
            pts = plan.get("waypoints", [])
            if pts:
                if placement_cost != waypoint_max_cost:
                    node.get_logger().warn(
                        f"[{self.name}] No route on cells of cost <= {waypoint_max_cost} "
                        f"(no reachable cell is outside the costmap inflation radius); "
                        f"planned on cost <= {placement_cost} instead, nearer the walls."
                    )
                waypoint_max_cost = placement_cost
                break
        if not pts:
            node.get_logger().error(
                f"[{self.name}] No perimeter route generated (grid empty or fully "
                f"blocked; tried placement cost <= {thresholds})."
            )
            return []

        # yaw already faces the room interior; use it directly.
        waypoints = [self._make_pose_stamped(ctx, x, y, yaw) for (x, y, yaw) in pts]

        self._last_plan_debug = {
            "angle": float(plan.get("angle", 0.0)),
            "loop_count": int(plan.get("loop_count", 0)),
            "pocket_count": int(plan.get("pocket_count", 0)),
            "room_count": int(plan.get("room_count", 1)),
            "waypoint_count": len(waypoints),
            "spacing_m": spacing_m,
            "min_point_dist_m": (0.5 * spacing_m if min_point_dist_m is None
                                 else min_point_dist_m),
            "wall_clearance_m": inflation_m,
            "max_traversable_cost": max_cost,
            "waypoint_max_cost": waypoint_max_cost,
        }
        return waypoints

    def _get_start_cell(self, ctx, info, origin, resolution) -> Tuple[int, int]:
        """Robot start cell (row, col).

        Prefer rtabmap's relocalized localization pose (the same fix the gate
        validated) so the route is planned from where the robot actually is in
        the map, then fall back to odom/base_position, TF, or the map centre.
        """
        node = ctx["node"]

        loc = ctx.get(FIX_KEY)
        max_age = float(ctx.get("object_id_localization_max_age", 60.0))
        if loc is not None and time.time() - loc["stamp"] <= max_age:
            c = int((loc["x"] - origin[0]) / resolution)
            r = int((loc["y"] - origin[1]) / resolution)
            node.get_logger().info(
                f"[{self.name}] Planning start from relocalized pose "
                f"({loc['x']:.2f}, {loc['y']:.2f}) m."
            )
            return r, c

        base = ctx.get("base_position")
        if base is not None:
            c = int((float(base.x) - origin[0]) / resolution)
            r = int((float(base.y) - origin[1]) / resolution)
            return r, c

        xy = self._get_current_robot_xy(ctx)
        if xy is not None:
            c = int((xy[0] - origin[0]) / resolution)
            r = int((xy[1] - origin[1]) / resolution)
            return r, c

        return int(info.height) // 2, int(info.width) // 2

    # ------------------------------------------------------------------
    # Stack and optional process setup
    # ------------------------------------------------------------------
    def _start_robot_stack(self, ctx):
        """Launch navigation/localization stack. Returns True when ready."""
        node = ctx["node"]
        requested_sim = bool(ctx.get("sim", False))
        planner_backend = str(ctx.get("planner_backend", "legacy")).strip().lower()
        # Honour the sim value from the context, same as CreateMap / machine.py
        # (which build mapping_cmd from ctx.get('sim')). No more forcing sim:=true.
        sim_value = "true" if requested_sim else "false"
        p = ctx.get("_procs", {}).get("nav_sim")
        if p and p.poll() is None:
            node.get_logger().info(f"[{self.name}] Navigation already running (pid={p.pid}).")
            return True

        try:
            robot_ip = str(ctx.get("robot_ip", "192.168.1.102"))
            robot_port = int(ctx.get("robot_port", 29999))

            if not requested_sim:
                node.get_logger().info(f"[{self.name}] Checking UR robot connectivity at {robot_ip}:{robot_port}...")
                robot_ready = False
                for attempt in range(5):
                    try:
                        sock = socket.create_connection((robot_ip, robot_port), timeout=3)
                        sock.close()
                        robot_ready = True
                        node.get_logger().info(f"[{self.name}] UR robot is reachable at {robot_ip}")
                        time.sleep(2)
                        break
                    except (socket.timeout, socket.error) as e:
                        node.get_logger().warn(
                            f"[{self.name}] UR robot not reachable (attempt {attempt + 1}/5): {e}"
                        )
                        if attempt < 4:
                            time.sleep(3)

                if not robot_ready:
                    node.get_logger().error(
                        f"[{self.name}] UR robot not reachable at {robot_ip}:{robot_port} after 5 attempts."
                    )
                    ctx["error_triggered"] = True
                    return False

            node.get_logger().info(
                f"[{self.name}] Launching navigation stack with Gazebo/Nav2 (sim:={sim_value}, hybrid_sim:=false)..."
            )
            # Free hardware resources held by any orphaned driver from a previous
            # run (notably the SICK UDP ports 2115/2116) before relaunching, so the
            # new stack's drivers can bind instead of failing with "Address already
            # in use" and silently breaking odometry/localization.
            kill_stale_stack(node=node)
            # A new rtabmap: it has not matched the map yet.
            forget_fix(ctx)
            start_proc(
                ctx,
                "nav_sim",
                [
                    "ros2", "launch", "navi_wall", "move_robot.launch.py",
                    f"sim:={sim_value}", "mode:=full", "controller_type:=omni", "hybrid_sim:=false",
                    # Localize in the map CreateMap just saved (mapping_cmd).
                    f"robot_ip:={robot_ip}", "database_name:=rtabmap", "headless:=true",
                    f"planner_backend:={planner_backend}",
                    f"use_sim_time:={sim_value}",
                    # Push out launch's own SIGKILL deadline so ros2_control survives
                    # long enough to retract the column on shutdown.
                    *ROBOT_STACK_LAUNCH_SHUTDOWN_ARGS,
                ],
            )

            # Wait until the stack is actually producing data instead of a blind
            # sleep. We gate on topics that are known to exist in this system and
            # that map directly to the symptoms we want to avoid:
            #   /clock          -> sim time is running (SIMULATION ONLY)
            #   /tf             -> robot_state_publisher / TF is up (robot model)
            #   /joint_states   -> ros2_control controllers are active
            #   /rtabmap/odom   -> rtabmap odometry is initialized and receiving data
            #
            # /clock is only published when sim time is running, so it must NOT be
            # required on the real robot — otherwise wait_stack_ready always times
            # out, _start_robot_stack returns False, and on_enter bails out before
            # ever launching the object-ID (YOLO) stack.
            default_ready_topics = ["/tf", "/joint_states", "/rtabmap/odom"]
            if requested_sim:
                default_ready_topics = ["/clock"] + default_ready_topics
            required_topics = ctx.get("stack_ready_topics", default_ready_topics)
            ready_timeout = float(ctx.get("stack_ready_timeout", STACK_READY_TIMEOUT_S))
            node.get_logger().info(
                f"[{self.name}] Waiting up to {ready_timeout:.0f}s for navigation + localization stack..."
            )
            if not wait_stack_ready(ctx, required_topics, timeout=ready_timeout):
                node.get_logger().error(f"[{self.name}] Navigation + localization stack did not become ready.")
                stop_proc(ctx, "nav_sim", timeout=stop_timeout_for("nav_sim"),
                          force_kill_patterns=SIM_STACK_PATTERNS)
                ctx["error_triggered"] = True
                return False

            if planner_backend == "legacy":
                collision_services = ctx.get(
                    "collision_ready_services",
                    ["/collision/check_collision_pose"],
                )
                collision_timeout = float(
                    ctx.get("collision_ready_timeout", COLLISION_READY_TIMEOUT_S)
                )
                node.get_logger().info(
                    f"[{self.name}] Waiting up to {collision_timeout:.0f}s for collision checking service..."
                )
                if not wait_services_ready(ctx, collision_services, timeout=collision_timeout):
                    node.get_logger().error(f"[{self.name}] Collision checking service did not come up.")
                    stop_proc(ctx, "nav_sim", timeout=stop_timeout_for("nav_sim"),
                              force_kill_patterns=SIM_STACK_PATTERNS)
                    ctx["error_triggered"] = True
                    return False

            # The topics above say nothing about Nav2: after an aborted bringup
            # bt_navigator stays inactive and rejects every coverage goal.
            if not wait_nav2_active(ctx, timeout=float(ctx.get("nav2_active_timeout", 60.0))):
                node.get_logger().error(f"[{self.name}] Nav2 did not become active.")
                stop_proc(ctx, "nav_sim", timeout=stop_timeout_for("nav_sim"),
                          force_kill_patterns=SIM_STACK_PATTERNS)
                ctx["error_triggered"] = True
                return False

            node.get_logger().info(f"[{self.name}] Navigation + localization stack is ready.")
            return True

        except Exception as e:
            node.get_logger().error(f"[{self.name}] Could not start navigation + localization process: {e}")
            ctx["error_triggered"] = True
            return False

    def _start_object_id_detection(self, ctx):
        """Launch the YOLO object-detection stack (real robot only).

        The camera + YOLO model only run on the physical robot; in simulation
        there is no real camera feed, so the launch is skipped and only the
        space-coverage route is executed. The navigation stack ("nav_sim") is
        kept running for the following states; this process is torn down in
        ``on_exit``.
        """
        node = ctx["node"]
        if bool(ctx.get("sim", False)):
            node.get_logger().info(
                f"[{self.name}] Simulation: skipping YOLO object-detection launch "
                f"(running space coverage only)."
            )
            return

        proc = ctx.get("_procs", {}).get("object_id")
        if proc and proc.poll() is None:
            node.get_logger().info(f"[{self.name}] Object-ID detection already running (pid={proc.pid}).")
            return

        cmd = ctx.get(
            "object_id_detection_cmd",
            ["ros2", "launch", "navi_wall", "yolo_object_detection.launch.py"],
        )
        if isinstance(cmd, str):
            cmd = shlex.split(cmd)
        node.get_logger().info(
            f"[{self.name}] Starting YOLO object detection for real robot: {' '.join(cmd)}"
        )
        start_proc(ctx, "object_id", cmd)

    def _start_optional_yolo_process(self, ctx):
        node = ctx["node"]
        cmd = ctx.get("object_id_yolo_cmd")
        if not cmd:
            return
        proc = ctx.get("_procs", {}).get("object_id_yolo")
        if proc and proc.poll() is None:
            node.get_logger().info(f"[{self.name}] YOLO process already running (pid={proc.pid}).")
            return
        if isinstance(cmd, str):
            cmd = shlex.split(cmd)
        node.get_logger().info(f"[{self.name}] Starting YOLO process: {' '.join(cmd)}")
        start_proc(ctx, "object_id_yolo", cmd)

    # ------------------------------------------------------------------
    # Nav2 goal-tolerance overrides
    # ------------------------------------------------------------------
    def _set_goal_tolerances(self, ctx, xy_tolerance: float, yaw_tolerance: float) -> bool:
        """Set the controller_server goal-checker tolerances at runtime.

        Nav2's SimpleGoalChecker exposes its xy/yaw goal tolerances as dynamic
        parameters, so ObjectID can relax them on entry (loose wall-following
        coverage motion) and restore the strict nav2_params_omni defaults on
        exit — no relaunch needed. The ``goal_checker.`` prefix is the plugin
        instance name from controller_server (see nav2_params_omni.yaml); these
        keys mirror what navigation_launch.py rewrites at launch time.

        Uses the ``ros2 param set`` CLI rather than a service client because the
        FSM node's own executor is blocked inside this lifecycle call, exactly
        like wait_stack_ready / wait_services_ready. Returns True only if every
        parameter was set successfully.
        """
        node = ctx.get("node")
        controller_node = str(ctx.get("object_id_controller_server_node", "/controller_server"))
        params = {
            "goal_checker.xy_goal_tolerance": xy_tolerance,
            "goal_checker.yaw_goal_tolerance": yaw_tolerance,
        }
        all_ok = True
        for name, value in params.items():
            ok = False
            for attempt in range(3):
                try:
                    r = subprocess.run(
                        ["ros2", "param", "set", controller_node, name, str(value)],
                        capture_output=True, text=True, timeout=10.0,
                    )
                    # 'ros2 param set' exits 0 and prints 'Set parameter successful'
                    # on success; a rejected set prints 'Setting parameter failed'.
                    if r.returncode == 0 and "successful" in r.stdout.lower():
                        ok = True
                        break
                    if node:
                        node.get_logger().warn(
                            f"[{self.name}] 'ros2 param set {controller_node} {name} {value}' "
                            f"attempt {attempt + 1}/3 failed: {(r.stdout + r.stderr).strip()}"
                        )
                except Exception as exc:
                    if node:
                        node.get_logger().warn(
                            f"[{self.name}] Could not set {name} on {controller_node} "
                            f"(attempt {attempt + 1}/3): {exc}"
                        )
                time.sleep(1.0)
            if ok and node:
                node.get_logger().info(f"[{self.name}] {controller_node} {name} -> {value}.")
            all_ok = all_ok and ok
        return all_ok

    # ------------------------------------------------------------------
    # Wall detection (navi_wall): launched before the coverage route so the
    # robot's motion verifies the walls; harvested into ctx on exit.
    # ------------------------------------------------------------------
    def _start_wall_detection(self, ctx):
        node = ctx["node"]
        if not bool(ctx.get("object_id_wall_detection_enabled", True)):
            node.get_logger().info(f"[{self.name}] Wall detection disabled; not launching.")
            return

        # Subscribe before launching so no early WallArray is missed. The
        # navi_wall messages are imported lazily so a missing/unbuilt navi_wall
        # only disables wall detection instead of breaking the whole FSM import.
        try:
            from navi_wall.msg import WallArray
        except Exception as exc:
            node.get_logger().error(
                f"[{self.name}] navi_wall messages unavailable ({exc}); wall detection skipped."
            )
            return

        topic = str(ctx.get("object_id_walls_topic", "/wall_aggregator_node/persistent_walls"))
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE
        self._latest_walls = None
        self._wall_sub = node.create_subscription(WallArray, topic, self._on_walls, qos)

        # Kill any orphaned detector/aggregator from a previous run before
        # launching, so exactly one aggregator publishes on /wall_aggregator_node/*
        # (two would fight over the same node name and topics, flickering the walls).
        kill_stale_stack(node=node, patterns=WALL_DETECTION_PATTERNS)

        cmd = ctx.get("wall_detection_cmd")
        if isinstance(cmd, str):
            cmd = shlex.split(cmd)
        start_proc(ctx, "wall_detection", cmd)
        wp = ctx.get("_procs", {}).get("wall_detection")
        node.get_logger().info(
            f"[{self.name}] Wall detection started (pid={wp.pid if wp else 'unknown'}); "
            f"listening on {topic}."
        )

    def _on_walls(self, msg):
        # Keep only the freshest snapshot; the aggregator republishes the full
        # persistent set each cycle, so the last message is authoritative.
        self._latest_walls = msg

    def _harvest_walls(self, ctx):
        node = ctx["node"]
        if not bool(ctx.get("object_id_wall_detection_enabled", True)):
            return

        msg = self._latest_walls
        if msg is None:
            node.get_logger().warn(
                f"[{self.name}] No walls received from the aggregator during the route; "
                f"ctx['verified_walls'] left empty."
            )
            ctx["verified_walls"] = []
            ctx["verified_wall_segments"] = []
            ctx["verified_walls_frame"] = ""
            return

        # By default keep only the lidar-verified (refined/pink) walls, which are
        # the ones the aggregator has confirmed against the point cloud.
        refined_only = bool(ctx.get("object_id_walls_refined_only", True))
        walls = []
        segments = []
        for w in msg.walls:
            if refined_only and not w.refined:
                continue
            start = (w.start.x, w.start.y, w.start.z)
            end = (w.end.x, w.end.y, w.end.z)
            walls.append({
                "start": start,
                "end": end,
                "normal": (w.normal.x, w.normal.y, w.normal.z),
                "d": float(w.d),
                "length": float(w.length),
                "height": float(w.height),
                "z_min": float(w.z_min),
                "z_max": float(w.z_max),
                "confidence": float(w.confidence),
                "inliers": int(w.inliers),
                "refined": bool(w.refined),
                "openings": [(p.x, p.y, p.z) for p in w.openings],
            })
            segments.append((start, end))

        # Rich per-wall records for states that want normals/height/confidence,
        # plus a plain endpoint-pair list matching the shape the downstream wall
        # states already consume (predefined walls / ctx['detected_walls']).
        ctx["verified_walls"] = walls
        ctx["verified_wall_segments"] = segments
        ctx["verified_walls_frame"] = msg.header.frame_id
        node.get_logger().info(
            f"[{self.name}] Harvested {len(walls)} "
            f"{'refined' if refined_only else 'total'} wall(s) into ctx['verified_walls'] "
            f"(frame '{msg.header.frame_id}', {len(msg.walls)} published by the aggregator)."
        )

    def _stop_wall_detection(self, ctx):
        node = ctx.get("node")
        if self._wall_sub is not None:
            try:
                node.destroy_subscription(self._wall_sub)
            except Exception:
                pass
            self._wall_sub = None
        # Only sweep/confirm if we actually launched it this run.
        if "wall_detection" not in ctx.get("_procs", {}):
            return
        stop_proc(
            ctx, "wall_detection", timeout=10.0,
            force_kill_patterns=WALL_DETECTION_PATTERNS,
        )
        # Make sure no detector/aggregator survives into the next state (a lingering
        # aggregator would collide with a future run's instance).
        if not wait_processes_gone(WALL_DETECTION_PATTERNS, timeout=5.0, node=node):
            for pattern in WALL_DETECTION_PATTERNS:
                try:
                    subprocess.run(["pkill", "-9", "-f", pattern], timeout=2, stderr=subprocess.DEVNULL)
                except Exception:
                    pass

    # ------------------------------------------------------------------
    # Legacy mock mode
    # ------------------------------------------------------------------
    def _start_mock_object_id(self, ctx):
        node = ctx["node"]
        node.get_logger().info(f"[{self.name}] Mock mode: calling /object_id_sim")
        self.client = node.create_client(SetBool, "/object_id_sim")
        request = SetBool.Request()
        request.data = True
        if not self.client.wait_for_service(timeout_sec=2.0):
            node.get_logger().error(f"[{self.name}] Service /object_id_sim not available.")
            ctx["error_triggered"] = True
            self.phase = "error"
            return
        self.future = self.client.call_async(request)
        self.phase = "mock_waiting"

    def _run_mock_object_id(self, ctx):
        node = ctx["node"]
        if self.future is None:
            return
        if self.future.done():
            result = self.future.result()
            if result and result.success:
                node.get_logger().info(f"[{self.name}] Mock ObjectID completed correctly.")
                ctx["object_id_ready"] = True
                ctx["object_id_data"] = ctx.get("walls_data")
                self.phase = "done"
            else:
                node.get_logger().error(f"[{self.name}] Error while computing mock ObjectID.")
                ctx["error_triggered"] = True
                self.phase = "error"
            self.future = None

    # ------------------------------------------------------------------
    # Grid subscriptions
    # ------------------------------------------------------------------
    def _ensure_grid_subscriptions(self, ctx):
        node = ctx["node"]
        costmap_topic = ctx.get("object_id_costmap_topic", "/global_costmap/costmap")
        map_topic = ctx.get("object_id_map_topic", "/map")

        if self.costmap_sub is None:
            costmap_qos = QoSProfile(depth=1)
            costmap_qos.reliability = ReliabilityPolicy.RELIABLE
            costmap_qos.durability = DurabilityPolicy.VOLATILE
            self.costmap_sub = node.create_subscription(
                OccupancyGrid, costmap_topic, self._costmap_callback, costmap_qos
            )

        if self.map_sub is None:
            map_qos = QoSProfile(depth=1)
            map_qos.reliability = ReliabilityPolicy.RELIABLE
            map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.map_sub = node.create_subscription(
                OccupancyGrid, map_topic, self._map_callback, map_qos
            )

    def _costmap_callback(self, msg):
        self.latest_costmap = msg

    def _map_callback(self, msg):
        self.latest_map = msg

    def _select_grid_for_planning(self, ctx) -> Tuple[Optional[OccupancyGrid], Optional[str]]:
        node = ctx["node"]
        costmap_timeout = float(ctx.get("object_id_costmap_wait_timeout", 20.0))
        allow_map_fallback = bool(ctx.get("object_id_allow_map_fallback", True))

        if self.latest_costmap is not None:
            return self.latest_costmap, str(ctx.get("object_id_costmap_topic", "/global_costmap/costmap"))

        elapsed = time.time() - float(self.grid_wait_start or time.time())
        if elapsed < costmap_timeout:
            if int(elapsed) in {0, 3, 6, 9}:
                node.get_logger().info(
                    f"[{self.name}] Waiting for inflated global costmap "
                    f"({elapsed:.1f}/{costmap_timeout:.1f}s)..."
                )
            return None, None

        if allow_map_fallback and self.latest_map is not None:
            node.get_logger().warn(
                f"[{self.name}] Costmap not received after {costmap_timeout:.1f}s. "
                f"Falling back to /map (no inflation; lanes stay further from walls)."
            )
            return self.latest_map, str(ctx.get("object_id_map_topic", "/map"))

        if int(elapsed) % 5 == 0:
            node.get_logger().warn(f"[{self.name}] Still waiting for costmap/map grid...")
        return None, None

    @staticmethod
    def _grid_contains(grid: OccupancyGrid, x: float, y: float) -> bool:
        info = grid.info
        ox, oy = info.origin.position.x, info.origin.position.y
        return (ox <= x < ox + info.width * info.resolution
                and oy <= y < oy + info.height * info.resolution)

    @staticmethod
    def _grid_extent(grid: OccupancyGrid) -> str:
        info = grid.info
        ox, oy = info.origin.position.x, info.origin.position.y
        return (f"{info.width}x{info.height} covering x [{ox:.2f}, "
                f"{ox + info.width * info.resolution:.2f}], y [{oy:.2f}, "
                f"{oy + info.height * info.resolution:.2f}]")

    def _robot_map_xy(self, ctx) -> Optional[Tuple[float, float]]:
        """The robot in the map frame: the fresh localization fix, else TF."""
        loc = ctx.get(FIX_KEY)
        max_age = float(ctx.get("object_id_localization_max_age", 60.0))
        if loc is not None and time.time() - loc["stamp"] <= max_age:
            return float(loc["x"]), float(loc["y"])
        return self._get_current_robot_xy(ctx)

    def _grid_covering_robot(self, ctx) -> Tuple[Optional[OccupancyGrid], Optional[str]]:
        """The newest grid that contains the robot, once localized.

        Nav2 publishes the global costmap at its default 5x5 m, origin (0, 0)
        until the static layer has /map; a route planned on that is empty when
        the robot is outside it (2026-11-13 12:23: robot at (-1.57, -2.99), "No
        perimeter route generated" twice -> Error). So: the latest costmap if it
        contains the robot; after object_id_costmap_wait_timeout, /map if that
        does; after object_id_grid_cover_timeout_s, an error naming both.
        """
        node = ctx["node"]
        costmap_topic = str(ctx.get("object_id_costmap_topic", "/global_costmap/costmap"))
        map_topic = str(ctx.get("object_id_map_topic", "/map"))
        xy = self._grid_select_xy

        if xy is None:
            # Nothing to check against; plan as before.
            if self.latest_costmap is not None:
                return self.latest_costmap, costmap_topic
            return self._select_grid_for_planning(ctx)

        x, y = xy
        if self.latest_costmap is not None and self._grid_contains(self.latest_costmap, x, y):
            return self.latest_costmap, costmap_topic

        elapsed = time.time() - float(self._grid_select_start or time.time())
        costmap_timeout = float(ctx.get("object_id_costmap_wait_timeout", 20.0))
        allow_map_fallback = bool(ctx.get("object_id_allow_map_fallback", True))
        if (elapsed >= costmap_timeout and allow_map_fallback
                and self.latest_map is not None and self._grid_contains(self.latest_map, x, y)):
            node.get_logger().warn(
                f"[{self.name}] The global costmap still does not contain the robot "
                f"after {costmap_timeout:.0f}s; planning on {map_topic} instead "
                f"(no inflation; lanes stay further from walls)."
            )
            return self.latest_map, map_topic

        costmap_desc = (self._grid_extent(self.latest_costmap)
                        if self.latest_costmap is not None else "none received")
        if not self._grid_select_logged:
            node.get_logger().warn(
                f"[{self.name}] Robot at ({x:.2f}, {y:.2f}) is outside the global "
                f"costmap ({costmap_desc}); waiting for it to take in /map..."
            )
            self._grid_select_logged = True

        give_up = float(ctx.get("object_id_grid_cover_timeout_s", 60.0))
        if elapsed < give_up:
            return None, None

        map_desc = (self._grid_extent(self.latest_map)
                    if self.latest_map is not None else "none received")
        node.get_logger().error(
            f"[{self.name}] No grid contains the robot at ({x:.2f}, {y:.2f}) after "
            f"{give_up:.0f}s: costmap {costmap_desc}; {map_topic} {map_desc}. Is "
            f"rtabmap publishing the saved map, and is it the map the robot is in?"
        )
        ctx["error_triggered"] = True
        self.phase = "error"
        return None, None

    # ------------------------------------------------------------------
    # Sequential NavigateToPose execution (default, robust)
    # ------------------------------------------------------------------
    def _run_sequential_navigation(self, ctx):
        node = ctx["node"]
        waypoints = self.generated_waypoints
        total = len(waypoints)

        if self.wp_idx >= total:
            node.get_logger().info(
                f"[{self.name}] Coverage route completed "
                f"({self.nav_success_count}/{total} waypoints reached)."
            )
            self._finish_route(ctx)
            return

        if not self.nav_goal_sent:
            self._send_nav_to_pose_goal(ctx, waypoints[self.wp_idx])
            return

        if self.nav_done:
            reached = self.wp_idx + 1
            if self.nav_failed:
                node.get_logger().warn(
                    f"[{self.name}] Coverage: waypoint {reached}/{total} not reached; skipping it."
                )
            else:
                self.nav_success_count += 1
                node.get_logger().info(
                    f"[{self.name}] Coverage: reached waypoint {reached}/{total}, "
                    f"{total - reached} remaining."
                )
            self.wp_idx += 1
            self.nav_goal_sent = False
            self.nav_done = False
            self.nav_failed = False

    def _send_nav_to_pose_goal(self, ctx, pose: PoseStamped):
        node = ctx["node"]
        if self.nav_client is None:
            node.get_logger().error(f"[{self.name}] NavigateToPose client is missing.")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        self.nav_done = False
        self.nav_failed = False
        self.nav_goal_sent = True
        self._send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(
            lambda fut: self._nav_to_pose_response_callback(ctx, fut)
        )

    def _nav_to_pose_response_callback(self, ctx, future):
        node = ctx["node"]
        try:
            goal_handle = future.result()
        except Exception as e:
            node.get_logger().warn(f"[{self.name}] NavigateToPose goal request failed: {e}")
            self.nav_failed = True
            self.nav_done = True
            return

        if not goal_handle.accepted:
            node.get_logger().warn(f"[{self.name}] NavigateToPose goal rejected.")
            self.nav_failed = True
            self.nav_done = True
            return

        self._goal_handle = goal_handle
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(
            lambda fut: self._nav_to_pose_result_callback(ctx, fut)
        )

    def _nav_to_pose_result_callback(self, ctx, future):
        node = ctx["node"]
        try:
            status = int(future.result().status)
        except Exception as e:
            node.get_logger().warn(f"[{self.name}] NavigateToPose result failed: {e}")
            self.nav_failed = True
            self.nav_done = True
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.nav_failed = True
        self.nav_done = True

    # ------------------------------------------------------------------
    # Nav2 action execution (legacy NavigateThroughPoses, opt-in)
    # ------------------------------------------------------------------
    def _send_navigate_through_poses_goal(self, ctx, waypoints: Sequence[PoseStamped]):
        node = ctx["node"]
        if self.nav_client is None:
            node.get_logger().error(f"[{self.name}] NavigateThroughPoses client is missing.")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        now = node.get_clock().now().to_msg()
        for pose in waypoints:
            pose.header.stamp = now

        goal_msg = NavigateThroughPoses.Goal()
        if hasattr(goal_msg, "poses"):
            goal_msg.poses = list(waypoints)
        elif hasattr(goal_msg, "goals") and hasattr(goal_msg.goals, "poses"):
            goal_msg.goals.poses = list(waypoints)
        else:
            node.get_logger().error(
                f"[{self.name}] Unsupported NavigateThroughPoses goal layout in this Nav2 version."
            )
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        node.get_logger().info(f"[{self.name}] Sending NavigateThroughPoses goal with {len(waypoints)} poses.")
        self._send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=lambda feedback: self._navigation_feedback_callback(ctx, feedback),
        )
        self._send_goal_future.add_done_callback(lambda fut: self._navigation_goal_response_callback(ctx, fut))

    def _navigation_goal_response_callback(self, ctx, future):
        node = ctx["node"]
        try:
            goal_handle = future.result()
        except Exception as e:
            node.get_logger().error(f"[{self.name}] NavigateThroughPoses goal request failed: {e}")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        if not goal_handle.accepted:
            node.get_logger().error(f"[{self.name}] NavigateThroughPoses goal was rejected.")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        node.get_logger().info(f"[{self.name}] NavigateThroughPoses goal accepted.")
        self._goal_handle = goal_handle
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(lambda fut: self._navigation_result_callback(ctx, fut))

    def _navigation_feedback_callback(self, ctx, feedback_msg):
        node = ctx["node"]
        feedback = feedback_msg.feedback
        poses_remaining = getattr(feedback, "number_of_poses_remaining", None)
        distance_remaining = getattr(feedback, "distance_remaining", None)
        if poses_remaining is None:
            return

        # Feedback arrives continuously; only log when a waypoint is actually
        # reached, i.e. when the remaining-pose count drops.
        if self._last_poses_remaining is not None and poses_remaining >= self._last_poses_remaining:
            return
        self._last_poses_remaining = poses_remaining

        if distance_remaining is not None:
            node.get_logger().info(
                f"[{self.name}] Coverage: {poses_remaining} poses remaining, "
                f"{distance_remaining:.2f} m remaining."
            )
        else:
            node.get_logger().info(
                f"[{self.name}] Coverage: {poses_remaining} poses remaining."
            )

    def _navigation_result_callback(self, ctx, future):
        node = ctx["node"]
        try:
            result_msg = future.result()
            status = int(result_msg.status)
        except Exception as e:
            node.get_logger().error(f"[{self.name}] NavigateThroughPoses result failed: {e}")
            ctx["error_triggered"] = True
            self.phase = "error"
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().info(f"[{self.name}] Coverage route completed successfully.")
            self._finish_route(ctx)
        else:
            node.get_logger().error(f"[{self.name}] Coverage navigation failed with status {status}.")
            ctx["error_triggered"] = True
            self.phase = "error"

    # ------------------------------------------------------------------
    # RViz markers
    # ------------------------------------------------------------------
    def _ensure_marker_publisher(self, ctx):
        node = ctx["node"]
        if self.marker_pub is None:
            marker_qos = QoSProfile(depth=1)
            marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.marker_pub = node.create_publisher(
                MarkerArray, "/object_id/coverage_markers", marker_qos
            )

    def _clear_markers(self, ctx):
        if self.marker_pub is None:
            return
        marker = Marker()
        marker.action = Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[marker]))

    def _publish_plan_markers(self, ctx, waypoints: Sequence[PoseStamped]):
        node = ctx["node"]
        if self.marker_pub is None:
            return

        markers = []
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        markers.append(delete_marker)

        frame_id = "map"
        stamp = node.get_clock().now().to_msg()

        # Route line through the ordered waypoints.
        route_marker = Marker()
        route_marker.header.frame_id = frame_id
        route_marker.header.stamp = stamp
        route_marker.ns = "object_id_route"
        route_marker.id = 1
        route_marker.type = Marker.LINE_STRIP
        route_marker.action = Marker.ADD
        route_marker.scale.x = 0.05
        route_marker.color.r = 0.0
        route_marker.color.g = 1.0
        route_marker.color.b = 0.2
        route_marker.color.a = 0.9
        route_marker.pose.orientation.w = 1.0
        for pose in waypoints:
            route_marker.points.append(Point(x=pose.pose.position.x, y=pose.pose.position.y, z=0.05))
        markers.append(route_marker)

        # Waypoint spheres.
        waypoint_marker = Marker()
        waypoint_marker.header.frame_id = frame_id
        waypoint_marker.header.stamp = stamp
        waypoint_marker.ns = "object_id_waypoints"
        waypoint_marker.id = 0
        waypoint_marker.type = Marker.SPHERE_LIST
        waypoint_marker.action = Marker.ADD
        waypoint_marker.scale.x = 0.16
        waypoint_marker.scale.y = 0.16
        waypoint_marker.scale.z = 0.16
        waypoint_marker.color.r = 0.1
        waypoint_marker.color.g = 0.8
        waypoint_marker.color.b = 1.0
        waypoint_marker.color.a = 0.95
        waypoint_marker.pose.orientation.w = 1.0
        for pose in waypoints:
            waypoint_marker.points.append(Point(x=pose.pose.position.x, y=pose.pose.position.y, z=0.08))
        markers.append(waypoint_marker)

        # Heading arrows (the yellow ones) show the base yaw at each goal. Off by
        # default; enable with object_id_show_heading_arrows:=True.
        show_arrows = bool(ctx.get("object_id_show_heading_arrows", False))

        # Orientation arrows and numeric labels.
        for idx, pose in enumerate(waypoints):
            if show_arrows:
                yaw = self._yaw_from_quaternion(pose.pose.orientation)
                arrow = Marker()
                arrow.header.frame_id = frame_id
                arrow.header.stamp = stamp
                arrow.ns = "object_id_yaw"
                arrow.id = 1000 + idx
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.scale.x = 0.4
                arrow.scale.y = 0.06
                arrow.scale.z = 0.06
                arrow.color.r = 1.0
                arrow.color.g = 0.7
                arrow.color.b = 0.1
                arrow.color.a = 0.95
                arrow.pose.orientation.w = 1.0
                start = Point(x=pose.pose.position.x, y=pose.pose.position.y, z=0.12)
                end = Point(
                    x=pose.pose.position.x + 0.4 * math.cos(yaw),
                    y=pose.pose.position.y + 0.4 * math.sin(yaw),
                    z=0.12,
                )
                arrow.points = [start, end]
                markers.append(arrow)

            text = Marker()
            text.header.frame_id = frame_id
            text.header.stamp = stamp
            text.ns = "object_id_labels"
            text.id = 2000 + idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = pose.pose.position.x
            text.pose.position.y = pose.pose.position.y
            text.pose.position.z = 0.4
            text.pose.orientation.w = 1.0
            text.scale.z = 0.2
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 0.95
            text.text = str(idx + 1)
            markers.append(text)

        self.marker_pub.publish(MarkerArray(markers=markers))
        node.get_logger().info(
            f"[{self.name}] Published coverage markers on /object_id/coverage_markers."
        )

    # ------------------------------------------------------------------
    # Geometry / transforms
    # ------------------------------------------------------------------
    def _get_current_robot_xy(self, ctx) -> Optional[Tuple[float, float]]:
        tf_buffer = ctx.get("tf_buffer")
        if tf_buffer is None:
            return None
        for base_frame in ("base_link", "base_footprint", "turret_footprint", "base", "chassis"):
            try:
                if tf_buffer.can_transform("map", base_frame, rclpy.time.Time(), Duration(seconds=0.2)):
                    tf = tf_buffer.lookup_transform("map", base_frame, rclpy.time.Time(), Duration(seconds=0.5))
                    return float(tf.transform.translation.x), float(tf.transform.translation.y)
            except Exception:
                continue
        return None

    def _make_pose_stamped(self, ctx, x: float, y: float, yaw: float) -> PoseStamped:
        node = ctx["node"]
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    @staticmethod
    def _heading_to(x: float, y: float, target: Optional[Tuple[float, float]]) -> float:
        if target is None:
            return 0.0
        return math.atan2(target[1] - y, target[0] - x)

    def _yaw_from_quaternion(self, q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)
