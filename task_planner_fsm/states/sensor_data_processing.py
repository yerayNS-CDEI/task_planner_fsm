"""Turn what the scan states recorded into results, and decide about POKEYE.

Runs as a small phase machine rather than one blocking pass, because the
tenants have very different shapes and costs:

    hyperspectral -> hsi_classify -> gpr -> global_json -> decision -> [external] -> done

``hyperspectral`` is the reflectance pass over the sweep's raw record, pumped a
batch per tick (thousands of samples, cheap each); it is skipped unless the
camera was enabled for the sweep (``hyperspectral_enabled``), so a mission run
without it never re-publishes an older session's spectra. ``hsi_classify`` runs the
DISCOVER material classifier (Benjamin v2, a 1D-CNN) over that reflectance --
one call over the whole session, seconds -- in a background thread. ``gpr``
runs the delivered hyperbola and line segmentation over whatever GP8800
exports have reached ``data/raw/gpr/incoming`` (Mask R-CNN: ~20 s a line on
the Jetson's GPU), also in a background thread. ``global_json`` writes the
GPR + hyperspectral part of the global JSON for Tecnalia, one element per
wall, with the robot's coordinates filled in. ``decision`` applies the sensor
team's POKEYE policy wall by wall, with that wall's GPR hyperbolae, clusters
the requests into a handful of drill targets for the wall just scanned, and
drops any target the GPR does not allow (a hyperbola forbids drilling where
it is, and nothing may be drilled where no GPR line was scanned). ``external`` is the old
/sensor_data_processing mock, kept only for simulation runs with no sensor data
so the FSM still exercises SendDataToPokeye there.

Keeping every phase inside run() is what makes each tick bounded: the FSM
keeps ticking, the RViz panel gets live progress, and neither a wedged service
nor a five-minute model can freeze the state machine.

Every sensor phase is non-fatal. The raw records are on disk and can be
re-processed offline (``ros2 run task_planner_fsm process_sensor_session``);
losing a report is recoverable, losing the wall is not. Only the mock service
path still raises Error, as it always did.
"""

import os
import time

from example_interfaces.srv import SetBool

from ..sensors import VendorUnavailable, global_json, gpr, hsi, no_drill, paths, pokeye
from ..sensors.background_job import BackgroundJob
from ..state import State
from ..utils import hyperspectral_processing as hp


def sim_mock_targets(ctx):
    """One POKEYE target in the middle of the wall just scanned, at its middle
    scan line, for simulation runs on the mock path (no sensor data). Reason
    ``SIM_MOCK``, so it is never mistaken for a real request. Empty if the wall
    is unknown."""
    walls = ctx.get("walls_data") or []
    idx = ctx.get("current_wall_index")
    try:
        wall = walls[int(idx)]
        p1, p2 = wall["original"]
    except (TypeError, ValueError, IndexError, KeyError):
        return []
    zs = list(wall.get("scan_lines_z") or [1.0])
    z = float(zs[len(zs) // 2])
    return [{
        "wall_index": int(idx),
        "frame_id": "map",
        "target_id": f"w{int(idx):02d}_sim01",
        "position": [round((float(p1[0]) + float(p2[0])) / 2.0, 4),
                     round((float(p1[1]) + float(p2[1])) / 2.0, 4), round(z, 4)],
        "n_samples": 0,
        "reason": "SIM_MOCK",
        "requested_action": pokeye.REQUESTED_ACTION,
    }]


class SensorDataProcessing(State):
    # Samples processed per tick in the reflectance pass. Small enough that a
    # tick stays well inside the FSM period, large enough that a few thousand
    # samples do not take minutes of ticking.
    HYPERSPECTRAL_BATCH = 25

    PHASES = ("hyperspectral", "hsi_classify", "gpr", "global_json", "decision",
              "external", "done")

    def __init__(self, name):
        super().__init__(name)
        self.client = None
        self.future = None
        self._phase = "hyperspectral"
        self._processor = None
        self._job = None
        self._gpr_wait_started = None
        self._hsi = None            # result of sensors.hsi.classify_session
        self._gpr = None            # result of sensors.gpr.process_incoming

    # ------------------------------------------------------------------
    # State protocol
    # ------------------------------------------------------------------
    def on_enter(self, ctx):
        node = ctx["node"]
        ctx["data_processed"] = False
        ctx["drilling_required"] = False
        ctx["error_triggered"] = False
        ctx["pokeye_targets"] = []
        ctx["pokeye_blocked_targets"] = []
        ctx["pokeye_no_drill_zones"] = []
        ctx["pokeye_scanned_lines"] = []
        self.future = None
        self._processor = None
        self._job = None
        self._gpr_wait_started = None
        self._hsi = None
        self._gpr = None
        self._phase = "hyperspectral"
        ctx["sensor_results_dir"] = str(paths.processed_dir(ctx))
        node.get_logger().info(
            f"[{self.name}] Processing recorded sensor data "
            f"(results in {ctx['sensor_results_dir']})."
        )

    def run(self, ctx):
        handler = getattr(self, f"_run_{self._phase}", None)
        if handler is not None:
            handler(ctx)

    def check_transition(self, ctx):
        if ctx.get("error_triggered"):
            return "Error"
        if not ctx.get("data_processed"):
            return None
        if ctx.get("drilling_required"):
            return "SendDataToPokeye"
        return "ArmFolding"

    def on_exit(self, ctx):
        # A pass abandoned mid-way (an error transition, say) must not leave its
        # half-written CSV behind: close() drops the temporary file and keeps
        # whatever report was already on disk.
        if self._processor is not None:
            self._processor.close()
            self._processor = None
        if self._job is not None and not self._job.done:
            # A thread cannot be killed; it is a daemon and finishes on its own
            # with its files intact. Just stop listening to it.
            ctx["node"].get_logger().warn(
                f"[{self.name}] leaving with the {self._job.name} job still "
                f"running; its output will land on disk but not in ctx."
            )
        self._job = None

    def _advance(self, ctx, next_phase):
        self._phase = next_phase

    # ------------------------------------------------------------------
    # Phase 1: reflectance
    # ------------------------------------------------------------------
    def _hyperspectral_processing_enabled(self, ctx):
        """Whether the hyperspectral record is processed at all.

        The counterpart of ``gpr_processing_enabled``: both default to their
        capture flag (here ``hyperspectral_enabled``, off) instead of to True.
        This phase processes whatever session directory ctx points at. With the
        camera off that can only be an older session -- a bench run from a
        previous day -- whose reflectance and material labels would then be
        published as if this mission had just measured them.

        An explicit ``hyperspectral_processing_enabled`` wins, which is how a
        deliberate re-processing run (``--initial-state SensorDataProcessing``,
        see fsm_node._bootstrap_sensor_processing) processes a recorded session
        with the camera long gone.
        """
        explicit = ctx.get("hyperspectral_processing_enabled")
        if explicit is not None:
            return bool(explicit)
        return bool(ctx.get("hyperspectral_enabled", False))

    def _run_hyperspectral(self, ctx):
        """Turn the sweep's raw spectra into reflectance and coverage metrics.

        The second half of the collect/process split: ScanWall recorded raw GSM
        counts and the session's GDS/GRF while the robot moved, and everything
        produced here is a pure function of that record. Nothing touches the
        camera, so a camera since switched off -- or a mission re-processed
        days later -- both work.

        Material labels are NOT assigned here any more. The per-sample service
        round trip to arm_control's ml_inference_node is gone; the DISCOVER
        classifier runs over the finished reflectance.csv in the next phase.
        """
        node = ctx["node"]
        if not self._hyperspectral_processing_enabled(ctx):
            node.get_logger().info(
                f"[{self.name}] hyperspectral disabled; skipping reflectance and "
                f"material classification (no camera on this run, so any record on "
                f"disk is from an earlier one)."
            )
            self._advance(ctx, "gpr")
            return
        session_dir = ctx.get("hyperspectral_session_dir")
        if not session_dir:
            self._advance(ctx, "gpr")          # sampling was disabled, or no sweep ran
            return
        session_dir = os.path.expanduser(str(session_dir))

        if self._processor is None:
            try:
                self._processor = hp.SessionProcessor(
                    session_dir, predict_fn=None, logger=node.get_logger())
            except Exception as exc:            # noqa: BLE001
                node.get_logger().error(
                    f"[{self.name}] hyperspectral processing could not start: "
                    f"{exc}. The raw record in {session_dir} is intact and can "
                    f"be re-processed."
                )
                ctx["hyperspectral_processed"] = False
                self._advance(ctx, "gpr")
                return
            node.get_logger().info(
                f"[{self.name}] processing {self._processor.total} hyperspectral "
                f"samples from {session_dir}"
            )

        self.set_activity(
            ctx,
            f"Computing reflectance "
            f"({self._processor.processed}/{self._processor.total})",
            progress_current=self._processor.processed,
            progress_total=max(1, self._processor.total),
        )

        batch = int(ctx.get("hyperspectral_batch_size", self.HYPERSPECTRAL_BATCH))
        try:
            self._processor.step(budget=max(1, batch))
        except Exception as exc:                # noqa: BLE001
            node.get_logger().error(
                f"[{self.name}] hyperspectral processing failed: {exc}. The raw "
                f"record in {session_dir} is intact and can be re-processed."
            )
            self._processor.close()
            self._processor = None
            ctx["hyperspectral_processed"] = False
            self._advance(ctx, "gpr")
            return

        if not self._processor.done:
            return                              # more batches on later ticks

        try:
            result = self._processor.finish()
        except Exception as exc:                # noqa: BLE001
            node.get_logger().error(
                f"[{self.name}] could not write the hyperspectral report: {exc}")
            self._processor.close()
            self._processor = None
            ctx["hyperspectral_processed"] = False
            self._advance(ctx, "gpr")
            return
        self._processor = None
        self._publish_hyperspectral(ctx, result)
        self._advance(ctx, "hsi_classify")

    def _publish_hyperspectral(self, ctx, result):
        """Record the outcome in ctx and log the per-wall coverage summary."""
        node = ctx["node"]
        metrics = result["metrics"]
        ctx["hyperspectral_processed"] = True
        ctx["hyperspectral_reflectance_csv"] = result["reflectance_csv"]
        ctx["hyperspectral_metrics_json"] = result["metrics_json"]
        ctx["hyperspectral_totals"] = metrics.totals()

        node.get_logger().info(f"[{self.name}] {metrics.summary_line('mission')}")
        for wall, totals in sorted(metrics.walls().items()):
            node.get_logger().info(
                f"[{self.name}]   wall {wall}: "
                f"{totals['triggered']} points triggered, "
                f"{totals['captured']} captured, "
                f"{totals['capture_failed']} capture failures, "
                f"{totals['skipped']} skipped, "
                f"{totals[hp.ACCEPTED]} accepted, "
                f"{totals['rejected']} rejected "
                f"(yield {totals['yield'] * 100.0:.0f}%)"
            )
        reasons = metrics.reject_reasons()
        if reasons:
            node.get_logger().info(
                f"[{self.name}]   rejections: "
                + ", ".join(f"{k} x{v}" for k, v in reasons.items())
            )
        node.get_logger().info(
            f"[{self.name}] hyperspectral report: {result['reflectance_csv']}")

    # ------------------------------------------------------------------
    # Phase 2: material classification (DISCOVER HSI pipeline)
    # ------------------------------------------------------------------
    def _run_hsi_classify(self, ctx):
        """Classify every spectrum of the session with Benjamin's classifier.

        One call over the whole reflectance.csv, in a background thread: the
        model is loaded once and batched, so the whole session costs seconds
        -- but seconds we still do not spend inside a tick.

        The whole session, not just this wall, because the record spans the
        mission and the classifier is cheap; the decision phase then narrows to
        the wall just scanned.
        """
        node = ctx["node"]
        if self._job is None:
            session_dir = ctx.get("hyperspectral_session_dir")
            if (not self._hyperspectral_processing_enabled(ctx)
                    or not session_dir or not ctx.get("hyperspectral_processed")):
                self._advance(ctx, "gpr")
                return
            model = paths.hsi_model_path(ctx)
            if not model.is_file():
                node.get_logger().error(
                    f"[{self.name}] HSI classifier not found at {model}; skipping "
                    f"material classification (see models/README.md)."
                )
                self._advance(ctx, "gpr")
                return
            node.get_logger().info(f"[{self.name}] classifying materials with {model.name}")
            self._job = BackgroundJob(
                hsi.classify_session,
                os.path.expanduser(str(session_dir)),
                paths.hsi_results_dir(ctx),
                model,
                confidence_threshold=float(
                    ctx.get("hsi_confidence_threshold", hsi.DEFAULT_CONFIDENCE_THRESHOLD)),
                logger=node.get_logger(),
                device=str(ctx.get("hsi_device", hsi.DEFAULT_DEVICE)),
                name="hsi-classify",
            )

        self.set_activity(
            ctx, f"Classifying materials ({self._job.elapsed_s:.0f} s)")
        if not self._job.done:
            return

        job, self._job = self._job, None
        if job.failed:
            level = "warn" if isinstance(job.error, VendorUnavailable) else "error"
            getattr(node.get_logger(), level)(
                f"[{self.name}] material classification skipped: {job.error}")
            if level == "error":
                node.get_logger().debug(job.traceback)
            self._advance(ctx, "gpr")
            return

        self._hsi = job.result
        ctx["hsi_result_json"] = self._hsi["hsi_result_json"]
        ctx["hsi_samples_csv"] = self._hsi["samples_csv"]
        ctx["hsi_samples"] = self._hsi["samples"]
        node.get_logger().info(
            f"[{self.name}] classified {self._hsi['n_classified']} spectra in "
            f"{job.elapsed_s:.1f} s (threshold {self._hsi['confidence_threshold']:.2f})"
        )
        for wall, bucket in sorted(self._hsi["by_wall"].items(),
                                   key=lambda kv: (kv[0] is None, kv[0])):
            node.get_logger().info(f"[{self.name}]   {hsi.describe_wall(wall, bucket)}")
        self._advance(ctx, "gpr")

    # ------------------------------------------------------------------
    # Phase 3: GPR
    # ------------------------------------------------------------------
    def _gpr_processing_enabled(self, ctx):
        """Whether the GPR exports are processed at all.

        Defaults to the capture flag (``gpr_enabled``, on for the real robot,
        off in sim -- as ``GprSweep.enabled``), as the hyperspectral phase
        defaults to ``hyperspectral_enabled``: on 2026-10-22 a mission with the
        probe off processed a 2026-09-17 export from the shared inbox and tied
        it to that day's w00_l00_s00. An explicit ``gpr_processing_enabled``
        wins (fsm_node._bootstrap_sensor_processing sets it for re-processing).
        """
        explicit = ctx.get("gpr_processing_enabled")
        if explicit is not None:
            return bool(explicit)
        return bool(ctx.get("gpr_enabled", not bool(ctx.get("sim", False))))

    def _run_gpr(self, ctx):
        """Run the hyperbola and line pipelines over new GP8800 exports.

        The traces never enter ROS: ScanWall starts and stops the line, pulls
        the export off the app and unpacks it into the session's own
        ``incoming/`` (see ``ScanWall._gpr_export``). Exports can also be
        copied by hand into the shared ``data/raw/gpr/incoming``, but that is
        read (after the session's folder) only when ``gpr_read_shared_inbox``
        is set, as a re-processing run sets it: line names repeat every
        mission, so in a live one an old hand-copied ``w00_l00_s00`` would be
        tied to today's line. This phase waits at most
        ``gpr_wait_timeout_s`` (default 0: process what is already there) and
        never blocks the mission on a file that may not come.

        Per v2 policy GPR still does not vote on whether POKEYE is needed.
        What it does produce is a veto: each hyperbola becomes a NO_DRILL
        position, built by the POKEYE package inside ``gpr.process_scan`` while
        the scanned line's endpoints are still at hand, and applied to the
        targets in the decision phase.
        """
        node = ctx["node"]
        if not self._gpr_processing_enabled(ctx):
            self._advance(ctx, "global_json")
            return

        if self._job is None:
            incoming = paths.gpr_incoming_dirs(ctx)   # own session first, then the shared inbox
            if not bool(ctx.get("gpr_read_shared_inbox", False)):
                incoming = incoming[:1]
            out_dir = paths.gpr_results_dir(ctx)
            pending = gpr.pending_files(incoming, out_dir)
            if not pending:
                timeout = float(ctx.get("gpr_wait_timeout_s", 0.0))
                if self._gpr_wait_started is None:
                    self._gpr_wait_started = time.monotonic()
                waited = time.monotonic() - self._gpr_wait_started
                if waited < timeout:
                    self.set_activity(
                        ctx, f"Waiting for GPR exports in {incoming[0]} ({waited:.0f}/{timeout:.0f} s)")
                    return
                node.get_logger().info(
                    f"[{self.name}] no new GPR exports in "
                    f"{' or '.join(str(d) for d in incoming)}; skipping GPR processing.")
                self._advance(ctx, "global_json")
                return

            weights = paths.gpr_weights_path(ctx)
            run_hyp = bool(ctx.get("gpr_run_hyperbolae", True))
            if run_hyp and not weights.is_file():
                node.get_logger().warn(
                    f"[{self.name}] GPR weights not found at {weights}; running the "
                    f"line pipeline only (see models/README.md).")
                run_hyp = False
            if len(incoming) > 1:
                source = (f"{sum(f['sgy'].startswith(str(incoming[0])) for f in pending)} from "
                          f"this session, the rest from the shared inbox {incoming[1]}")
            else:
                source = f"this session's own, in {incoming[0]}"
            node.get_logger().info(
                f"[{self.name}] processing {len(pending)} GPR export(s) ({source})")
            self._job = BackgroundJob(
                gpr.process_incoming,
                incoming,
                paths.gpr_manifest_path(ctx),
                out_dir,
                weights,
                logger=node.get_logger(),
                run_hyperbolae=run_hyp,
                run_lines=bool(ctx.get("gpr_run_lines", True)),
                name="gpr-process",
            )

        self.set_activity(ctx, f"Processing GPR scans ({self._job.elapsed_s:.0f} s)")
        if not self._job.done:
            return

        job, self._job = self._job, None
        if job.failed:
            level = "warn" if isinstance(job.error, VendorUnavailable) else "error"
            getattr(node.get_logger(), level)(
                f"[{self.name}] GPR processing skipped: {job.error}")
            if level == "error":
                node.get_logger().debug(job.traceback)
            self._advance(ctx, "global_json")
            return

        self._gpr = job.result
        ctx["gpr_results"] = self._gpr
        ctx["gpr_summary_json"] = self._gpr["summary_json"]
        node.get_logger().info(
            f"[{self.name}] GPR: {self._gpr['n_new']} scan(s) processed in "
            f"{job.elapsed_s:.0f} s, {self._gpr['n_associated']} tied to a scanned "
            f"line, {self._gpr['n_hyperbolae']} hyperbolae, {self._gpr['n_lines']} "
            f"lines, {self._gpr['n_failed']} failed, "
            f"{self._gpr.get('n_no_drill', 0)} NO_DRILL position(s)"
        )
        for entry in self._gpr["entries"]:
            node.get_logger().info(f"[{self.name}]   {gpr.describe_entry(entry)}")
        self._advance(ctx, "global_json")

    # ------------------------------------------------------------------
    # Phase 4: the global JSON for Tecnalia
    # ------------------------------------------------------------------
    def _run_global_json(self, ctx):
        """Write ``gpr_hyperspectral.json`` at the session root.

        From the cumulative GPR summary and this pass's classification, so it
        always covers the whole mission so far. Only JSON is read and written
        -- milliseconds, so it runs inside the tick. Non-fatal like every
        sensor phase: the inputs stay on disk and ``process_sensor_session``
        rebuilds it offline.
        """
        node = ctx["node"]
        gpr_results = gpr.load_summary(paths.gpr_results_dir(ctx)) or self._gpr
        if not gpr_results and not (self._hsi and self._hsi.get("samples")):
            self._advance(ctx, "decision")
            return
        try:
            stats = global_json.build_document(
                paths.global_json_path(ctx), gpr_results=gpr_results, hsi=self._hsi)
        except VendorUnavailable as exc:
            node.get_logger().warn(f"[{self.name}] global JSON skipped: {exc}")
        except Exception as exc:                # noqa: BLE001
            node.get_logger().error(f"[{self.name}] global JSON failed: {exc}")
        else:
            ctx["global_json_path"] = stats["path"]
            node.get_logger().info(
                f"[{self.name}] global JSON {stats['path']}: {global_json.describe(stats)}")
        self._advance(ctx, "decision")

    # ------------------------------------------------------------------
    # Phase 5: the POKEYE decision
    # ------------------------------------------------------------------
    def _use_mock(self, ctx):
        """Whether the legacy /sensor_data_processing service decides instead.

        Explicit ``sensor_processing_mock`` wins. Otherwise only a simulation run
        with nothing classified falls back to it, so Gazebo keeps walking the
        full SendDataToPokeye cycle exactly as before.
        """
        explicit = ctx.get("sensor_processing_mock")
        if explicit is not None:
            return bool(explicit)
        return bool(ctx.get("sim", False)) and not (self._hsi and self._hsi["samples"])

    def _drilling_constraints(self, ctx):
        """What GPR allows on this wall. ``(zones, lines, stats, ok)``.

        Two outputs because the rule has two sides: ``zones`` are the places a
        hyperbola forbids, ``lines`` are the only places that were scanned at
        all and so the only places a drill may go.

        Read back from the session's cumulative ``gpr_summary.json`` rather than
        from this pass alone, so a wall whose exports arrived during an earlier
        pass -- or a pass that processed nothing new -- still knows about its
        own hyperbolae.

        ``ok`` is False only if the constraints could not be read at all. That
        is deliberately not the same as "no zones": a veto we failed to compute
        must stop the drilling, not wave it through.
        """
        node = ctx["node"]
        wall_index = ctx.get("current_wall_index")
        tolerance = no_drill.tolerance_from_ctx(ctx)
        try:
            results = gpr.load_summary(paths.gpr_results_dir(ctx)) or self._gpr
            zones, stats = no_drill.zones_from_gpr(
                results, tolerance_m=tolerance, wall_index=wall_index)
            lines, line_stats = no_drill.scanned_lines_from_gpr(results, wall_index=wall_index)
        except Exception as exc:                # noqa: BLE001
            node.get_logger().error(
                f"[{self.name}] GPR drilling constraints could not be read ({exc}); "
                f"refusing to drill this wall rather than drilling unconstrained.")
            return [], [], {"error": str(exc)}, False

        stats.update(line_stats)
        stats["line_tolerance_m"] = no_drill.line_tolerance_from_ctx(ctx)
        ctx["pokeye_no_drill_zones"] = zones
        ctx["pokeye_scanned_lines"] = lines
        ctx["pokeye_no_drill_stats"] = stats
        if stats["n_no_drill_positions"] or stats["n_invalid"]:
            node.get_logger().info(
                f"[{self.name}] GPR NO_DRILL: {stats['n_no_drill_positions']} position(s) "
                f"from {stats['n_scans_with_constraints']} scan(s) -> {stats['n_zones']} "
                f"zone(s) of r={tolerance:.2f} m: {no_drill.describe_zones(zones)}"
            )
            if ctx.get("pokeye_no_drill_tolerance_m") in (None, ""):
                node.get_logger().warn(
                    f"[{self.name}] the NO_DRILL exclusion radius is the FSM placeholder "
                    f"{no_drill.DEFAULT_TOLERANCE_M:.2f} m; the sensor package defines none "
                    f"and the project value is not set (pokeye_no_drill_tolerance_m)."
                )
        if stats["n_unlocated"]:
            node.get_logger().warn(
                f"[{self.name}] {stats['n_unlocated']} GPR NO_DRILL position(s) could not be "
                f"placed on the wall (scan not tied to a scanned line); they constrain nothing"
                + (" and pokeye_no_drill_block_on_unlocated will veto this wall."
                   if ctx.get("pokeye_no_drill_block_on_unlocated") else
                   ". Set pokeye_no_drill_block_on_unlocated to stop instead of proceeding.")
            )
        if stats["n_invalid"]:
            node.get_logger().warn(
                f"[{self.name}] {stats['n_invalid']} GPR result(s) produced no readable "
                f"NO_DRILL constraint.")

        if not bool(ctx.get("pokeye_require_gpr_coverage", True)):
            node.get_logger().warn(
                f"[{self.name}] pokeye_require_gpr_coverage is off: targets will be "
                f"accepted on wall stretches no GPR line scanned.")
        elif lines:
            node.get_logger().info(
                f"[{self.name}] drillable only within {stats['line_tolerance_m']:.2f} m of "
                f"{len(lines)} scanned GPR line(s): {no_drill.describe_lines(lines)}")
        else:
            node.get_logger().warn(
                f"[{self.name}] no GPR line on this wall was both scanned and analysed "
                f"({line_stats['n_not_analysed']} not analysed, {line_stats['n_unplaced']} "
                f"not placed); nothing on it may be drilled.")
        return zones, lines, stats, True

    def _run_decision(self, ctx):
        """POKEYE decisions wall by wall, clustered into targets for this
        wall, then screened against the GPR hyperbolae in the map frame."""
        node = ctx["node"]
        if self._use_mock(ctx):
            self._advance(ctx, "external")
            return

        zones, lines, zstats, zones_ok = self._drilling_constraints(ctx)
        if not zones_ok:
            self._finish(ctx, targets=[], decisions=[])
            return

        samples = (self._hsi or {}).get("samples") or []
        wall_index = ctx.get("current_wall_index")
        if not samples:
            node.get_logger().info(
                f"[{self.name}] no classified spectra; nothing to decide, POKEYE not required.")
            self._finish(ctx, targets=[], decisions=[])
            return

        self.set_activity(ctx, f"Deciding POKEYE targets for wall {wall_index}")
        try:
            threshold = float((self._hsi or {}).get(
                "confidence_threshold", hsi.DEFAULT_CONFIDENCE_THRESHOLD))
            gpr_results = gpr.load_summary(paths.gpr_results_dir(ctx)) or self._gpr
            config = pokeye.runtime_config(
                paths.pokeye_results_dir(ctx),
                require_gpr_clearance=bool(ctx.get("pokeye_require_gpr_coverage", True)))
            decisions = pokeye.decide_samples(
                samples, threshold, gpr_results=gpr_results, config_path=config)
            params = pokeye.ClusterParams.from_ctx(ctx)
            targets, stats = pokeye.cluster_targets(decisions, params, wall_index=wall_index)
            # The veto goes on after the clustering, not before: a target is
            # only a place once its samples have been merged into one.
            targets, blocked, screen_stats = no_drill.screen_targets(
                targets, zones, lines,
                line_tolerance_m=no_drill.line_tolerance_from_ctx(ctx),
                require_coverage=bool(ctx.get("pokeye_require_gpr_coverage", True)),
                unlocated=zstats.get("n_unlocated", 0),
                block_on_unlocated=bool(ctx.get("pokeye_no_drill_block_on_unlocated", False)),
            )
            stats["no_drill"] = dict(zstats, **screen_stats)
            stats["n_targets"] = len(targets)
            decisions_json, targets_json = pokeye.write_outputs(
                paths.pokeye_results_dir(ctx), decisions, targets, stats,
                zones=zones, blocked=blocked)
        except VendorUnavailable as exc:
            node.get_logger().warn(
                f"[{self.name}] POKEYE decision package unavailable ({exc}); "
                f"POKEYE not required by default.")
            self._finish(ctx, targets=[], decisions=[])
            return
        except Exception as exc:                # noqa: BLE001
            node.get_logger().error(
                f"[{self.name}] POKEYE decision failed: {exc}; POKEYE not required by default.")
            self._finish(ctx, targets=[], decisions=[])
            return

        dstats = pokeye.decision_stats(decisions)
        node.get_logger().info(
            f"[{self.name}] POKEYE decisions over {dstats['n']} samples: "
            f"{dstats['n_pokeye_required']} require POKEYE "
            f"({dstats['n_wall_requests']} for a whole wall), {dstats['n_no_action']} "
            f"no action, {dstats['n_blocked_by_gpr']} blocked by a GPR hyperbola"
            + (f" ({', '.join(f'{k} x{v}' for k, v in dstats['reasons'].items())})"
               if dstats["reasons"] else "")
        )
        node.get_logger().info(
            f"[{self.name}] wall {wall_index}: {stats['n_flagged']} flagged samples "
            f"-> {stats['n_clusters']} clusters ({stats['n_clusters_too_small']} too "
            f"small, {stats['n_unlocated']} without map pose) -> "
            f"{screen_stats['n_targets_before']} candidate(s), "
            f"{len(targets)} to drill: {pokeye.describe_targets(targets)}"
        )
        if blocked:
            node.get_logger().warn(
                f"[{self.name}] {len(blocked)} target(s) dropped by a GPR drilling "
                f"constraint ("
                + ", ".join(f"{k} x{v}" for k, v in screen_stats["reasons"].items())
                + f"): {no_drill.describe_blocked(blocked)}"
            )
        ctx["pokeye_decisions_json"] = decisions_json
        ctx["pokeye_targets_json"] = targets_json
        self._finish(ctx, targets=targets, decisions=decisions, blocked=blocked)

    def _finish(self, ctx, targets, decisions, blocked=None):
        ctx["pokeye_targets"] = targets
        ctx["pokeye_blocked_targets"] = blocked or []
        ctx["pokeye_n_decisions"] = len(decisions)
        ctx["drilling_required"] = bool(targets)
        ctx["data_processed"] = True
        self._advance(ctx, "done")

    # ------------------------------------------------------------------
    # Phase 6 (fallback): the external mock service
    # ------------------------------------------------------------------
    def _run_external(self, ctx):
        """Call /sensor_data_processing and take its verdict (simulation only)."""
        node = ctx["node"]
        self.set_activity(ctx, "Processing the scan sensor data (mock service)")

        if self.future is None:
            if self.client is None:
                self.client = node.create_client(
                    SetBool, "/sensor_data_processing")
            if not self.client.wait_for_service(timeout_sec=2.0):
                node.get_logger().error(
                    f"[{self.name}] Service /sensor_data_processing not available.")
                ctx["error_triggered"] = True
                return
            node.get_logger().info(
                f"[{self.name}] Calling the service /sensor_data_processing")
            request = SetBool.Request()
            request.data = True
            self.future = self.client.call_async(request)
            return

        if not self.future.done():
            return

        result = self.future.result()
        self.future = None
        if result and result.success:
            node.get_logger().info(f"[{self.name}] Sensor data processed correctly.")
            ctx["data_processed"] = True
            ctx["drilling_required"] = True
            if not ctx.get("pokeye_targets"):
                # The mock has no data to place a target with: put one in the
                # middle of the wall just scanned, so SendDataToPokeye really
                # hands something to Pokeye in simulation.
                ctx["pokeye_targets"] = sim_mock_targets(ctx)
                for t in ctx["pokeye_targets"]:
                    node.get_logger().info(
                        f"[{self.name}] Simulation target for Pokeye {t['target_id']} "
                        f"at {t['position']} (mock, no sensor data)")
        else:
            node.get_logger().error(
                f"[{self.name}] Error while processing sensor data.")
            ctx["error_triggered"] = True
        self._advance(ctx, "done")

    def _run_done(self, ctx):
        pass
