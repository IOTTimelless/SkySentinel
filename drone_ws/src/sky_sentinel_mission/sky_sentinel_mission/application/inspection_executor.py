"""Feedback-driven single-device inspection state machine and multi-target mission engine."""
import math
from pathlib import Path
import time
from typing import Callable, Optional, Tuple

from sky_sentinel_mission.core.inspection_models import (
    DeviceInspectionOutcome,
    DeviceLifecycleState,
    InspectionMissionReport,
    InspectionTargetSpec,
    PerceptionSnapshot,
)
from sky_sentinel_mission.core.inspection_scheduler import InspectionScheduler
from sky_sentinel_mission.core.observation_planner import ObservationPlanner
from sky_sentinel_mission.core.report_generator import InspectionReportGenerator


# Backend callback signatures (implemented by ROS 2 adapters or deterministic mocks):
# navigate_fn(target, pose_xyzyaw) -> (ok: bool, reason: str)
# align_fn(target, pose_xyzyaw) -> (ok: bool, reason: str)
# perceive_fn(inspection_id, target, pose_xyzyaw) -> PerceptionSnapshot
# return_home_fn(home_pose) -> (ok: bool, reason: str)
class DeviceInspectionExecutor:
    """Executes the full feedback-driven lifecycle for a single industrial device."""

    def __init__(
        self,
        planner: ObservationPlanner,
        navigate_fn: Callable[[InspectionTargetSpec, Tuple[float, float, float, float]], Tuple[bool, str]],
        align_fn: Callable[[InspectionTargetSpec, Tuple[float, float, float, float]], Tuple[bool, str]],
        perceive_fn: Callable[[str, InspectionTargetSpec, Tuple[float, float, float, float]], PerceptionSnapshot],
        is_cancelled_fn: Callable[[], bool] = lambda: False,
        clock_fn: Callable[[], float] = time.monotonic,
        *,
        navigation_only: bool = False,
    ) -> None:
        self.planner = planner
        self.navigate_fn = navigate_fn
        self.align_fn = align_fn
        self.perceive_fn = perceive_fn
        self.is_cancelled_fn = is_cancelled_fn
        self.clock_fn = clock_fn
        self.navigation_only = navigation_only

    def execute(self, mission_id: str, target: InspectionTargetSpec) -> DeviceInspectionOutcome:
        t0 = self.clock_fn()
        history: list[str] = [DeviceLifecycleState.PENDING.value]

        def transition(state: DeviceLifecycleState) -> DeviceLifecycleState:
            history.append(state.value)
            return state

        nominal_pose = self.planner.nominal_aligned_pose(target)
        # Support optional initial yaw offset to verify alignment correction
        arrival_pose = (
            nominal_pose[0],
            nominal_pose[1],
            nominal_pose[2],
            nominal_pose[3] if self.navigation_only else nominal_pose[3] + target.initial_yaw_offset_rad,
        )

        if self.is_cancelled_fn():
            state = transition(DeviceLifecycleState.ABORTED)
            return DeviceInspectionOutcome(
                device_id=target.device_id,
                device_type=target.device_type,
                lifecycle_state=state,
                observation_pose=nominal_pose,
                failure_reason='mission_cancelled_before_navigation',
                duration_sec=self.clock_fn() - t0,
                state_history=history,
            )

        # 1. NAVIGATING
        transition(DeviceLifecycleState.NAVIGATING)
        nav_ok, nav_msg = self.navigate_fn(target, arrival_pose)
        if self.is_cancelled_fn():
            state = transition(DeviceLifecycleState.ABORTED)
            return DeviceInspectionOutcome(
                device_id=target.device_id,
                device_type=target.device_type,
                lifecycle_state=state,
                observation_pose=nominal_pose,
                failure_reason='mission_cancelled_during_navigation',
                duration_sec=self.clock_fn() - t0,
                state_history=history,
            )
        if not nav_ok:
            state = transition(DeviceLifecycleState.NAVIGATION_FAILED)
            return DeviceInspectionOutcome(
                device_id=target.device_id,
                device_type=target.device_type,
                lifecycle_state=state,
                observation_pose=nominal_pose,
                failure_reason=f'navigation_failed: {nav_msg}',
                duration_sec=self.clock_fn() - t0,
                state_history=history,
            )

        transition(DeviceLifecycleState.ARRIVED)
        if self.navigation_only:
            return DeviceInspectionOutcome(
                device_id=target.device_id,
                device_type=target.device_type,
                lifecycle_state=DeviceLifecycleState.ARRIVED,
                observation_pose=arrival_pose,
                duration_sec=self.clock_fn() - t0,
                state_history=history,
            )

        # 2. ALIGNING + CAPTURING + PERCEIVING + EVALUATING with bounded retries
        retry_poses = self.planner.retry_adjustments(target, target.retry_limit)
        attempts = [nominal_pose] + retry_poses
        max_attempts = 1 + max(0, target.retry_limit)
        last_snap: Optional[PerceptionSnapshot] = None
        last_failure_state = DeviceLifecycleState.PERCEPTION_FAILED
        last_reason = ''
        retries_used = 0
        active_pose = nominal_pose

        for attempt_idx in range(max_attempts):
            if self.is_cancelled_fn():
                state = transition(DeviceLifecycleState.ABORTED)
                return DeviceInspectionOutcome(
                    device_id=target.device_id,
                    device_type=target.device_type,
                    lifecycle_state=state,
                    observation_pose=active_pose,
                    retry_count=retries_used,
                    failure_reason='mission_cancelled',
                    duration_sec=self.clock_fn() - t0,
                    state_history=history,
                )
            if (self.clock_fn() - t0) > target.timeout_sec:
                state = transition(DeviceLifecycleState.PERCEPTION_FAILED)
                return DeviceInspectionOutcome(
                    device_id=target.device_id,
                    device_type=target.device_type,
                    lifecycle_state=state,
                    observation_pose=active_pose,
                    retry_count=retries_used,
                    failure_reason=f'device_timeout({target.timeout_sec:.1f}s)',
                    duration_sec=self.clock_fn() - t0,
                    state_history=history,
                )

            if attempt_idx > 0:
                retries_used += 1
                transition(DeviceLifecycleState.RETRYING)
                active_pose = attempts[min(attempt_idx, len(attempts) - 1)]

            geom_ok, geom_reason = self.planner.validate_observation_geometry(active_pose, target.world_position)
            transition(DeviceLifecycleState.ALIGNING)
            if not geom_ok:
                last_failure_state = DeviceLifecycleState.ALIGNMENT_FAILED
                last_reason = f'observation_geometry_invalid: {geom_reason}'
                continue
            align_ok, align_msg = self.align_fn(target, active_pose)
            if not align_ok:
                last_failure_state = DeviceLifecycleState.ALIGNMENT_FAILED
                last_reason = f'alignment_failed: {align_msg}'
                continue

            transition(DeviceLifecycleState.CAPTURING)
            transition(DeviceLifecycleState.PERCEIVING)
            insp_id = f'{mission_id}_{target.device_id}_try{attempt_idx}'
            snap = self.perceive_fn(insp_id, target, active_pose)
            last_snap = snap

            transition(DeviceLifecycleState.EVALUATING)
            if not snap.success or snap.detection_status == 'ANALYSIS_FAILED':
                last_failure_state = DeviceLifecycleState.CAPTURE_FAILED
                last_reason = snap.diagnostic_message or 'capture_or_service_failed'
                continue

            if snap.detection_status == 'IMAGE_QUALITY_LOW' or not snap.quality_acceptable:
                last_failure_state = DeviceLifecycleState.IMAGE_QUALITY_FAILED
                last_reason = f'image_quality_low: {snap.quality_reason}'
                continue

            if snap.detection_status == 'NOT_DETECTED' or snap.device_state == 'UNKNOWN':
                if target.device_type == 'waypoint':
                    # User-marked map waypoints have no modeled industrial asset.
                    # After real alignment, image capture, and quality checks pass,
                    # complete the waypoint honestly without fabricating a detection.
                    transition(DeviceLifecycleState.COMPLETED)
                    reading = None if math.isnan(snap.estimated_reading) else round(float(snap.estimated_reading), 2)
                    return DeviceInspectionOutcome(
                        device_id=target.device_id,
                        device_type=target.device_type,
                        lifecycle_state=DeviceLifecycleState.COMPLETED,
                        observation_pose=active_pose,
                        inspection_id=snap.inspection_id or insp_id,
                        detection_status=snap.detection_status,
                        detected_device_type=snap.device_type,
                        device_state=snap.device_state,
                        anomaly_type=snap.anomaly_type,
                        diagnostic_status='WAYPOINT_OBSERVED',
                        confidence=snap.confidence,
                        estimated_reading=reading,
                        image_timestamp_sec=snap.image_timestamp_sec,
                        image_path=snap.image_path,
                        annotated_image_path=snap.annotated_image_path,
                        retry_count=retries_used,
                        failure_reason='',
                        duration_sec=self.clock_fn() - t0,
                        state_history=history,
                    )
                last_failure_state = DeviceLifecycleState.PERCEPTION_FAILED
                last_reason = snap.diagnostic_message or 'device_unknown_or_not_detected'
                continue

            # Reliable recognition achieved (NORMAL or ABNORMAL)
            final_state = (
                DeviceLifecycleState.ANOMALY_DETECTED
                if snap.device_state == 'ABNORMAL'
                else DeviceLifecycleState.COMPLETED
            )
            transition(final_state)
            reading = None if math.isnan(snap.estimated_reading) else round(float(snap.estimated_reading), 2)
            return DeviceInspectionOutcome(
                device_id=target.device_id,
                device_type=target.device_type,
                lifecycle_state=final_state,
                observation_pose=active_pose,
                inspection_id=snap.inspection_id or insp_id,
                detection_status=snap.detection_status,
                detected_device_type=snap.device_type,
                device_state=snap.device_state,
                anomaly_type=snap.anomaly_type,
                diagnostic_status=snap.diagnostic_status,
                confidence=snap.confidence,
                estimated_reading=reading,
                image_timestamp_sec=snap.image_timestamp_sec,
                image_path=snap.image_path,
                annotated_image_path=snap.annotated_image_path,
                retry_count=retries_used,
                failure_reason='',
                duration_sec=self.clock_fn() - t0,
                state_history=history,
            )

        # All retries exhausted -> record terminal failure state without losing evidence
        transition(last_failure_state)
        reading = None
        if last_snap is not None and not math.isnan(last_snap.estimated_reading):
            reading = round(float(last_snap.estimated_reading), 2)
        return DeviceInspectionOutcome(
            device_id=target.device_id,
            device_type=target.device_type,
            lifecycle_state=last_failure_state,
            observation_pose=active_pose,
            inspection_id=last_snap.inspection_id if last_snap else '',
            detection_status=last_snap.detection_status if last_snap else 'ANALYSIS_FAILED',
            detected_device_type=last_snap.device_type if last_snap else 'unknown',
            device_state=last_snap.device_state if last_snap else 'UNKNOWN',
            anomaly_type=last_snap.anomaly_type if last_snap else 'UNKNOWN',
            diagnostic_status=last_snap.diagnostic_status if last_snap else 'UNKNOWN',
            confidence=last_snap.confidence if last_snap else 0.0,
            estimated_reading=reading,
            image_timestamp_sec=last_snap.image_timestamp_sec if last_snap else 0.0,
            image_path=last_snap.image_path if last_snap else '',
            annotated_image_path=last_snap.annotated_image_path if last_snap else '',
            retry_count=retries_used,
            failure_reason=last_reason,
            duration_sec=self.clock_fn() - t0,
            state_history=history,
        )


class InspectionMissionEngine:
    """Runs multi-device inspection mission -> return home -> structured report generation."""

    def __init__(
        self,
        scheduler: InspectionScheduler,
        executor: DeviceInspectionExecutor,
        return_home_fn: Callable[[Tuple[float, float, float, float]], Tuple[bool, str]],
        home_pose: Tuple[float, float, float, float] = (4.0, 14.0, 1.5, 0.0),
        report_dir: Optional[Path] = None,
        clock_fn: Callable[[], float] = time.time,
    ) -> None:
        self.scheduler = scheduler
        self.executor = executor
        self.return_home_fn = return_home_fn
        self.home_pose = home_pose
        self.report_dir = report_dir
        self.clock_fn = clock_fn
        self.reporter = InspectionReportGenerator()
        self.events: list[dict] = []

    def run(self, resume_checkpoint: bool = True, *, strict_outcomes: bool = False) -> Tuple[InspectionMissionReport, Optional[Tuple[Path, Path, Path]]]:
        t_start = self.clock_fn()
        if resume_checkpoint:
            restored = self.scheduler.load_checkpoint()
            if restored > 0:
                self.events.append({'event': 'checkpoint_restored', 'count': restored, 't': t_start})

        while True:
            if self.scheduler.cancelled:
                self.events.append({'event': 'mission_cancelled', 't': self.clock_fn()})
                break
            if self.scheduler.paused:
                time.sleep(0.05)
                continue
            target = self.scheduler.next_target()
            if target is None:
                break
            outcome = self.executor.execute(self.scheduler.mission_id, target)
            self.scheduler.record_outcome(outcome)
            self.events.append({
                'event': 'device_finished',
                'device_id': target.device_id,
                'state': outcome.lifecycle_state.value,
                'retries': outcome.retry_count,
                't': self.clock_fn(),
            })

        returned_home = False
        if not self.scheduler.cancelled:
            ok, msg = self.return_home_fn(self.home_pose)
            returned_home = bool(ok)
            self.events.append({'event': 'return_home', 'ok': returned_home, 'msg': msg, 't': self.clock_fn()})

        outcomes = self.scheduler.ordered_outcomes()
        successful_states = (
            (DeviceLifecycleState.ARRIVED,) if self.executor.navigation_only
            else (DeviceLifecycleState.COMPLETED, DeviceLifecycleState.ANOMALY_DETECTED)
        )
        succeeded = sum(r.lifecycle_state in successful_states for r in outcomes)
        if self.scheduler.cancelled:
            mission_state = 'ABORTED'
        elif strict_outcomes and (not returned_home or not succeeded):
            mission_state = 'FAILED'
        elif strict_outcomes and (succeeded < len(outcomes) or self.scheduler.remaining_targets()):
            mission_state = 'PARTIAL'
        elif outcomes and not succeeded and not returned_home:
            mission_state = 'ABORTED'
        else:
            mission_state = 'COMPLETED'
        report = InspectionMissionReport(
            mission_id=self.scheduler.mission_id,
            mission_state=mission_state,
            mission_start_time=t_start,
            mission_end_time=self.clock_fn(),
            home_pose=self.home_pose,
            returned_home=returned_home,
            records=outcomes,
            events=self.events,
            navigation_only=self.executor.navigation_only,
        )
        artifacts = None
        if self.report_dir is not None:
            artifacts = self.reporter.generate(report, self.report_dir)
        return report, artifacts
