"""
Stateful Digital Twin lifecycle store:
- Eclipse Ditto reported vs desired state separation & policy enforcement
- SimTwin drift calculation between desired commands and reported responses
- LangGraph-inspired durable checkpoints & deterministic JSON trace replay
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import uuid
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from harness.importers import validate_twin_schema
from harness.presets import MACHINE_PRESETS, get_preset
from harness.validators import run_full_harness

from .backends import BackendRegistry, SimulationBackend
from .models import (
    CheckpointRecord,
    DesiredState,
    DriftMetrics,
    EpisodeTrace,
    ReplayResult,
    ReportedState,
    SimulationEpisodeResult,
    SimulationParamsInput,
    TeardownResult,
    TraceEvent,
    TwinSnapshot,
    TwinSpecInput,
    ValidationCriteriaInput,
    ValidationResult,
)


def _compute_state_hash(reported: ReportedState, desired: DesiredState) -> str:
    payload = json.dumps(
        {
            "reported": reported.model_dump(mode="json"),
            "desired": desired.model_dump(mode="json"),
        },
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()[:16]


def _compute_drift(desired: DesiredState, reported: ReportedState) -> DriftMetrics:
    all_joints = sorted(set(desired.joints.keys()) | set(reported.joints.keys()))
    if not all_joints:
        return DriftMetrics(
            payload_delta_kg=round(abs(desired.payload_kg - reported.payload_kg), 4),
            within_tolerance=True,
        )
    errors = [
        abs(float(desired.joints.get(j, 0.0)) - float(reported.joints.get(j, 0.0)))
        for j in all_joints
    ]
    max_err = max(errors)
    rms_err = math.sqrt(sum(e * e for e in errors) / float(len(errors)))
    payload_delta = abs(desired.payload_kg - reported.payload_kg)
    return DriftMetrics(
        max_joint_error_deg=round(max_err, 4),
        rms_joint_error_deg=round(rms_err, 4),
        payload_delta_kg=round(payload_delta, 4),
        within_tolerance=max_err <= 5.0 and payload_delta <= 1.0,
    )


@dataclass
class _TwinRecord:
    twin_id: str
    spec: TwinSpecInput
    machine_data: Dict[str, Any]
    backend: SimulationBackend
    desired: DesiredState
    reported: ReportedState
    revision: int = 1
    status: str = "ACTIVE"
    checkpoints: List[CheckpointRecord] = field(default_factory=list)
    events: List[TraceEvent] = field(default_factory=list)


class TwinStore:
    """In-memory async-compatible lifecycle manager for multiple concurrent Digital Twins."""

    def __init__(self, registry: Optional[BackendRegistry] = None) -> None:
        self.registry: BackendRegistry = registry or BackendRegistry()
        self._twins: Dict[str, _TwinRecord] = {}

    def _require_twin(self, twin_id: str) -> _TwinRecord:
        rec = self._twins.get(twin_id)
        if rec is None:
            raise KeyError(f"Twin '{twin_id}' does not exist or has been torn down.")
        return rec

    async def create_twin(self, spec: TwinSpecInput) -> TwinSnapshot:
        """Instantiate a Digital Twin from a declarative `TwinSpecInput`."""
        if spec.machine_data is not None:
            machine_data = copy.deepcopy(spec.machine_data)
        else:
            preset = get_preset(spec.preset)
            if preset is None:
                raise ValueError(
                    f"Unknown preset '{spec.preset}'. Available: {', '.join(MACHINE_PRESETS.keys())}"
                )
            machine_data = preset

        ok, errs = validate_twin_schema(machine_data)
        if not ok:
            raise ValueError(f"Invalid Digital Twin schema: {'; '.join(errs)}")

        twin_id = spec.twin_id or f"twin-{uuid.uuid4().hex[:8]}"
        if twin_id in self._twins:
            raise ValueError(f"Twin ID '{twin_id}' already exists.")

        backend = self.registry.create(spec.backend)
        await backend.initialize(machine_data)

        initial_joints: Dict[str, float] = {
            str(j["name"]): 0.0 for j in machine_data.get("joints", []) if "name" in j
        }
        traj = machine_data.get("control_trajectory", [])
        if traj and isinstance(traj[0].get("joints"), dict):
            for k, v in traj[0]["joints"].items():
                if k in initial_joints:
                    initial_joints[k] = float(v)

        desired_joints = dict(initial_joints)
        if spec.desired_joints:
            for k, v in spec.desired_joints.items():
                desired_joints[k] = float(v)

        desired = DesiredState(joints=desired_joints, payload_kg=spec.payload_kg)
        reported = ReportedState(joints=dict(initial_joints), payload_kg=spec.payload_kg)
        drift = _compute_drift(desired, reported)
        init_hash = _compute_state_hash(reported, desired)

        rec = _TwinRecord(
            twin_id=twin_id,
            spec=spec.model_copy(deep=True),
            machine_data=machine_data,
            backend=backend,
            desired=desired,
            reported=reported,
            revision=1,
            status="ACTIVE",
            checkpoints=[
                CheckpointRecord(
                    step=0,
                    revision=1,
                    sim_time_s=0.0,
                    state_hash=init_hash,
                    reported=reported.model_copy(deep=True),
                    desired=desired.model_copy(deep=True),
                    drift=drift.model_copy(deep=True),
                )
            ],
        )
        self._twins[twin_id] = rec
        return self._to_snapshot(rec)

    async def get_state(self, twin_id: str) -> TwinSnapshot:
        """Fetch current reported + desired state, drift, and checkpoint counts."""
        rec = self._require_twin(twin_id)
        if not rec.spec.policy.allow_read:
            raise PermissionError(f"Policy denies READ access on twin '{twin_id}'.")
        return self._to_snapshot(rec)

    async def run_simulation(
        self,
        twin_id: str,
        params: SimulationParamsInput,
        duration: float,
    ) -> SimulationEpisodeResult:
        """Execute a deterministic simulation episode on the twin's pluggable backend."""
        if duration <= 0.0:
            raise ValueError("Simulation `duration` must be strictly positive.")

        rec = self._require_twin(twin_id)
        if not rec.spec.policy.allow_execute:
            raise PermissionError(f"Policy denies EXECUTE access on twin '{twin_id}'.")
        if not rec.spec.policy.allow_write and params.target_joints:
            raise PermissionError(f"Policy denies WRITE access to update desired joints on '{twin_id}'.")

        backend = rec.backend
        if params.backend_override and params.backend_override.strip().lower() != rec.backend.name:
            backend = self.registry.create(params.backend_override)
            await backend.initialize(rec.machine_data)

        initial_hash = _compute_state_hash(rec.reported, rec.desired)

        new_desired_joints = dict(rec.desired.joints)
        for j_name, j_val in params.target_joints.items():
            new_desired_joints[j_name] = float(j_val)

        new_desired = DesiredState(
            joints=new_desired_joints,
            payload_kg=params.payload_kg,
            gravity=params.gravity,
            damping_scale=params.damping_scale,
        )

        new_reported, steps = await backend.run_episode(
            rec.machine_data,
            rec.reported,
            new_desired,
            params,
            duration,
        )
        if backend is not rec.backend:
            await backend.close()

        drift = _compute_drift(new_desired, new_reported)
        rec.desired = new_desired
        rec.reported = new_reported
        rec.revision += 1
        final_hash = _compute_state_hash(new_reported, new_desired)

        step_idx = len(rec.checkpoints)
        rec.checkpoints.append(
            CheckpointRecord(
                step=step_idx,
                revision=rec.revision,
                sim_time_s=new_reported.sim_time_s,
                state_hash=final_hash,
                reported=new_reported.model_copy(deep=True),
                desired=new_desired.model_copy(deep=True),
                drift=drift.model_copy(deep=True),
            )
        )
        rec.events.append(
            TraceEvent(
                episode_index=len(rec.events),
                backend=backend.name,
                duration_s=round(duration, 6),
                params=params.model_copy(deep=True),
                initial_state_hash=initial_hash,
                final_state_hash=final_hash,
                reported_after=new_reported.model_copy(deep=True),
                drift_after=drift.model_copy(deep=True),
            )
        )

        return SimulationEpisodeResult(
            twin_id=twin_id,
            backend=backend.name,
            steps_executed=steps,
            duration_s=round(duration, 6),
            revision=rec.revision,
            state_hash=final_hash,
            reported=new_reported,
            desired=new_desired,
            drift=drift,
        )

    async def validate(
        self,
        twin_id: str,
        criteria: Optional[ValidationCriteriaInput] = None,
    ) -> ValidationResult:
        """Run Digital Twin conformance checks against user-supplied criteria."""
        rec = self._require_twin(twin_id)
        if not rec.spec.policy.allow_read:
            raise PermissionError(f"Policy denies READ access on twin '{twin_id}'.")

        crit = criteria or ValidationCriteriaInput()
        report = run_full_harness(
            rec.machine_data,
            payload_kg=rec.reported.payload_kg,
            gravity=rec.desired.gravity,
            damping_scale=rec.desired.damping_scale,
            fault_injections=crit.fault_injections,
        )
        drift = _compute_drift(rec.desired, rec.reported)
        failures: List[str] = []

        if report["overall_status"] == "FAIL":
            failures.append("Harness overall_status returned FAIL.")
        if rec.reported.peak_torque_pct > crit.max_peak_torque_pct:
            failures.append(
                f"Live peak torque {rec.reported.peak_torque_pct}% exceeds criteria {crit.max_peak_torque_pct}%."
            )
        if float(report["summary"]["min_joint_margin_pct"]) < crit.min_joint_margin_pct:
            failures.append(
                f"Trajectory margin {report['summary']['min_joint_margin_pct']}% below criteria {crit.min_joint_margin_pct}%."
            )
        if drift.max_joint_error_deg > crit.max_drift_deg:
            failures.append(
                f"SimTwin max joint drift {drift.max_joint_error_deg} deg exceeds limit {crit.max_drift_deg} deg."
            )
        if crit.require_zero_faults:
            fault_sec = report["results"]["fault_injection_resilience"]
            if fault_sec["status"] != "PASS":
                failures.append("Fault-injection suite reported failures.")

        passed = len(failures) == 0
        rec.status = "VALIDATED" if passed else "FAULTED"
        overall: Any = "FAIL" if failures else report["overall_status"]

        return ValidationResult(
            twin_id=twin_id,
            passed=passed,
            overall_status=overall,
            criteria_failures=failures,
            drift=drift,
            harness_report=report,
        )

    async def export_trace(self, twin_id: str) -> EpisodeTrace:
        """Export complete deterministic trace for replay and regression testing."""
        rec = self._require_twin(twin_id)
        return EpisodeTrace(
            twin_id=rec.twin_id,
            machine_name=str(rec.machine_data.get("machine_name", "Twin")),
            backend=rec.backend.name,
            initial_spec=rec.spec.model_copy(deep=True),
            events=[e.model_copy(deep=True) for e in rec.events],
            checkpoints=[c.model_copy(deep=True) for c in rec.checkpoints],
        )

    async def teardown(self, twin_id: str) -> TeardownResult:
        """Cleanly dispose backend resources and archive final episode trace."""
        rec = self._require_twin(twin_id)
        final_trace = await self.export_trace(twin_id)
        checkpoints_count = len(rec.checkpoints)
        await rec.backend.close()
        del self._twins[twin_id]
        return TeardownResult(
            twin_id=twin_id,
            status="TORN_DOWN",
            checkpoints_archived=checkpoints_count,
            final_trace=final_trace,
        )

    async def replay_trace(self, trace: EpisodeTrace) -> ReplayResult:
        """Deterministically re-execute an exported `EpisodeTrace` and verify hashes match."""
        temp_store = TwinStore(registry=self.registry)
        replay_spec = trace.initial_spec.model_copy(deep=True)
        replay_spec.twin_id = f"replay-{uuid.uuid4().hex[:8]}"
        await temp_store.create_twin(replay_spec)

        mismatches: List[str] = []
        final_hash = ""
        try:
            for ev in trace.events:
                ep = await temp_store.run_simulation(
                    replay_spec.twin_id,
                    ev.params,
                    ev.duration_s,
                )
                final_hash = ep.state_hash
                if ep.state_hash != ev.final_state_hash:
                    mismatches.append(
                        f"Episode {ev.episode_index}: expected hash {ev.final_state_hash}, got {ep.state_hash}"
                    )
        finally:
            await temp_store.teardown(replay_spec.twin_id)

        return ReplayResult(
            twin_id=trace.twin_id,
            deterministic_match=len(mismatches) == 0,
            episodes_replayed=len(trace.events),
            mismatches=mismatches,
            final_state_hash=final_hash,
        )

    def _to_snapshot(self, rec: _TwinRecord) -> TwinSnapshot:
        status: Any = rec.status
        return TwinSnapshot(
            twin_id=rec.twin_id,
            machine_name=str(rec.machine_data.get("machine_name", "Twin")),
            backend=rec.backend.name,
            status=status,
            revision=rec.revision,
            sub_twins=list(rec.spec.sub_twins),
            policy=rec.spec.policy,
            desired=rec.desired,
            reported=rec.reported,
            drift=_compute_drift(rec.desired, rec.reported),
            checkpoints_count=len(rec.checkpoints),
            trace_events_count=len(rec.events),
        )
