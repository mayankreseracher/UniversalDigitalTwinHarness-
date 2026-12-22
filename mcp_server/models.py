"""Typed Pydantic models for Digital Twin Ditto state, traces, backends, and MCP contracts."""

from __future__ import annotations

from typing import Any, Dict, List, Literal, Optional
from pydantic import BaseModel, ConfigDict, Field


class TwinPolicy(BaseModel):
    """Eclipse Ditto-inspired access policy governing state mutations and runs."""

    model_config = ConfigDict(extra="forbid")

    owner: str = "operator"
    allow_read: bool = True
    allow_write: bool = True
    allow_execute: bool = True


class TwinSpecInput(BaseModel):
    """Declarative Digital Twin specification passed to `create_twin`."""

    model_config = ConfigDict(extra="forbid")

    preset: str = "palletizer_6dof"
    machine_data: Optional[Dict[str, Any]] = None
    backend: str = "analytical"
    twin_id: Optional[str] = None
    desired_joints: Optional[Dict[str, float]] = None
    payload_kg: float = Field(default=2.5, ge=0.0, le=5000.0)
    policy: TwinPolicy = Field(default_factory=TwinPolicy)
    sub_twins: List[str] = Field(default_factory=list)


class SimulationParamsInput(BaseModel):
    """Input parameters controlling a deterministic simulation episode."""

    model_config = ConfigDict(extra="forbid")

    target_joints: Dict[str, float] = Field(default_factory=dict)
    payload_kg: float = Field(default=2.5, ge=0.0, le=5000.0)
    gravity: float = Field(default=9.81, gt=0.0, le=100.0)
    damping_scale: float = Field(default=1.0, gt=0.0, le=50.0)
    dt: float = Field(default=0.05, gt=0.0005, le=1.0)
    seed: int = 42
    backend_override: Optional[str] = None


class ValidationCriteriaInput(BaseModel):
    """Conformance gates checked by `validate(twin_id, criteria)`."""

    model_config = ConfigDict(extra="forbid")

    max_peak_torque_pct: float = Field(default=85.0, gt=0.0, le=200.0)
    min_joint_margin_pct: float = Field(default=10.0, ge=0.0, le=100.0)
    max_drift_deg: float = Field(default=180.0, ge=0.0)
    require_zero_faults: bool = True
    fault_injections: Optional[Dict[str, bool]] = None


class DesiredState(BaseModel):
    """Target / commanded operational state (Eclipse Ditto `desired`)."""

    joints: Dict[str, float] = Field(default_factory=dict)
    payload_kg: float = 2.5
    gravity: float = 9.81
    damping_scale: float = 1.0


class ReportedState(BaseModel):
    """Actual telemetry / simulated response state (Eclipse Ditto `reported`)."""

    joints: Dict[str, float] = Field(default_factory=dict)
    velocities: Dict[str, float] = Field(default_factory=dict)
    sim_time_s: float = 0.0
    peak_torque_pct: float = 0.0
    iso_safety_level: str = "NOMINAL"
    payload_kg: float = 2.5
    active_collisions: List[str] = Field(default_factory=list)


class DriftMetrics(BaseModel):
    """SimTwin-style observability delta between `desired` and `reported`."""

    max_joint_error_deg: float = 0.0
    rms_joint_error_deg: float = 0.0
    payload_delta_kg: float = 0.0
    within_tolerance: bool = True


class CheckpointRecord(BaseModel):
    """LangGraph-inspired immutable episode checkpoint."""

    step: int
    revision: int
    sim_time_s: float
    state_hash: str
    reported: ReportedState
    desired: DesiredState
    drift: DriftMetrics


class TraceEvent(BaseModel):
    """Deterministic replay log entry for a single simulation episode."""

    episode_index: int
    backend: str
    duration_s: float
    params: SimulationParamsInput
    initial_state_hash: str
    final_state_hash: str
    reported_after: ReportedState
    drift_after: DriftMetrics


class EpisodeTrace(BaseModel):
    """Portable JSON trace capturing creation spec + ordered episode inputs."""

    twin_id: str
    machine_name: str
    backend: str
    initial_spec: TwinSpecInput
    events: List[TraceEvent] = Field(default_factory=list)
    checkpoints: List[CheckpointRecord] = Field(default_factory=list)


class TwinSnapshot(BaseModel):
    """Full snapshot returned by `create_twin` and `get_state`."""

    twin_id: str
    machine_name: str
    backend: str
    status: Literal["ACTIVE", "VALIDATED", "FAULTED", "TORN_DOWN"]
    revision: int
    sub_twins: List[str] = Field(default_factory=list)
    policy: TwinPolicy
    desired: DesiredState
    reported: ReportedState
    drift: DriftMetrics
    checkpoints_count: int
    trace_events_count: int


class SimulationEpisodeResult(BaseModel):
    """Result returned by `run_simulation`."""

    twin_id: str
    backend: str
    steps_executed: int
    duration_s: float
    revision: int
    state_hash: str
    reported: ReportedState
    desired: DesiredState
    drift: DriftMetrics


class ValidationResult(BaseModel):
    """Result returned by `validate(twin_id, criteria)`."""

    twin_id: str
    passed: bool
    overall_status: Literal["PASS", "WARN", "FAIL"]
    criteria_failures: List[str] = Field(default_factory=list)
    drift: DriftMetrics
    harness_report: Dict[str, Any]


class TeardownResult(BaseModel):
    """Cleanup summary returned by `teardown(twin_id)`."""

    twin_id: str
    status: Literal["TORN_DOWN"]
    checkpoints_archived: int
    final_trace: EpisodeTrace


class ReplayResult(BaseModel):
    """Deterministic verification summary from replaying an `EpisodeTrace`."""

    twin_id: str
    deterministic_match: bool
    episodes_replayed: int
    mismatches: List[str] = Field(default_factory=list)
    final_state_hash: str
