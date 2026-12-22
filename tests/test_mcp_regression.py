import asyncio
import json
from pathlib import Path
from typing import Any, Dict, Tuple

import pytest
from hypothesis import given, settings, strategies as st
from mcp.server.mcpserver.exceptions import ToolError

from mcp_server import (
    BackendRegistry,
    DesiredState,
    EpisodeTrace,
    ReportedState,
    SimulationParamsInput,
    TwinPolicy,
    TwinSpecInput,
    TwinStore,
    ValidationCriteriaInput,
    create_mcp_server,
)


def _mock_two_dof_spec(backend: str = "analytical") -> Dict[str, Any]:
    return {
        "machine_data": {
            "machine_name": "Mock 2-DoF Bench Rig",
            "machine_type": "Planar Servo Rig",
            "degrees_of_freedom": 2,
            "payload_capacity_kg": 25.0,
            "base_link": "base_mount",
            "links": [
                {
                    "name": "base_mount",
                    "type": "cylinder",
                    "dimensions": {"radius": 0.25, "height": 0.2},
                    "pos": [0, 0.1, 0],
                    "mass_kg": 20.0,
                    "inertia_diagonal": [0.5, 0.5, 0.5],
                },
                {
                    "name": "arm_link_1",
                    "type": "box",
                    "dimensions": {"width": 0.18, "height": 0.6, "depth": 0.18},
                    "pos": [0, 0.4, 0],
                    "mass_kg": 8.0,
                    "inertia_diagonal": [0.25, 0.08, 0.25],
                },
                {
                    "name": "wrist_tool",
                    "type": "box",
                    "dimensions": {"width": 0.15, "height": 0.15, "depth": 0.15},
                    "pos": [0, 0.75, 0],
                    "mass_kg": 2.5,
                    "inertia_diagonal": [0.02, 0.02, 0.02],
                },
            ],
            "joints": [
                {
                    "name": "j1_yaw",
                    "type": "revolute",
                    "parent": "base_mount",
                    "child": "arm_link_1",
                    "axis": [0, 1, 0],
                    "limits": [-160.0, 160.0],
                    "max_velocity": 180.0,
                    "max_torque_nm": 320.0,
                    "damping": 0.4,
                },
                {
                    "name": "j2_pitch",
                    "type": "revolute",
                    "parent": "arm_link_1",
                    "child": "wrist_tool",
                    "axis": [1, 0, 0],
                    "limits": [-90.0, 90.0],
                    "max_velocity": 180.0,
                    "max_torque_nm": 220.0,
                    "damping": 0.3,
                },
            ],
            "control_trajectory": [
                {"time_s": 0.0, "step_name": "Zero", "joints": {"j1_yaw": 0.0, "j2_pitch": 0.0}},
                {"time_s": 2.0, "step_name": "Target", "joints": {"j1_yaw": 45.0, "j2_pitch": -30.0}},
                {"time_s": 4.0, "step_name": "Return", "joints": {"j1_yaw": 0.0, "j2_pitch": 0.0}},
            ],
            "sensors": [{"type": "imu", "name": "mock_imu", "mount_link": "wrist_tool"}],
        },
        "backend": backend,
        "payload_kg": 3.0,
    }


def _call(mcp: Any, name: str, args: Dict[str, Any]) -> Dict[str, Any]:
    res = asyncio.run(mcp.call_tool(name, args))
    assert not res.is_error, f"MCP tool '{name}' errored: {res.model_dump()}"
    assert res.structured_content is not None
    return dict(res.structured_content)


def test_mcp_tool_surface_and_json_schemas() -> None:
    mcp, _ = create_mcp_server()
    tools = asyncio.run(mcp.list_tools())
    by_name = {t.name: t for t in tools}
    required = {
        "create_twin",
        "get_state",
        "run_simulation",
        "validate",
        "teardown",
        "replay_trace",
        "list_backends",
        "orchestrate_twin",
    }
    assert required.issubset(by_name.keys())
    for tool_name in required:
        assert by_name[tool_name].description
        assert isinstance(by_name[tool_name].input_schema, dict)


def test_mcp_lifecycle_records_json_trace_and_replays_deterministically(tmp_path: Path) -> None:
    mcp, _ = create_mcp_server()

    created = _call(mcp, "create_twin", {"spec": _mock_two_dof_spec()})
    twin_id = created["twin_id"]
    assert created["revision"] == 1
    assert created["reported"]["joints"]["j1_yaw"] == 0.0

    state0 = _call(mcp, "get_state", {"twin_id": twin_id})
    assert state0["checkpoints_count"] == 1

    ep1 = _call(
        mcp,
        "run_simulation",
        {
            "twin_id": twin_id,
            "params": {"target_joints": {"j1_yaw": 40.0, "j2_pitch": -20.0}, "payload_kg": 3.0, "dt": 0.05},
            "duration": 1.0,
        },
    )
    assert ep1["revision"] == 2
    assert ep1["desired"]["joints"]["j1_yaw"] == 40.0
    assert 0.0 < ep1["reported"]["joints"]["j1_yaw"] <= 40.0

    ep2 = _call(
        mcp,
        "run_simulation",
        {
            "twin_id": twin_id,
            "params": {"target_joints": {"j1_yaw": 40.0, "j2_pitch": -20.0}, "payload_kg": 3.0, "dt": 0.05},
            "duration": 1.5,
        },
    )
    assert ep2["revision"] == 3
    assert ep2["drift"]["max_joint_error_deg"] <= ep1["drift"]["max_joint_error_deg"]

    val = _call(
        mcp,
        "validate",
        {
            "twin_id": twin_id,
            "criteria": {"max_peak_torque_pct": 85.0, "min_joint_margin_pct": 10.0, "max_drift_deg": 5.0},
        },
    )
    assert val["passed"] is True
    assert val["overall_status"] == "PASS"

    td = _call(mcp, "teardown", {"twin_id": twin_id})
    assert td["status"] == "TORN_DOWN"
    assert td["checkpoints_archived"] == 3

    trace_path = tmp_path / "episode_trace.json"
    trace_path.write_text(json.dumps(td["final_trace"], indent=2), encoding="utf-8")
    loaded_trace = EpisodeTrace.model_validate_json(trace_path.read_text(encoding="utf-8")).model_dump(mode="json")

    # Confirm torn-down twin is no longer accessible through MCP
    with pytest.raises(ToolError):
        asyncio.run(mcp.call_tool("get_state", {"twin_id": twin_id}))

    replay = _call(mcp, "replay_trace", {"trace": loaded_trace})
    assert replay["deterministic_match"] is True
    assert replay["episodes_replayed"] == 2
    assert replay["final_state_hash"] == ep2["state_hash"]


@given(
    j1=st.floats(min_value=-150.0, max_value=150.0, allow_nan=False, allow_infinity=False),
    j2=st.floats(min_value=-80.0, max_value=80.0, allow_nan=False, allow_infinity=False),
    payload_kg=st.floats(min_value=0.5, max_value=20.0, allow_nan=False, allow_infinity=False),
    duration=st.floats(min_value=0.1, max_value=3.0, allow_nan=False, allow_infinity=False),
    dt=st.floats(min_value=0.02, max_value=0.1, allow_nan=False, allow_infinity=False),
    damping_scale=st.floats(min_value=0.5, max_value=2.0, allow_nan=False, allow_infinity=False),
)
@settings(max_examples=25, deadline=None)
def test_property_deterministic_transitions_and_limit_invariants(
    j1: float,
    j2: float,
    payload_kg: float,
    duration: float,
    dt: float,
    damping_scale: float,
) -> None:
    spec_payload = _mock_two_dof_spec()
    params = SimulationParamsInput(
        target_joints={"j1_yaw": round(j1, 3), "j2_pitch": round(j2, 3)},
        payload_kg=round(payload_kg, 3),
        dt=round(dt, 4),
        damping_scale=round(damping_scale, 3),
    )

    async def _run_pair() -> Tuple[Any, Any]:
        store_a = TwinStore()
        store_b = TwinStore()
        snap_a = await store_a.create_twin(TwinSpecInput.model_validate(spec_payload))
        snap_b = await store_b.create_twin(TwinSpecInput.model_validate(spec_payload))
        res_a = await store_a.run_simulation(snap_a.twin_id, params, duration)
        res_b = await store_b.run_simulation(snap_b.twin_id, params, duration)
        await store_a.teardown(snap_a.twin_id)
        await store_b.teardown(snap_b.twin_id)
        return res_a, res_b

    ep_a, ep_b = asyncio.run(_run_pair())
    assert ep_a.state_hash == ep_b.state_hash
    assert ep_a.reported == ep_b.reported
    assert ep_a.drift == ep_b.drift
    assert -160.0 <= ep_a.reported.joints["j1_yaw"] <= 160.0
    assert -90.0 <= ep_a.reported.joints["j2_pitch"] <= 90.0


def test_pluggable_custom_backend_hot_swap() -> None:
    closed_flag = {"closed": False}

    class MockMuJoCoBackend:
        name: str = "mujoco_mock"

        async def initialize(self, machine_data: Dict[str, Any]) -> None:
            return None

        async def run_episode(
            self,
            machine_data: Dict[str, Any],
            reported: ReportedState,
            desired: DesiredState,
            params: SimulationParamsInput,
            duration: float,
        ) -> Tuple[ReportedState, int]:
            return (
                ReportedState(
                    joints=dict(desired.joints),
                    velocities={k: 0.0 for k in desired.joints},
                    sim_time_s=round(reported.sim_time_s + duration, 4),
                    peak_torque_pct=19.5,
                    iso_safety_level="NOMINAL",
                    payload_kg=params.payload_kg,
                ),
                10,
            )

        async def close(self) -> None:
            closed_flag["closed"] = True

    registry = BackendRegistry()
    registry.register("mujoco_mock", MockMuJoCoBackend)
    mcp, _ = create_mcp_server(TwinStore(registry=registry))

    backends = _call(mcp, "list_backends", {})
    assert "mujoco_mock" in backends["backends"]

    created = _call(mcp, "create_twin", {"spec": _mock_two_dof_spec(backend="mujoco_mock")})
    ep = _call(
        mcp,
        "run_simulation",
        {"twin_id": created["twin_id"], "params": {"target_joints": {"j1_yaw": 12.0}}, "duration": 0.5},
    )
    assert ep["backend"] == "mujoco_mock"
    assert ep["drift"]["max_joint_error_deg"] == 0.0

    _call(mcp, "teardown", {"twin_id": created["twin_id"]})
    assert closed_flag["closed"] is True


def test_ditto_policy_enforcement_and_validation_drift_gate() -> None:
    async def _exercise() -> None:
        store = TwinStore()
        ro_spec = TwinSpecInput(
            preset="palletizer_6dof",
            policy=TwinPolicy(owner="auditor", allow_read=True, allow_write=False, allow_execute=False),
        )
        snap = await store.create_twin(ro_spec)
        got = await store.get_state(snap.twin_id)
        assert got.twin_id == snap.twin_id

        with pytest.raises(PermissionError):
            await store.run_simulation(snap.twin_id, SimulationParamsInput(), 0.5)
        await store.teardown(snap.twin_id)

        strict_snap = await store.create_twin(TwinSpecInput(preset="palletizer_6dof", desired_joints={"j1_turret_yaw": 75.0}))
        val = await store.validate(strict_snap.twin_id, ValidationCriteriaInput(max_drift_deg=1.0))
        assert val.passed is False
        assert any("drift" in f.lower() for f in val.criteria_failures)
        await store.teardown(strict_snap.twin_id)

    asyncio.run(_exercise())


def test_mcp_orchestrate_twin_tool() -> None:
    mcp, _ = create_mcp_server()
    created = _call(mcp, "create_twin", {"spec": {"preset": "palletizer_6dof", "backend": "kinematic_trajectory"}})
    twin_id = created["twin_id"]

    orch = _call(mcp, "orchestrate_twin", {"twin_id": twin_id, "mode": "rehearsal"})
    assert orch["overall_status"] == "HARMONIZED"
    assert orch["harness_status"] == "PASS"
    assert len(orch["movements"]) == 5

    _call(mcp, "teardown", {"twin_id": twin_id})
