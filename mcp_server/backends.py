"""Pluggable simulation backend protocol and concrete adapters."""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, List, Protocol, Tuple, runtime_checkable

from harness.validators import evaluate_dynamics_and_safety

from .models import DesiredState, ReportedState, SimulationParamsInput


@runtime_checkable
class SimulationBackend(Protocol):
    """Abstract interface decoupling Digital Twin orchestration from solvers (FMI, MuJoCo, PySim, custom)."""

    name: str

    async def initialize(self, machine_data: Dict[str, Any]) -> None:
        """Prepare solver resources for a newly created twin."""
        ...

    async def run_episode(
        self,
        machine_data: Dict[str, Any],
        reported: ReportedState,
        desired: DesiredState,
        params: SimulationParamsInput,
        duration: float,
    ) -> Tuple[ReportedState, int]:
        """Advance simulation deterministically for `duration` seconds."""
        ...

    async def close(self) -> None:
        """Release underlying physics/solver allocations."""
        ...


class AnalyticalBackend:
    """Deterministic first-order damped kinematic tracker + rigid-body torque backend."""

    name: str = "analytical"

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
        steps = max(1, int(round(duration / params.dt)))
        dt = duration / float(steps)

        joints_meta: Dict[str, Dict[str, Any]] = {
            str(j["name"]): j for j in machine_data.get("joints", []) if "name" in j
        }
        q_cur: Dict[str, float] = {k: float(v) for k, v in reported.joints.items()}
        vel_cur: Dict[str, float] = {}
        for j_name in joints_meta:
            q_cur.setdefault(j_name, 0.0)
            vel_cur[j_name] = float(reported.velocities.get(j_name, 0.0))

        # Clamp response gain safely <= 1.0 per step for strict determinism without overshoot instability
        response_gain = min(0.85, max(0.05, dt / max(0.08, 0.25 * params.damping_scale)))

        for _ in range(steps):
            for j_name, j_meta in joints_meta.items():
                lim = j_meta.get("limits", [-180.0, 180.0])
                lo, hi = float(lim[0]), float(lim[1])
                target = float(desired.joints.get(j_name, q_cur[j_name]))
                prev = q_cur[j_name]
                raw_next = prev + (target - prev) * response_gain
                max_step_delta = float(j_meta.get("max_velocity", 180.0) or 180.0) * dt
                clamped_delta = max(-max_step_delta, min(max_step_delta, raw_next - prev))
                nxt = max(lo, min(hi, prev + clamped_delta))
                vel_cur[j_name] = round((nxt - prev) / dt, 4)
                q_cur[j_name] = round(nxt, 4)

        snapshot_twin = dict(machine_data)
        snapshot_twin["control_trajectory"] = [
            {
                "time_s": round(reported.sim_time_s + duration, 4),
                "step_name": "MCP Simulation Step",
                "joints": dict(q_cur),
            }
        ]
        dyn = evaluate_dynamics_and_safety(
            snapshot_twin,
            payload_kg=params.payload_kg,
            gravity=params.gravity,
            damping_scale=params.damping_scale,
        )

        new_reported = ReportedState(
            joints=q_cur,
            velocities=vel_cur,
            sim_time_s=round(reported.sim_time_s + duration, 4),
            peak_torque_pct=float(dyn["peak_torque_pct"]),
            iso_safety_level=str(dyn["iso_safety_level"]),
            payload_kg=params.payload_kg,
            active_collisions=[],
        )
        return new_reported, steps

    async def close(self) -> None:
        return None


class KinematicTrajectoryBackend:
    """Follows machine `control_trajectory` keyframes with cosine C1 interpolation."""

    name: str = "kinematic_trajectory"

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
        steps = max(1, int(round(duration / params.dt)))
        traj: List[Dict[str, Any]] = machine_data.get("control_trajectory", [])
        joints_meta: Dict[str, Dict[str, Any]] = {
            str(j["name"]): j for j in machine_data.get("joints", []) if "name" in j
        }
        t_end = reported.sim_time_s + duration
        q_cur: Dict[str, float] = {jn: float(reported.joints.get(jn, 0.0)) for jn in joints_meta}
        vel_cur: Dict[str, float] = {jn: 0.0 for jn in joints_meta}

        if traj:
            cycle = float(traj[-1].get("time_s", 1.0) or 1.0)
            t_mod = t_end % cycle if cycle > 0 else 0.0
            k1, k2 = traj[0], traj[-1]
            for idx in range(len(traj) - 1):
                if float(traj[idx]["time_s"]) <= t_mod <= float(traj[idx + 1]["time_s"]):
                    k1, k2 = traj[idx], traj[idx + 1]
                    break
            span = float(k2["time_s"]) - float(k1["time_s"])
            alpha = ((t_mod - float(k1["time_s"])) / span) if span > 0 else 0.0
            ease = 0.5 * (1.0 - math.cos(alpha * math.pi))
            for jn in joints_meta:
                v1 = float((k1.get("joints") or {}).get(jn, q_cur[jn]))
                v2 = float((k2.get("joints") or {}).get(jn, v1))
                nxt = round(v1 + (v2 - v1) * ease, 4)
                vel_cur[jn] = round((nxt - q_cur[jn]) / max(1e-6, duration), 4)
                q_cur[jn] = nxt

        snapshot_twin = dict(machine_data)
        snapshot_twin["control_trajectory"] = [
            {"time_s": round(t_end, 4), "step_name": "Trajectory Episode", "joints": dict(q_cur)}
        ]
        dyn = evaluate_dynamics_and_safety(
            snapshot_twin,
            payload_kg=params.payload_kg,
            gravity=params.gravity,
            damping_scale=params.damping_scale,
        )
        new_reported = ReportedState(
            joints=q_cur,
            velocities=vel_cur,
            sim_time_s=round(t_end, 4),
            peak_torque_pct=float(dyn["peak_torque_pct"]),
            iso_safety_level=str(dyn["iso_safety_level"]),
            payload_kg=params.payload_kg,
            active_collisions=[],
        )
        return new_reported, steps

    async def close(self) -> None:
        return None


BackendFactory = Callable[[], SimulationBackend]


class BackendRegistry:
    """Registry allowing runtime discovery & plugging of FMI/PySim/MuJoCo/custom backends."""

    def __init__(self) -> None:
        self._factories: Dict[str, BackendFactory] = {}
        self.register("analytical", AnalyticalBackend)
        self.register("kinematic_trajectory", KinematicTrajectoryBackend)

    def register(self, name: str, factory: BackendFactory) -> None:
        self._factories[name.strip().lower()] = factory

    def list_backends(self) -> List[str]:
        return sorted(self._factories.keys())

    def create(self, name: str) -> SimulationBackend:
        key = name.strip().lower()
        factory = self._factories.get(key)
        if factory is None:
            raise KeyError(
                f"Unknown simulation backend '{name}'. Available: {', '.join(self.list_backends())}"
            )
        return factory()
