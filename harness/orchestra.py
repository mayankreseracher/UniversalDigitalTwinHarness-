"""
AI Agent Orchestra Engine ("Symphonic Multi-Agent Coordination"):
Coordinates specialized engineering agents under a Maestro Conductor:
  1. Maestro Conductor     — Mission decomposition, movement gating & final verdict
  2. Genius Kitty CRI      — Kinematic DAG, joint travel & trajectory continuity
  3. Gazebo / Fury Core    — Rigid-body dynamics, payload & FEA torque saturation
  4. Wazuh Guardian        — Adversarial fault injection & ISO 10218-1 safety interlocks
  5. ArtistKitty Toolchain — Inertia tensor calibration, URDF/SDF & ROS 2 topic sync
Optionally supports Auto-Heal mode to repair out-of-range joints, timestamps, and overloads.
"""

import copy
import math
import time
import uuid
from typing import Any, Callable, Dict, List, Optional

from .engineering import (
    build_ros2_topic_snapshot,
    compute_kinematic_health,
    export_urdf_xml,
    recalculate_inertia_tensors,
)
from .validators import (
    evaluate_dynamics_and_safety,
    run_fault_injection_suite,
    run_full_harness,
    validate_kinematic_tree,
    validate_trajectory,
)


def _auto_heal_twin(
    machine_data: Dict[str, Any],
    payload_kg: float,
) -> Dict[str, Any]:
    """Repair recoverable kinematic, inertial, and overload defects cleanly."""
    healed = recalculate_inertia_tensors(copy.deepcopy(machine_data))
    changes: List[str] = []

    joints_by_name = {j["name"]: j for j in healed.get("joints", []) if "name" in j}
    traj = healed.get("control_trajectory", [])

    # 1. Fix monotonic timestamps and keep joints inside >=14% margin of travel limits
    prev_t = 0.0
    for idx, kf in enumerate(traj):
        t = float(kf.get("time_s", idx * 1.5))
        if idx == 0 and t < 0:
            t = 0.0
            kf["time_s"] = 0.0
            changes.append("Reset negative initial timestamp to 0.0s.")
        elif idx > 0 and t <= prev_t:
            t = round(prev_t + 1.5, 3)
            kf["time_s"] = t
            changes.append(f"Normalized non-monotonic timestamp on step '{kf.get('step_name', idx)}' -> {t}s.")
        prev_t = t

        for j_name, val in list((kf.get("joints") or {}).items()):
            j_meta = joints_by_name.get(j_name)
            if not j_meta:
                continue
            lo, hi = [float(x) for x in j_meta.get("limits", [-180, 180])]
            span = max(1e-6, hi - lo)
            safe_lo = lo + 0.14 * span
            safe_hi = hi - 0.14 * span
            fval = float(val)
            if safe_lo < safe_hi and (fval < safe_lo or fval > safe_hi):
                clamped = round(max(safe_lo, min(safe_hi, fval)), 2)
                kf["joints"][j_name] = clamped
                changes.append(
                    f"CRI Auto-Heal clamped '{j_name}' in '{kf.get('step_name', idx)}' from {fval} to {clamped} (safe 14% buffer)."
                )

    # 1b. Stretch segment timing when cosine peak velocity exceeds 90% of joint max_velocity
    shift_acc = 0.0
    for idx in range(1, len(traj)):
        cur_t = float(traj[idx].get("time_s", 0.0)) + shift_acc
        prev_kf = traj[idx - 1]
        prev_step_t = float(prev_kf.get("time_s", 0.0))
        dt = max(0.05, cur_t - prev_step_t)

        req_dt = dt
        for j_name, j_meta in joints_by_name.items():
            v1 = float((prev_kf.get("joints") or {}).get(j_name, 0.0))
            v2 = float((traj[idx].get("joints") or {}).get(j_name, v1))
            max_v = float(j_meta.get("max_velocity", 180.0) or 180.0)
            needed = (abs(v2 - v1) * math.pi * 0.5) / max(1e-3, 0.85 * max_v)
            if needed > req_dt:
                req_dt = needed

        if req_dt > dt + 1e-3:
            extra = round(req_dt - dt, 2)
            shift_acc += extra
            cur_t = round(prev_step_t + req_dt, 2)
            changes.append(
                f"CRI C1 Pacer extended '{traj[idx].get('step_name', idx)}' +{extra}s to eliminate velocity spike."
            )
        traj[idx]["time_s"] = round(cur_t, 3)

    # 2. Derate payload if over rated capacity
    rated = float(healed.get("payload_capacity_kg", 25.0) or 25.0)
    healed_payload = payload_kg
    if payload_kg > rated:
        healed_payload = round(rated * 0.85, 2)
        changes.append(
            f"Gazebo Load Governor derated active payload from {payload_kg} kg to {healed_payload} kg (85% of rated {rated} kg)."
        )

    return {
        "healed_machine_data": healed,
        "healed_payload_kg": healed_payload,
        "changes": changes,
    }


def run_orchestra(
    machine_data: Dict[str, Any],
    mission: str = "Verify full kinematic envelope, dynamics, safety interlocks, and ROS 2 sync",
    mode: str = "rehearsal",
    payload_kg: float = 2.5,
    speed_mms: float = 350.0,
    gravity: float = 9.81,
    damping_scale: float = 1.0,
    joint_values: Optional[Dict[str, float]] = None,
    gemini_advisor: Optional[Callable[[str], Optional[Dict[str, Any]]]] = None,
) -> Dict[str, Any]:
    """
    Execute the 5-agent Orchestra over the active Digital Twin and Harness.
    Returns structured agent movements, inter-agent message bus, harness report,
    ROS 2 topics snapshot, and (for auto_heal mode) repaired machine data.
    """
    started = time.perf_counter()
    run_id = f"orch-{uuid.uuid4().hex[:8]}"
    work_twin = copy.deepcopy(machine_data)
    active_payload = float(payload_kg)
    movements: List[Dict[str, Any]] = []
    agent_bus: List[Dict[str, str]] = []

    def emit_bus(sender: str, recipient: str, cue: str, detail: str) -> None:
        agent_bus.append(
            {
                "sender": sender,
                "recipient": recipient,
                "cue": cue,
                "detail": detail,
            }
        )

    # ------------------------------------------------------------------
    # Movement I: Maestro Conductor — Score Decomposition & Cue Routing
    # ------------------------------------------------------------------
    t0 = time.perf_counter()
    conductor_note = f"Conducting '{mode}' session on '{work_twin.get('machine_name', 'Twin')}' ({work_twin.get('degrees_of_freedom', len(work_twin.get('joints', [])))}-DoF)."
    if gemini_advisor:
        try:
            ai_hint = gemini_advisor(
                f"Mission: {mission} | Twin: {work_twin.get('machine_name')} | Payload: {active_payload}kg | Speed: {speed_mms}mm/s"
            )
            if isinstance(ai_hint, dict) and ai_hint.get("agent_summary"):
                conductor_note = str(ai_hint["agent_summary"])
        except Exception:
            pass

    emit_bus(
        "Maestro Conductor",
        "Ensemble",
        "DOWNBEAT",
        f"Mission queued: '{mission}' (mode={mode}, payload={active_payload}kg, G={gravity} m/s^2).",
    )
    movements.append(
        {
            "movement": 1,
            "agent_id": "conductor",
            "agent_name": "Maestro Conductor",
            "chair": "Score & Arbitrator",
            "status": "PASS",
            "duration_ms": round((time.perf_counter() - t0) * 1000, 2),
            "summary": conductor_note,
            "metrics": {"mode": mode, "mission": mission},
        }
    )

    # ------------------------------------------------------------------
    # Movement II: Genius Kitty CRI — Kinematic Tree & Trajectory C1/C2
    # ------------------------------------------------------------------
    t1 = time.perf_counter()
    tree_res = validate_kinematic_tree(work_twin)
    traj_res = validate_trajectory(work_twin)
    k_health = compute_kinematic_health(
        work_twin, joint_values=joint_values, speed_mms=speed_mms, payload_kg=active_payload
    )
    cri_status = "FAIL" if "FAIL" in (tree_res["status"], traj_res["status"]) else (
        "WARN" if "WARN" in (tree_res["status"], traj_res["status"]) else "PASS"
    )
    cri_summary = (
        f"DAG {tree_res['reachable_links']}/{tree_res['link_count']} links | "
        f"Trajectory margin {traj_res['min_margin_pct']}% | Jac Det {k_health['jacobian_manipulability']}."
    )
    emit_bus("Genius Kitty CRI", "Gazebo / Fury Core", "CUE_DYNAMICS", cri_summary)
    movements.append(
        {
            "movement": 2,
            "agent_id": "kinematics",
            "agent_name": "Genius Kitty CRI",
            "chair": "Kinematics & Path",
            "status": cri_status,
            "duration_ms": round((time.perf_counter() - t1) * 1000, 2),
            "summary": cri_summary,
            "metrics": {
                "reachable_links": tree_res["reachable_links"],
                "min_margin_pct": traj_res["min_margin_pct"],
                "max_velocity_pct": traj_res["max_velocity_pct"],
                "jacobian_det": k_health["jacobian_manipulability"],
            },
        }
    )

    # ------------------------------------------------------------------
    # Movement III: Gazebo / Fury Core — Rigid-Body Dynamics & FEA
    # ------------------------------------------------------------------
    t2 = time.perf_counter()
    dyn_res = evaluate_dynamics_and_safety(
        work_twin, payload_kg=active_payload, gravity=gravity, damping_scale=damping_scale
    )
    dyn_summary = (
        f"ISO {dyn_res['iso_safety_level']} | Peak torque {dyn_res['peak_torque_pct']}% | "
        f"Payload {active_payload}/{dyn_res['rated_payload_kg']} kg."
    )
    emit_bus("Gazebo / Fury Core", "Wazuh Guardian", "CUE_FAULTS", dyn_summary)
    movements.append(
        {
            "movement": 3,
            "agent_id": "physics",
            "agent_name": "Gazebo / Fury Core",
            "chair": "Physics & FEA",
            "status": dyn_res["status"],
            "duration_ms": round((time.perf_counter() - t2) * 1000, 2),
            "summary": dyn_summary,
            "metrics": {
                "peak_torque_pct": dyn_res["peak_torque_pct"],
                "iso_safety_level": dyn_res["iso_safety_level"],
            },
        }
    )

    # ------------------------------------------------------------------
    # Movement IV: Wazuh Guardian — Adversarial Fault-Injection Probes
    # ------------------------------------------------------------------
    t3 = time.perf_counter()
    fault_res = run_fault_injection_suite(work_twin)
    wazuh_summary = f"Fault probes {fault_res['probes_passed']}/{fault_res['probes_executed']} verified (2x overload, limit breach, E-Stop, sensor dropout)."
    emit_bus("Wazuh Guardian", "ArtistKitty Toolchain", "CUE_EXPORT", wazuh_summary)
    movements.append(
        {
            "movement": 4,
            "agent_id": "safety",
            "agent_name": "Wazuh Guardian",
            "chair": "Safety & Fault Adversary",
            "status": fault_res["status"],
            "duration_ms": round((time.perf_counter() - t3) * 1000, 2),
            "summary": wazuh_summary,
            "metrics": {
                "probes_passed": fault_res["probes_passed"],
                "probes_executed": fault_res["probes_executed"],
            },
        }
    )

    # ------------------------------------------------------------------
    # Optional Resolution Pass if mode == 'auto_heal' and issues detected
    # ------------------------------------------------------------------
    healed_changes: List[str] = []
    healed_twin: Optional[Dict[str, Any]] = None
    preliminary_fail = any(m["status"] in ("FAIL", "WARN") for m in movements)
    if mode.lower() == "auto_heal" and preliminary_fail:
        heal_res = _auto_heal_twin(work_twin, active_payload)
        work_twin = heal_res["healed_machine_data"]
        active_payload = heal_res["healed_payload_kg"]
        healed_changes = heal_res["changes"]
        healed_twin = work_twin
        if healed_changes:
            emit_bus(
                "Maestro Conductor",
                "Ensemble",
                "AUTO_HEAL_SYNC",
                f"Applied {len(healed_changes)} corrective tuning adjustment(s) and re-evaluating harness.",
            )

    # Final integrated harness report
    final_harness = run_full_harness(
        work_twin, payload_kg=active_payload, gravity=gravity, damping_scale=damping_scale
    )
    if healed_changes:
        res_map = final_harness["results"]
        t_h = res_map["kinematic_tree"]
        tr_h = res_map["trajectory_continuity"]
        d_h = res_map["dynamics_and_iso_safety"]
        f_h = res_map["fault_injection_resilience"]
        movements[1]["status"] = "FAIL" if "FAIL" in (t_h["status"], tr_h["status"]) else (
            "WARN" if "WARN" in (t_h["status"], tr_h["status"]) else "PASS"
        )
        movements[1]["summary"] = (
            f"DAG {t_h['reachable_links']}/{t_h['link_count']} links | "
            f"Healed margin {tr_h['min_margin_pct']}% | Max Vel {tr_h['max_velocity_pct']}%."
        )
        movements[2]["status"] = d_h["status"]
        movements[2]["summary"] = (
            f"ISO {d_h['iso_safety_level']} | Healed torque {d_h['peak_torque_pct']}% | "
            f"Payload {active_payload}/{d_h['rated_payload_kg']} kg."
        )
        movements[3]["status"] = f_h["status"]
        movements[3]["summary"] = f"Fault probes {f_h['probes_passed']}/{f_h['probes_executed']} verified post-heal."

    # ------------------------------------------------------------------
    # Movement V: ArtistKitty Toolchain — Inertia, URDF & ROS 2 Sync
    # ------------------------------------------------------------------
    t4 = time.perf_counter()
    urdf_xml = export_urdf_xml(work_twin)
    ros_topics = build_ros2_topic_snapshot(work_twin, harness_report=final_harness)
    tool_summary = f"URDF verified ({len(urdf_xml.encode('utf-8'))} B) | {len(ros_topics)} ROS 2 Micro-DDS topics synced."
    emit_bus("ArtistKitty Toolchain", "Maestro Conductor", "FINALE_READY", tool_summary)
    movements.append(
        {
            "movement": 5,
            "agent_id": "toolchain",
            "agent_name": "ArtistKitty Toolchain",
            "chair": "CAD, Inertia & ROS 2",
            "status": "PASS" if final_harness["overall_status"] != "FAIL" else "WARN",
            "duration_ms": round((time.perf_counter() - t4) * 1000, 2),
            "summary": tool_summary,
            "metrics": {
                "urdf_bytes": len(urdf_xml.encode("utf-8")),
                "ros_topic_count": len(ros_topics),
            },
        }
    )

    overall_status = final_harness["overall_status"]
    harmony_label = (
        "HARMONIZED" if overall_status == "PASS" else ("DISCORDANT" if overall_status == "WARN" else "HALTED")
    )
    finale_msg = (
        f"Orchestra Finale: {harmony_label} ({final_harness['summary']['passed']}/{final_harness['summary']['checks_total']} Harness PASS, "
        f"Peak Torque {final_harness['summary']['peak_torque_pct']}%)."
    )
    emit_bus("Maestro Conductor", "Operator", "FINALE_VERDICT", finale_msg)

    report: Dict[str, Any] = {
        "run_id": run_id,
        "machine_name": work_twin.get("machine_name", "Active Twin"),
        "mission": mission,
        "mode": mode,
        "overall_status": harmony_label,
        "harness_status": overall_status,
        "duration_ms": round((time.perf_counter() - started) * 1000, 2),
        "conductor_verdict": finale_msg,
        "movements": movements,
        "agent_bus": agent_bus,
        "harness_report": final_harness,
        "ros2_topics": ros_topics,
        "kinematic_health": k_health,
        "healed_changes": healed_changes,
        "healed_payload_kg": active_payload,
    }
    if healed_twin is not None:
        report["healed_machine_data"] = healed_twin
    report["ros2_topics"] = build_ros2_topic_snapshot(
        work_twin, harness_report=final_harness, orchestra_report=report
    )
    return report
