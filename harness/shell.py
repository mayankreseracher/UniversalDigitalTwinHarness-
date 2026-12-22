"""
Unified Engineering & Harness Interactive Terminal Engine.
Drives the Verification Harness, Engineering subsystems (Physics, Kinematics,
Inertia, ROS 2 Micro-DDS, URDF/SDF Exporters), and the Multi-Agent Orchestra
from both the browser IDE terminal (/api/terminal/exec) and CLI REPL (`python -m harness.shell`).
"""

import argparse
import copy
import shlex
import sys
from typing import Any, Dict, List, Optional

from .engineering import (
    build_ros2_topic_snapshot,
    compute_kinematic_health,
    recalculate_inertia_tensors,
    validate_and_export,
)
from .orchestra import run_orchestra
from .presets import MACHINE_PRESETS, get_preset
from .validators import (
    evaluate_dynamics_and_safety,
    run_fault_injection_suite,
    run_full_harness,
    validate_kinematic_tree,
    validate_trajectory,
)

HELP_TEXT = """Universal Digital Twin Engineering & Harness Shell Commands:
  help                                    Show command reference
  status                                  Inspect active machine, physics, and harness health
  presets                                 List available built-in robot/machine presets
  load <preset_key>                       Load a machine preset into the scene & harness
  harness run [--payload KG]              Run full DAG, C0/C1/C2, ISO dynamics & fault harness
  check <tree|traj|dynamics>              Run a specific engineering validator
  probe <overload|limit|estop|sensor|all> Run adversarial fault-injection probes
  physics set [--gravity G] [--friction F] [--damping D] [--payload KG] [--speed MMS]
                                          Configure rigid-body dynamics & payload constraints
  joints                                  Print live joint positions & travel limits
  joint set <joint_name> <value>          Move joint target & re-evaluate kinematics
  inertia recalc                          Recalculate diagonal inertia tensors for all links
  ros topics                              Inspect synchronized ROS 2 Micro-DDS bridge topics
  export <urdf|sdf|json>                  Validate via harness & emit URDF / SDF / JSON
  inject-fault <breach|overload>          Inject synthetic defect to test Harness & Auto-Heal
  orchestra run [mission...]              Conduct 5-agent Orchestra audit across subsystems
  orchestra heal [mission...]             Conduct Orchestra with Auto-Heal & sync fixed twin
  clear                                   Clear terminal buffer"""


def _parse_flag(args: List[str], flag: str) -> Optional[str]:
    if flag in args:
        idx = args.index(flag)
        if idx + 1 < len(args):
            return args[idx + 1]
    return None


def execute_terminal_command(
    command: str,
    machine_data: Optional[Dict[str, Any]] = None,
    physics_state: Optional[Dict[str, Any]] = None,
    joint_values: Optional[Dict[str, float]] = None,
    gemini_advisor: Any = None,
) -> Dict[str, Any]:
    """Safely parse and execute a whitelisted engineering/harness terminal command."""
    cmd_str = (command or "").strip()
    if not cmd_str:
        return {"status": "ok", "output": "", "ui_actions": []}

    try:
        tokens = shlex.split(cmd_str)
    except ValueError as exc:
        return {"status": "error", "output": f"Parse error: {exc}", "ui_actions": []}

    cmd = tokens[0].lower()
    args = tokens[1:]

    raw_twin = copy.deepcopy(machine_data) if machine_data else get_preset("palletizer_6dof")
    if raw_twin is None:
        raw_twin = copy.deepcopy(MACHINE_PRESETS["palletizer_6dof"])
    twin: Dict[str, Any] = raw_twin
    phys = dict(physics_state or {})
    phys.setdefault("gravity", -9.81)
    phys.setdefault("friction", 0.65)
    phys.setdefault("damping", 0.45)
    phys.setdefault("payload_kg", 2.5)
    phys.setdefault("speed_mms", 350.0)
    joints = dict(joint_values or {})

    ui_actions: List[Dict[str, Any]] = []
    result: Dict[str, Any] = {
        "status": "ok",
        "command": cmd_str,
        "output": "",
        "ui_actions": ui_actions,
    }

    payload_kg = float(phys.get("payload_kg", 2.5))
    gravity_mag = abs(float(phys.get("gravity", -9.81))) or 9.81
    damping_scale = max(0.1, float(phys.get("damping", 0.45)) / 0.45)

    if cmd in ("help", "?"):
        result["output"] = HELP_TEXT
        return result

    if cmd == "clear":
        ui_actions.append({"type": "clear_terminal"})
        result["output"] = "Terminal cleared."
        return result

    if cmd in ("presets", "list"):
        lines = ["Available Machine Presets:"]
        for key, item in MACHINE_PRESETS.items():
            lines.append(
                f"  - {key:18s} | {item['machine_name']} ({item.get('degrees_of_freedom', len(item['joints']))} DoF, {item.get('payload_capacity_kg', 25)} kg)"
            )
        result["output"] = "\n".join(lines)
        return result

    if cmd == "load":
        if not args:
            result["status"] = "error"
            result["output"] = "Usage: load <preset_key>  (run 'presets' to list valid keys)"
            return result
        key = args[0]
        loaded = get_preset(key)
        if not loaded:
            result["status"] = "error"
            result["output"] = f"Unknown preset '{key}'. Valid presets: {', '.join(MACHINE_PRESETS.keys())}"
            return result
        report = run_full_harness(loaded, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
        topics = build_ros2_topic_snapshot(loaded, harness_report=report)
        ui_actions.append({"type": "load_preset", "preset": key})
        ui_actions.append({"type": "update_harness_report", "report": report})
        ui_actions.append({"type": "update_ros_topics", "topics": topics})
        result["updated_machine_data"] = loaded
        result["harness_report"] = report
        result["ros2_topics"] = topics
        result["output"] = (
            f"Loaded '{loaded['machine_name']}' ({key}) | Harness: {report['overall_status']} "
            f"({report['summary']['passed']}/{report['summary']['checks_total']} PASS)"
        )
        return result

    if cmd == "status":
        health = compute_kinematic_health(
            twin, joint_values=joints, speed_mms=float(phys["speed_mms"]), payload_kg=payload_kg
        )
        report = run_full_harness(twin, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
        topics = build_ros2_topic_snapshot(twin, harness_report=report)
        ui_actions.append({"type": "update_harness_report", "report": report})
        ui_actions.append({"type": "update_ros_topics", "topics": topics})
        result["harness_report"] = report
        result["ros2_topics"] = topics
        result["output"] = "\n".join(
            [
                f"Active Twin : {health['machine_name']} ({health['link_count']} links, {health['joint_count']} joints)",
                f"Total Mass  : {health['total_mass_kg']} kg | Workspace Reach: {health['envelope_radius_m']} m",
                f"Physics Env : G={phys['gravity']} m/s^2 | mu={phys['friction']} | damping={phys['damping']} | payload={payload_kg}/{health['rated_payload_kg']} kg",
                f"Kinematics  : Jacobian Det={health['jacobian_manipulability']} | Min Live Margin={health['min_live_joint_margin_pct']}%",
                f"Harness QA  : {report['overall_status']} ({report['summary']['passed']}/{report['summary']['checks_total']} PASS | Peak Torque {report['summary']['peak_torque_pct']}%)",
            ]
        )
        return result

    if cmd == "harness":
        custom_payload = _parse_flag(args, "--payload")
        if custom_payload is not None:
            payload_kg = float(custom_payload)
            phys["payload_kg"] = payload_kg
            ui_actions.append({"type": "sync_physics", "physics": phys})
        report = run_full_harness(twin, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
        topics = build_ros2_topic_snapshot(twin, harness_report=report)
        ui_actions.append({"type": "update_harness_report", "report": report})
        ui_actions.append({"type": "update_ros_topics", "topics": topics})
        s = report["summary"]
        lines = [
            f"[HARNESS] {twin.get('machine_name')} -> {report['overall_status']} ({s['passed']}/{s['checks_total']} PASS)",
            f"  Peak Torque: {s['peak_torque_pct']}% | ISO Level: {s['iso_safety_level']} | Min Margin: {s['min_joint_margin_pct']}% | Faults: {s['fault_probes_passed']}",
        ]
        for name, sec in report["results"].items():
            lines.append(f"  - {name:28s}: {sec['status']}")
        result["harness_report"] = report
        result["ros2_topics"] = topics
        result["output"] = "\n".join(lines)
        return result

    if cmd == "check":
        target = (args[0] if args else "tree").lower()
        if target == "tree":
            sec = validate_kinematic_tree(twin)
            result["output"] = (
                f"[TREE] {sec['status']} | Reachable: {sec['reachable_links']}/{sec['link_count']} links | "
                f"Errors: {sec['errors'] or 'None'} | Warnings: {sec['warnings'] or 'None'}"
            )
        elif target in ("traj", "trajectory"):
            sec = validate_trajectory(twin)
            result["output"] = (
                f"[TRAJECTORY] {sec['status']} | {sec['keyframes']} keyframes ({sec['samples_evaluated']} samples @ 50Hz) | "
                f"Max Vel: {sec['max_velocity_pct']}% | Min Margin: {sec['min_margin_pct']}%"
            )
        elif target in ("dyn", "dynamics"):
            sec = evaluate_dynamics_and_safety(twin, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
            result["output"] = (
                f"[DYNAMICS] {sec['status']} | ISO {sec['iso_safety_level']} | Peak Torque: {sec['peak_torque_pct']}% "
                f"| Payload: {sec['payload_kg']}/{sec['rated_payload_kg']} kg"
            )
        else:
            result["status"] = "error"
            result["output"] = "Usage: check <tree|traj|dynamics>"
        return result

    if cmd == "probe":
        mode_arg = (args[0] if args else "all").lower()
        injections = {
            "payload_overload": mode_arg in ("all", "overload"),
            "joint_limit_breach": mode_arg in ("all", "limit"),
            "estop_interlock": mode_arg in ("all", "estop"),
            "sensor_blackout": mode_arg in ("all", "sensor"),
        }
        sec = run_fault_injection_suite(twin, injections=injections)
        lines = [f"[FAULT PROBES] {sec['status']} ({sec['probes_passed']}/{sec['probes_executed']} passed)"]
        for p in sec["probes"]:
            lines.append(f"  * {p['probe']}: {p['status']} — {p['detail']}")
        result["output"] = "\n".join(lines)
        return result

    if cmd == "physics":
        if args and args[0].lower() == "set":
            g = _parse_flag(args, "--gravity")
            f = _parse_flag(args, "--friction")
            d = _parse_flag(args, "--damping")
            p = _parse_flag(args, "--payload")
            sp = _parse_flag(args, "--speed")
            if g is not None:
                phys["gravity"] = float(g)
            if f is not None:
                phys["friction"] = float(f)
            if d is not None:
                phys["damping"] = float(d)
            if p is not None:
                phys["payload_kg"] = float(p)
            if sp is not None:
                phys["speed_mms"] = float(sp)
            ui_actions.append({"type": "sync_physics", "physics": phys})
            report = run_full_harness(
                twin,
                payload_kg=float(phys["payload_kg"]),
                gravity=abs(float(phys["gravity"])) or 9.81,
                damping_scale=max(0.1, float(phys["damping"]) / 0.45),
            )
            ui_actions.append({"type": "update_harness_report", "report": report})
            result["updated_physics"] = phys
            result["harness_report"] = report
            result["output"] = (
                f"Updated physics constraints: G={phys['gravity']}, mu={phys['friction']}, damping={phys['damping']}, "
                f"payload={phys['payload_kg']} kg, speed={phys['speed_mms']} mm/s | Harness: {report['overall_status']}"
            )
            return result
        result["output"] = (
            f"Physics: G={phys['gravity']} m/s^2, friction={phys['friction']}, damping={phys['damping']}, "
            f"payload={phys['payload_kg']} kg, speed={phys['speed_mms']} mm/s"
        )
        return result

    if cmd == "joints":
        lines = ["Active Kinematic Joints:"]
        for j in twin.get("joints", []):
            jn = j["name"]
            val = joints.get(jn, 0.0)
            lim = j.get("limits", [-180, 180])
            lines.append(f"  - {jn:22s}: {val:7.2f}  limits={lim} torque_max={j.get('max_torque_nm', 100)} Nm")
        result["output"] = "\n".join(lines)
        return result

    if cmd == "joint":
        if len(args) >= 3 and args[0].lower() == "set":
            j_name = args[1]
            try:
                val = float(args[2])
            except ValueError:
                result["status"] = "error"
                result["output"] = f"Invalid joint value '{args[2]}'."
                return result
            matched = next((j for j in twin.get("joints", []) if j["name"] == j_name), None)
            if not matched:
                result["status"] = "error"
                result["output"] = f"Unknown joint '{j_name}'. Available: {', '.join(j['name'] for j in twin.get('joints', []))}"
                return result
            joints[j_name] = val
            ui_actions.append({"type": "set_joint", "joint_name": j_name, "value": val})
            lo, hi = matched.get("limits", [-180, 180])
            note = " (EXCEEDS HARD LIMIT!)" if (val < lo or val > hi) else ""
            result["updated_joints"] = joints
            result["output"] = f"Commanded {j_name} = {val}{note} (limits {matched.get('limits')})."
            return result
        result["status"] = "error"
        result["output"] = "Usage: joint set <joint_name> <value>"
        return result

    if cmd == "inertia":
        updated = recalculate_inertia_tensors(twin)
        report = run_full_harness(updated, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
        ui_actions.append({"type": "update_machine_data", "machine_data": updated})
        ui_actions.append({"type": "update_harness_report", "report": report})
        result["updated_machine_data"] = updated
        result["harness_report"] = report
        result["output"] = f"Recalculated inertia tensors across {len(updated['links'])} links. Harness status: {report['overall_status']}."
        return result

    if cmd == "ros":
        topics = build_ros2_topic_snapshot(twin)
        ui_actions.append({"type": "update_ros_topics", "topics": topics})
        lines = ["ROS 2 Micro-DDS Live Topic Bus:"]
        for t in topics:
            lines.append(f"  {t['topic']:32s} | {t['msg_type']:26s} | {t['rate']:10s} | {t['status']}")
        result["ros2_topics"] = topics
        result["output"] = "\n".join(lines)
        return result

    if cmd == "export":
        fmt = (args[0] if args else "urdf").lower()
        if fmt not in ("urdf", "sdf", "json"):
            result["status"] = "error"
            result["output"] = "Usage: export <urdf|sdf|json>"
            return result
        exp = validate_and_export(twin, fmt=fmt, payload_kg=payload_kg)
        ui_actions.append({"type": "show_export", "format": fmt})
        ui_actions.append({"type": "update_harness_report", "report": exp["harness_report"]})
        preview = "\n".join(exp["content"].splitlines()[:18])
        result["harness_report"] = exp["harness_report"]
        result["export"] = exp
        result["output"] = (
            f"[HARNESS-GATED EXPORT] Format: {fmt.upper()} | QA: {exp['harness_status']} ({exp['checks_passed']}) | "
            f"Size: {exp['byte_size']} B\n--- Preview ---\n{preview}"
        )
        return result

    if cmd == "inject-fault":
        defect = (args[0] if args else "breach").lower()
        if defect == "breach":
            if twin.get("joints") and twin.get("control_trajectory"):
                target_j = twin["joints"][1] if len(twin["joints"]) > 1 else twin["joints"][0]
                hi = float(target_j.get("limits", [-180, 180])[1])
                kf = twin["control_trajectory"][min(2, len(twin["control_trajectory"]) - 1)]
                kf.setdefault("joints", {})[target_j["name"]] = round(hi + 18.0, 2)
            report = run_full_harness(twin, payload_kg=payload_kg, gravity=gravity_mag, damping_scale=damping_scale)
            ui_actions.append({"type": "update_machine_data", "machine_data": twin})
            ui_actions.append({"type": "update_harness_report", "report": report})
            result["updated_machine_data"] = twin
            result["harness_report"] = report
            result["output"] = (
                f"[FAULT INJECTED] Pushed trajectory keyframe +18 deg beyond hard limits.\n"
                f"Harness caught defect -> Status: {report['overall_status']} (Run 'orchestra heal' to auto-repair!)"
            )
            return result
        if defect == "overload":
            rated = float(twin.get("payload_capacity_kg", 25.0) or 25.0)
            phys["payload_kg"] = round(rated * 1.5, 1)
            report = run_full_harness(twin, payload_kg=float(phys["payload_kg"]), gravity=gravity_mag, damping_scale=damping_scale)
            ui_actions.append({"type": "sync_physics", "physics": phys})
            ui_actions.append({"type": "update_harness_report", "report": report})
            result["updated_physics"] = phys
            result["harness_report"] = report
            result["output"] = (
                f"[FAULT INJECTED] Set payload to {phys['payload_kg']} kg (1.5x rated {rated} kg).\n"
                f"Harness caught overload -> Status: {report['overall_status']} (Run 'orchestra heal' to auto-derate!)"
            )
            return result
        result["status"] = "error"
        result["output"] = "Usage: inject-fault <breach|overload>"
        return result

    if cmd == "orchestra":
        sub = (args[0] if args else "run").lower()
        mode = "auto_heal" if sub == "heal" else "rehearsal"
        mission_args = args[1:] if args and args[0].lower() in ("run", "heal") else args
        mission = " ".join(mission_args).strip() or "Verify active cell, kinematics, dynamics, faults, and ROS 2 sync"
        orch = run_orchestra(
            twin,
            mission=mission,
            mode=mode,
            payload_kg=payload_kg,
            speed_mms=float(phys["speed_mms"]),
            gravity=gravity_mag,
            damping_scale=damping_scale,
            joint_values=joints,
            gemini_advisor=gemini_advisor,
        )
        ui_actions.append({"type": "update_orchestra_report", "report": orch})
        ui_actions.append({"type": "update_harness_report", "report": orch["harness_report"]})
        ui_actions.append({"type": "update_ros_topics", "topics": orch["ros2_topics"]})
        if "healed_machine_data" in orch:
            ui_actions.append({"type": "update_machine_data", "machine_data": orch["healed_machine_data"]})
            result["updated_machine_data"] = orch["healed_machine_data"]
        if orch.get("healed_payload_kg") is not None and orch["healed_payload_kg"] != payload_kg:
            phys["payload_kg"] = orch["healed_payload_kg"]
            ui_actions.append({"type": "sync_physics", "physics": phys})
            result["updated_physics"] = phys

        lines = [f"[ORCHESTRA {orch['overall_status']}] {orch['conductor_verdict']}"]
        for m in orch["movements"]:
            lines.append(f"  Movement {m['movement']} | {m['agent_name']:22s} | {m['status']:4s} | {m['summary']}")
        if orch.get("healed_changes"):
            lines.append("  Auto-Heal Actions:")
            for ch in orch["healed_changes"]:
                lines.append(f"    + {ch}")
        result["orchestra_report"] = orch
        result["harness_report"] = orch["harness_report"]
        result["ros2_topics"] = orch["ros2_topics"]
        result["output"] = "\n".join(lines)
        return result

    result["status"] = "error"
    result["output"] = f"Unknown command '{cmd}'. Type 'help' to see available commands."
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive Universal Digital Twin Engineering Shell")
    parser.add_argument("--preset", default="palletizer_6dof", help="Initial twin preset key")
    parser.add_argument("-c", "--command", help="Run a single command and exit")
    args = parser.parse_args()

    init_twin = get_preset(args.preset) or get_preset("palletizer_6dof")
    if init_twin is None:
        init_twin = copy.deepcopy(MACHINE_PRESETS["palletizer_6dof"])
    twin: Dict[str, Any] = init_twin
    phys = {"gravity": -9.81, "friction": 0.65, "damping": 0.45, "payload_kg": 2.5, "speed_mms": 350.0}
    joints: Dict[str, float] = {}

    if args.command:
        res = execute_terminal_command(args.command, twin, phys, joints)
        print(res["output"])
        return 0 if res["status"] != "error" else 1

    print(f"Digital Twin Engineering Shell ready ({twin['machine_name']}). Type 'help' or 'exit'.")
    while True:
        try:
            line = input("twin@harness> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.lower() in ("exit", "quit"):
            break
        res = execute_terminal_command(line, twin, phys, joints)
        if "updated_machine_data" in res:
            twin = res["updated_machine_data"]
        if "updated_physics" in res:
            phys = res["updated_physics"]
        if "updated_joints" in res:
            joints = res["updated_joints"]
        if res["output"]:
            print(res["output"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
