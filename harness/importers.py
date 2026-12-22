"""CSV Synthetic Data (SDG) trajectory importers and schema validation."""

import csv
import io
from typing import Any, Dict, List, Tuple


def parse_sdg_csv_trajectory(
    csv_text: str,
    joint_names: List[str] | None = None,
) -> Dict[str, Any]:
    """
    Parse Kimi K3 / telemetry CSV into canonical `control_trajectory` keyframes.

    Expected column conventions:
      - timestamp_ms OR time_s
      - j1..jN OR exact joint names matching the robot schema
      - optional gripper_state (0/1), step_name / phase
    """
    if not csv_text or not csv_text.strip():
        raise ValueError("CSV input is empty.")

    reader = csv.DictReader(io.StringIO(csv_text.strip()))
    if not reader.fieldnames:
        raise ValueError("CSV header row is missing.")

    headers = [h.strip() for h in reader.fieldnames if h]
    rows = list(reader)
    if not rows:
        raise ValueError("CSV contains headers but zero data rows.")

    default_arm_joints = [
        "j1_turret_yaw",
        "j2_shoulder_pitch",
        "j3_elbow_pitch",
        "j4_wrist_pitch",
        "j5_wrist_roll",
        "j6_tool_flange",
    ]
    target_joints = joint_names or default_arm_joints

    keyframes: List[Dict[str, Any]] = []
    for idx, row in enumerate(rows):
        clean_row = {k.strip(): (v.strip() if isinstance(v, str) else v) for k, v in row.items() if k}

        # Parse time in seconds
        if "time_s" in clean_row and clean_row["time_s"] != "":
            time_s = float(clean_row["time_s"])
        elif "timestamp_ms" in clean_row and clean_row["timestamp_ms"] != "":
            time_s = float(clean_row["timestamp_ms"]) / 1000.0
        else:
            time_s = idx * 0.5

        joints: Dict[str, float] = {}
        # Try exact joint names first, then shorthand j1..j6 mapping
        for j_idx, j_name in enumerate(target_joints):
            short_key = f"j{j_idx + 1}"
            if j_name in clean_row and clean_row[j_name] != "":
                joints[j_name] = float(clean_row[j_name])
            elif short_key in clean_row and clean_row[short_key] != "":
                joints[j_name] = float(clean_row[short_key])

        # Also capture any extra explicit joint columns
        for col, val in clean_row.items():
            if col.startswith("j") and col not in ("timestamp_ms",) and col not in joints and val != "":
                # Skip j1..j6 if already mapped to full names
                if col[1:].isdigit() and int(col[1:]) <= len(target_joints):
                    continue
                try:
                    joints[col] = float(val)
                except ValueError:
                    pass

        gripper = 0
        if "gripper_state" in clean_row and clean_row["gripper_state"] != "":
            gripper = int(float(clean_row["gripper_state"]))
        elif "gripper" in clean_row and clean_row["gripper"] != "":
            gripper = int(float(clean_row["gripper"]))

        step_name = clean_row.get("step_name") or (
            "Grasp Workpiece" if gripper == 1 else f"SDG Waypoint {idx + 1}"
        )

        keyframes.append({
            "time_s": round(time_s, 3),
            "step_name": step_name,
            "joints": joints,
            "gripper": gripper,
        })

    # Ensure monotonic sorted timestamps
    keyframes.sort(key=lambda kf: kf["time_s"])
    return {
        "row_count": len(keyframes),
        "duration_s": keyframes[-1]["time_s"] if keyframes else 0.0,
        "columns_detected": headers,
        "control_trajectory": keyframes,
    }


def validate_twin_schema(machine_data: Any) -> Tuple[bool, List[str]]:
    """Validate structural keys of a Digital Twin JSON specification."""
    errors: List[str] = []
    if not isinstance(machine_data, dict):
        return False, ["Machine payload must be a JSON object."]

    for req_key in ("machine_name", "links", "joints"):
        if req_key not in machine_data:
            errors.append(f"Missing required field '{req_key}'.")

    if not isinstance(machine_data.get("links"), list) or len(machine_data.get("links", [])) == 0:
        errors.append("'links' must be a non-empty list.")
    if not isinstance(machine_data.get("joints"), list):
        errors.append("'joints' must be a list.")

    return len(errors) == 0, errors
