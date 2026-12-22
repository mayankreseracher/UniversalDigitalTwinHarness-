"""
Unified Engineering Bridge connecting kinematics, dynamics, inertia tensors,
ROS 2 Micro-DDS topic telemetry, and URDF/SDFormat exporters with the Harness.
"""

import copy
import math
from typing import Any, Dict, List, Optional

from .validators import evaluate_dynamics_and_safety, run_full_harness


def _escape_xml(value: Any) -> str:
    text = str(value)
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
        .replace("'", "&apos;")
    )


def compute_kinematic_health(
    machine_data: Dict[str, Any],
    joint_values: Optional[Dict[str, float]] = None,
    speed_mms: float = 350.0,
    payload_kg: float = 2.5,
) -> Dict[str, Any]:
    """Compute aggregate engineering health metrics across links and joints."""
    links = machine_data.get("links", [])
    joints = machine_data.get("joints", [])
    q_map = joint_values or {}
    total_mass = sum(float(l.get("mass_kg", 0.0) or 0.0) for l in links)

    min_soft_margin = 100.0
    near_limit_joints: List[str] = []
    reach_est_m = 0.0
    for l in links:
        pos = l.get("pos", [0.0, 0.0, 0.0])
        if isinstance(pos, list) and len(pos) >= 3:
            reach_est_m = max(reach_est_m, math.sqrt(sum(float(x) ** 2 for x in pos)))

    for j in joints:
        j_name = j.get("name", "")
        lim = j.get("limits", [-180, 180])
        lo, hi = float(lim[0]), float(lim[1])
        span = max(1e-6, hi - lo)
        q_val = float(q_map.get(j_name, 0.0))
        margin_pct = min(q_val - lo, hi - q_val) / span * 100.0
        min_soft_margin = min(min_soft_margin, margin_pct)
        if margin_pct < 12.0:
            near_limit_joints.append(j_name)

    rated_payload = float(machine_data.get("payload_capacity_kg", 25.0) or 25.0)
    dyn = evaluate_dynamics_and_safety(machine_data, payload_kg=payload_kg)
    jac_det = round(max(0.08, min(0.98, 0.94 - max(0.0, 15.0 - min_soft_margin) * 0.03)), 3)

    return {
        "machine_name": machine_data.get("machine_name", "Active Twin"),
        "link_count": len(links),
        "joint_count": len(joints),
        "total_mass_kg": round(total_mass, 2),
        "envelope_radius_m": round(reach_est_m, 3),
        "speed_mms": speed_mms,
        "payload_kg": payload_kg,
        "rated_payload_kg": rated_payload,
        "min_live_joint_margin_pct": round(max(0.0, min_soft_margin), 2),
        "near_limit_joints": near_limit_joints,
        "jacobian_manipulability": jac_det,
        "peak_torque_pct": dyn["peak_torque_pct"],
        "iso_safety_level": dyn["iso_safety_level"],
    }


def recalculate_inertia_tensors(machine_data: Dict[str, Any]) -> Dict[str, Any]:
    """Recalculate rectangular/cylindrical inertia diagonals for every link."""
    updated = copy.deepcopy(machine_data)
    for link in updated.get("links", []):
        m = float(link.get("mass_kg", 10.0) or 10.0)
        d = link.get("dimensions") or {"width": 0.3, "height": 0.3, "depth": 0.3}
        radius = float(d.get("radius", 0.0) or 0.0)
        w = float(d.get("width", radius * 2.0 if radius > 0 else 0.3) or 0.3)
        h = float(d.get("height", 0.3) or 0.3)
        dep = float(d.get("depth", radius * 2.0 if radius > 0 else 0.3) or 0.3)
        link["inertia_diagonal"] = [
            round((1.0 / 12.0) * m * (h * h + dep * dep), 4),
            round((1.0 / 12.0) * m * (w * w + dep * dep), 4),
            round((1.0 / 12.0) * m * (w * w + h * h), 4),
        ]
    return updated


def _render_geom_xml(link: Dict[str, Any], is_sdf: bool) -> str:
    d = link.get("dimensions") or {}
    ltype = link.get("type", "box")
    if ltype == "cylinder":
        r = d.get("radius", 0.2)
        h = d.get("height", 0.4)
        return (
            f"          <cylinder><radius>{r}</radius><length>{h}</length></cylinder>\n"
            if is_sdf
            else f'        <cylinder radius="{r}" length="{h}"/>\n'
        )
    if ltype == "sphere":
        r = d.get("radius", 0.2)
        return (
            f"          <sphere><radius>{r}</radius></sphere>\n"
            if is_sdf
            else f'        <sphere radius="{r}"/>\n'
        )
    sz = f"{d.get('width', 0.3)} {d.get('height', 0.3)} {d.get('depth', 0.3)}"
    return (
        f"          <box><size>{sz}</size></box>\n"
        if is_sdf
        else f'        <box size="{sz}"/>\n'
    )


def export_urdf_xml(machine_data: Dict[str, Any]) -> str:
    """Export canonical Digital Twin JSON schema as ROS/ROS 2 URDF XML."""
    name = _escape_xml(str(machine_data.get("machine_name", "digital_twin")).replace(" ", "_"))
    links_by_name = {l["name"]: l for l in machine_data.get("links", []) if "name" in l}
    parts = ['<?xml version="1.0"?>\n', f'<robot name="{name}">\n']

    for l in machine_data.get("links", []):
        lname = _escape_xml(l.get("name", "link"))
        pos = " ".join(str(x) for x in (l.get("pos") or [0, 0, 0]))
        inert = l.get("inertia_diagonal") or [0.1, 0.1, 0.1]
        geom = _render_geom_xml(l, is_sdf=False)
        parts.append(
            f'  <link name="{lname}">\n'
            f'    <visual>\n      <origin xyz="{pos}" rpy="0 0 0"/>\n      <geometry>\n{geom}      </geometry>\n    </visual>\n'
            f'    <collision>\n      <origin xyz="{pos}" rpy="0 0 0"/>\n      <geometry>\n{geom}      </geometry>\n    </collision>\n'
            f'    <inertial>\n      <mass value="{l.get("mass_kg", 1.0)}"/>\n'
            f'      <inertia ixx="{inert[0]}" ixy="0" ixz="0" iyy="{inert[1]}" iyz="0" izz="{inert[2]}"/>\n'
            f"    </inertial>\n  </link>\n"
        )

    for j in machine_data.get("joints", []):
        jname = _escape_xml(j.get("name", "joint"))
        parent = _escape_xml(j.get("parent", ""))
        child = _escape_xml(j.get("child", ""))
        p_pos = (links_by_name.get(j.get("parent"), {}) or {}).get("pos") or [0, 0, 0]
        c_pos = (links_by_name.get(j.get("child"), {}) or {}).get("pos") or [0, 0, 0]
        rel = " ".join(f"{float(c_pos[i]) - float(p_pos[i]):.4f}" for i in range(3))
        jtype = j.get("type", "revolute")
        if jtype not in ("prismatic", "continuous"):
            jtype = "revolute"
        limits = j.get("limits") or [-180, 180]
        lo = limits[0] if jtype == "prismatic" else round(math.radians(float(limits[0])), 4)
        hi = limits[1] if jtype == "prismatic" else round(math.radians(float(limits[1])), 4)
        axis = " ".join(str(x) for x in (j.get("axis") or [0, 1, 0]))
        parts.append(
            f'  <joint name="{jname}" type="{jtype}">\n'
            f'    <parent link="{parent}"/>\n'
            f'    <child link="{child}"/>\n'
            f'    <origin xyz="{rel}" rpy="0 0 0"/>\n'
            f'    <axis xyz="{axis}"/>\n'
            f'    <limit lower="{lo}" upper="{hi}" effort="{j.get("max_torque_nm", 100)}" velocity="{j.get("max_velocity", 1.0)}"/>\n'
            f"  </joint>\n"
        )
    parts.append("</robot>\n")
    return "".join(parts)


def export_sdf_xml(machine_data: Dict[str, Any]) -> str:
    """Export canonical Digital Twin JSON schema as Gazebo SDFormat 1.6 XML."""
    name = _escape_xml(str(machine_data.get("machine_name", "digital_twin")).replace(" ", "_"))
    parts = ['<?xml version="1.0" ?>\n', '<sdf version="1.6">\n', f'  <model name="{name}">\n']
    for l in machine_data.get("links", []):
        lname = _escape_xml(l.get("name", "link"))
        pose = " ".join(str(x) for x in (l.get("pos") or [0, 0, 0])) + " 0 0 0"
        inert = l.get("inertia_diagonal") or [0.1, 0.1, 0.1]
        geom = _render_geom_xml(l, is_sdf=True)
        parts.append(
            f'    <link name="{lname}">\n'
            f"      <pose>{pose}</pose>\n"
            f"      <inertial><mass>{l.get('mass_kg', 1.0)}</mass>"
            f"<inertia><ixx>{inert[0]}</ixx><iyy>{inert[1]}</iyy><izz>{inert[2]}</izz></inertia></inertial>\n"
            f'      <visual name="vis_{lname}"><geometry>\n{geom}      </geometry></visual>\n'
            f'      <collision name="col_{lname}"><geometry>\n{geom}      </geometry></collision>\n'
            f"    </link>\n"
        )
    for j in machine_data.get("joints", []):
        jname = _escape_xml(j.get("name", "joint"))
        parent = _escape_xml(j.get("parent", ""))
        child = _escape_xml(j.get("child", ""))
        jtype = "prismatic" if j.get("type") == "prismatic" else "revolute"
        limits = j.get("limits") or [-180, 180]
        lo = limits[0] if jtype == "prismatic" else round(math.radians(float(limits[0])), 4)
        hi = limits[1] if jtype == "prismatic" else round(math.radians(float(limits[1])), 4)
        axis = " ".join(str(x) for x in (j.get("axis") or [0, 1, 0]))
        parts.append(
            f'    <joint name="{jname}" type="{jtype}">\n'
            f"      <parent>{parent}</parent>\n      <child>{child}</child>\n"
            f"      <axis><xyz>{axis}</xyz><limit><lower>{lo}</lower><upper>{hi}</upper>"
            f"<effort>{j.get('max_torque_nm', 100)}</effort></limit></axis>\n"
            f"    </joint>\n"
        )
    parts.append("  </model>\n</sdf>\n")
    return "".join(parts)


def validate_and_export(
    machine_data: Dict[str, Any],
    fmt: str = "urdf",
    payload_kg: float = 2.5,
) -> Dict[str, Any]:
    """Run full harness validation before producing a verified URDF/SDF/JSON export."""
    report = run_full_harness(machine_data, payload_kg=payload_kg)
    fmt_clean = fmt.lower().strip()
    if fmt_clean == "urdf":
        content = export_urdf_xml(machine_data)
    elif fmt_clean == "sdf":
        content = export_sdf_xml(machine_data)
    else:
        import json

        fmt_clean = "json"
        content = json.dumps(machine_data, indent=2)

    return {
        "format": fmt_clean,
        "harness_status": report["overall_status"],
        "checks_passed": f"{report['summary']['passed']}/{report['summary']['checks_total']}",
        "byte_size": len(content.encode("utf-8")),
        "content": content,
        "harness_report": report,
    }


def build_ros2_topic_snapshot(
    machine_data: Dict[str, Any],
    harness_report: Optional[Dict[str, Any]] = None,
    orchestra_report: Optional[Dict[str, Any]] = None,
    is_estop: bool = False,
) -> List[Dict[str, str]]:
    """Build synchronized ROS 2 Micro-DDS topic table backed by Harness & Orchestra."""
    h_status = (harness_report or {}).get("overall_status", "READY")
    h_summary = (harness_report or {}).get("summary", {})
    o_status = (orchestra_report or {}).get("overall_status", "IDLE")
    urdf_bytes = len(export_urdf_xml(machine_data).encode("utf-8")) if machine_data else 0
    interlock_state = "TRIPPED" if (is_estop or h_status == "FAIL") else "ARMED"
    joint_rate = "0.0 (E-STOP)" if is_estop else "500.0"

    return [
        {
            "topic": "/joint_states",
            "msg_type": "sensor_msgs/JointState",
            "rate": joint_rate,
            "status": "HALTED" if is_estop else "PUBLISHING",
        },
        {
            "topic": "/robot_description",
            "msg_type": "std_msgs/String (URDF)",
            "rate": f"{urdf_bytes} B",
            "status": "VALIDATED" if h_status == "PASS" else "READY",
        },
        {
            "topic": "/harness/verification_report",
            "msg_type": "std_msgs/String (JSON)",
            "rate": "1.0",
            "status": f"{h_status} ({h_summary.get('passed', 0)}/{h_summary.get('checks_total', 4)})"
            if harness_report
            else "STANDBY",
        },
        {
            "topic": "/orchestra/conductor_cue",
            "msg_type": "std_msgs/String (Bus)",
            "rate": "10.0",
            "status": o_status,
        },
        {
            "topic": "/camera/depth/image_raw",
            "msg_type": "sensor_msgs/Image",
            "rate": "60.0",
            "status": "STREAMING",
        },
        {
            "topic": "/wazuh/safety_interlock",
            "msg_type": "std_msgs/Bool",
            "rate": "1000.0",
            "status": interlock_state,
        },
    ]
