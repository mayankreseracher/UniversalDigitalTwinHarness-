"""
Universal Digital Twin Harness (UDTH)
Verification, fault-injection, trajectory ingestion, multi-agent orchestra,
interactive shell, and engineering exporters for multi-DoF industrial twins.
"""

from .presets import MACHINE_PRESETS, get_preset
from .importers import parse_sdg_csv_trajectory, validate_twin_schema
from .validators import (
    validate_kinematic_tree,
    validate_trajectory,
    evaluate_dynamics_and_safety,
    run_fault_injection_suite,
    run_full_harness,
    format_markdown_report,
)
from .engineering import (
    build_ros2_topic_snapshot,
    compute_kinematic_health,
    export_sdf_xml,
    export_urdf_xml,
    recalculate_inertia_tensors,
    validate_and_export,
)
from .orchestra import run_orchestra

__all__ = [
    "MACHINE_PRESETS",
    "get_preset",
    "parse_sdg_csv_trajectory",
    "validate_twin_schema",
    "validate_kinematic_tree",
    "validate_trajectory",
    "evaluate_dynamics_and_safety",
    "run_fault_injection_suite",
    "run_full_harness",
    "format_markdown_report",
    "build_ros2_topic_snapshot",
    "compute_kinematic_health",
    "export_sdf_xml",
    "export_urdf_xml",
    "recalculate_inertia_tensors",
    "validate_and_export",
    "run_orchestra",
]
__version__ = "2.1.0"
