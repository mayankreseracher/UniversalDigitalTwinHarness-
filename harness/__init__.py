"""
Universal Digital Twin Harness (UDTH)
Verification, fault-injection, trajectory ingestion, and safety auditing framework
for arbitrary multi-DoF industrial digital twins.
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
]
__version__ = "2.0.0"
