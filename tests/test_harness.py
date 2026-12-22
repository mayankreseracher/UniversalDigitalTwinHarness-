import copy
import unittest

from harness import (
    MACHINE_PRESETS,
    format_markdown_report,
    get_preset,
    parse_sdg_csv_trajectory,
    run_full_harness,
    validate_twin_schema,
)
from harness.validators import (
    evaluate_dynamics_and_safety,
    run_fault_injection_suite,
    validate_kinematic_tree,
    validate_trajectory,
)


class TestPresetsAndSchema(unittest.TestCase):
    def test_all_builtin_presets_pass_schema_and_harness(self):
        self.assertGreaterEqual(len(MACHINE_PRESETS), 5)
        reports = []
        for key in MACHINE_PRESETS:
            twin = get_preset(key)
            self.assertIsNotNone(twin)
            ok, errs = validate_twin_schema(twin)
            self.assertTrue(ok, f"Schema validation failed for {key}: {errs}")

            report = run_full_harness(twin, payload_kg=2.5)
            reports.append(report)
            self.assertEqual(
                report["overall_status"],
                "PASS",
                f"Preset {key} did not achieve PASS: {report['results']}",
            )
            self.assertEqual(report["summary"]["passed"], 4)
            self.assertEqual(report["summary"]["checks_total"], 4)

        md = format_markdown_report(reports)
        self.assertIn("Universal Digital Twin Harness", md)
        self.assertIn("6-DoF Heavy Palletizer Arm", md)


class TestKinematicValidators(unittest.TestCase):
    def setUp(self):
        self.twin = get_preset("palletizer_6dof")

    def test_detects_non_positive_mass_and_missing_base(self):
        broken = copy.deepcopy(self.twin)
        broken["base_link"] = "nonexistent_base"
        broken["links"][0]["mass_kg"] = 0.0
        res = validate_kinematic_tree(broken)
        self.assertEqual(res["status"], "FAIL")
        self.assertTrue(any("missing" in e for e in res["errors"]))
        self.assertTrue(any("non-positive mass" in e for e in res["errors"]))

    def test_detects_cycle_and_invalid_limits(self):
        cyclic = copy.deepcopy(self.twin)
        cyclic["joints"].append(
            {
                "name": "cycle_joint",
                "type": "revolute",
                "parent": "vacuum_gripper",
                "child": "turret_yaw",
                "axis": [0, 1, 0],
                "limits": [50, -50],
            }
        )
        res = validate_kinematic_tree(cyclic)
        self.assertEqual(res["status"], "FAIL")
        self.assertTrue(any("cycle" in e.lower() for e in res["errors"]))
        self.assertTrue(any("invalid limits" in e.lower() for e in res["errors"]))

    def test_detects_orphan_link(self):
        orphan = copy.deepcopy(self.twin)
        orphan["links"].append(
            {
                "name": "floating_widget",
                "type": "box",
                "dimensions": {"width": 0.2, "height": 0.2, "depth": 0.2},
                "pos": [0, 1, 0],
                "mass_kg": 1.0,
                "inertia_diagonal": [0.1, 0.1, 0.1],
            }
        )
        res = validate_kinematic_tree(orphan)
        self.assertEqual(res["status"], "WARN")
        self.assertTrue(any("floating_widget" in w for w in res["warnings"]))


class TestTrajectoryAndDynamics(unittest.TestCase):
    def setUp(self):
        self.twin = get_preset("palletizer_6dof")

    def test_detects_limit_breach_and_reverse_timestamp(self):
        bad = copy.deepcopy(self.twin)
        bad["control_trajectory"][1]["time_s"] = 99.0
        bad["control_trajectory"][2]["joints"]["j2_shoulder_pitch"] = 145.0
        res = validate_trajectory(bad)
        self.assertEqual(res["status"], "FAIL")
        self.assertTrue(any("precedes previous" in e for e in res["errors"]))
        self.assertTrue(any("exceeds limits" in e for e in res["errors"]))

    def test_empty_trajectory_warns(self):
        empty = copy.deepcopy(self.twin)
        empty["control_trajectory"] = []
        res = validate_trajectory(empty)
        self.assertEqual(res["status"], "WARN")

    def test_dynamics_overload_fails(self):
        res = evaluate_dynamics_and_safety(self.twin, payload_kg=90.0)
        self.assertEqual(res["status"], "FAIL")
        self.assertEqual(res["iso_safety_level"], "CRITICAL")

    def test_fault_injection_suite_catches_adversarial_probes(self):
        res = run_fault_injection_suite(self.twin)
        self.assertEqual(res["status"], "PASS")
        self.assertEqual(res["probes_passed"], res["probes_executed"])
        self.assertEqual(res["probes_executed"], 4)


class TestSdgCsvImporter(unittest.TestCase):
    def test_parses_out_of_order_csv_with_custom_joints(self):
        csv_text = (
            "timestamp_ms,j1,j2,j3,gripper_state,step_name\n"
            "2000,10.0,0.4,15.0,1,Grasp\n"
            "0,0.0,0.1,0.0,0,Home\n"
        )
        parsed = parse_sdg_csv_trajectory(
            csv_text,
            joint_names=["axis_x", "axis_y", "spindle"],
        )
        self.assertEqual(parsed["row_count"], 2)
        self.assertEqual(parsed["duration_s"], 2.0)
        self.assertEqual(parsed["control_trajectory"][0]["step_name"], "Home")
        self.assertEqual(parsed["control_trajectory"][1]["joints"]["axis_x"], 10.0)
        self.assertEqual(parsed["control_trajectory"][1]["gripper"], 1)

    def test_rejects_empty_or_header_only_csv(self):
        with self.assertRaises(ValueError):
            parse_sdg_csv_trajectory("")
        with self.assertRaises(ValueError):
            parse_sdg_csv_trajectory("timestamp_ms,j1\n")


if __name__ == "__main__":
    unittest.main()
