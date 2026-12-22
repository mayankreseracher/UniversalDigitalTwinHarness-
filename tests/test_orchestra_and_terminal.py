import copy
import unittest

from harness import (
    build_ros2_topic_snapshot,
    compute_kinematic_health,
    get_preset,
    recalculate_inertia_tensors,
    run_orchestra,
    validate_and_export,
)
from harness.shell import execute_terminal_command


class TestEngineeringBridge(unittest.TestCase):
    def setUp(self):
        self.twin = get_preset("palletizer_6dof")

    def test_kinematic_health_and_inertia(self):
        recalc = recalculate_inertia_tensors(self.twin)
        for link in recalc["links"]:
            self.assertEqual(len(link["inertia_diagonal"]), 3)
            self.assertTrue(all(x > 0 for x in link["inertia_diagonal"]))

        health = compute_kinematic_health(recalc, payload_kg=5.0, speed_mms=400.0)
        self.assertEqual(health["link_count"], len(recalc["links"]))
        self.assertEqual(health["iso_safety_level"], "NOMINAL")
        self.assertGreater(health["jacobian_manipulability"], 0.0)

    def test_harness_gated_exports_and_ros2_snapshot(self):
        urdf = validate_and_export(self.twin, fmt="urdf")
        self.assertEqual(urdf["harness_status"], "PASS")
        self.assertIn("<robot", urdf["content"])
        self.assertIn("<collision>", urdf["content"])

        sdf = validate_and_export(self.twin, fmt="sdf")
        self.assertEqual(sdf["harness_status"], "PASS")
        self.assertIn("<sdf version=", sdf["content"])
        self.assertIn("<joint ", sdf["content"])

        topics_estop = build_ros2_topic_snapshot(self.twin, is_estop=True)
        by_topic = {t["topic"]: t for t in topics_estop}
        self.assertEqual(by_topic["/joint_states"]["status"], "HALTED")
        self.assertEqual(by_topic["/wazuh/safety_interlock"]["status"], "TRIPPED")


class TestOrchestraEngine(unittest.TestCase):
    def setUp(self):
        self.twin = get_preset("palletizer_6dof")

    def test_orchestra_rehearsal_passes_clean_twin(self):
        report = run_orchestra(self.twin, mission="Routine cell audit", mode="rehearsal")
        self.assertEqual(report["overall_status"], "HARMONIZED")
        self.assertEqual(report["harness_status"], "PASS")
        self.assertEqual(len(report["movements"]), 5)
        self.assertGreaterEqual(len(report["agent_bus"]), 5)

    def test_orchestra_auto_heal_repairs_breach_and_overload(self):
        broken = copy.deepcopy(self.twin)
        broken["control_trajectory"][2]["joints"]["j2_shoulder_pitch"] = 148.0
        broken["control_trajectory"][3]["time_s"] = 1.0  # reverse timestamp

        rehearsal = run_orchestra(broken, mode="rehearsal", payload_kg=60.0)
        self.assertEqual(rehearsal["harness_status"], "FAIL")

        healed = run_orchestra(broken, mode="auto_heal", payload_kg=60.0)
        self.assertEqual(healed["overall_status"], "HARMONIZED")
        self.assertEqual(healed["harness_status"], "PASS")
        self.assertIn("healed_machine_data", healed)
        self.assertTrue(len(healed["healed_changes"]) >= 3)
        self.assertLessEqual(healed["healed_payload_kg"], broken["payload_capacity_kg"])

    def test_gemini_advisor_callback_and_resilience(self):
        called = []

        def mock_ok(prompt):
            called.append(prompt)
            return {"agent_summary": "Maestro + Gemini score verified."}

        rep = run_orchestra(self.twin, gemini_advisor=mock_ok)
        self.assertEqual(len(called), 1)
        self.assertIn("Maestro + Gemini", rep["movements"][0]["summary"])

        def mock_boom(_):
            raise RuntimeError("network offline")

        rep2 = run_orchestra(self.twin, gemini_advisor=mock_boom)
        self.assertEqual(rep2["overall_status"], "HARMONIZED")


class TestInteractiveTerminalShell(unittest.TestCase):
    def setUp(self):
        self.twin = get_preset("palletizer_6dof")

    def test_terminal_commands_and_fault_to_heal_flow(self):
        self.assertIn("orchestra heal", execute_terminal_command("help")["output"])
        self.assertIn("scara_cell", execute_terminal_command("presets")["output"])

        load_res = execute_terminal_command("load scara_cell", self.twin)
        self.assertEqual(load_res["status"], "ok")
        self.assertEqual(load_res["ui_actions"][0]["preset"], "scara_cell")

        phys_res = execute_terminal_command(
            "physics set --gravity -3.7 --friction 0.8 --damping 0.9 --payload 5.0",
            self.twin,
        )
        self.assertEqual(phys_res["updated_physics"]["gravity"], -3.7)
        self.assertEqual(phys_res["updated_physics"]["payload_kg"], 5.0)

        joint_ok = execute_terminal_command("joint set j1_turret_yaw 25", self.twin)
        self.assertEqual(joint_ok["updated_joints"]["j1_turret_yaw"], 25.0)

        joint_bad = execute_terminal_command("joint set nonexistent 10", self.twin)
        self.assertEqual(joint_bad["status"], "error")

        fault_res = execute_terminal_command("inject-fault breach", self.twin)
        self.assertEqual(fault_res["harness_report"]["overall_status"], "FAIL")

        heal_res = execute_terminal_command("orchestra heal", fault_res["updated_machine_data"])
        self.assertEqual(heal_res["orchestra_report"]["overall_status"], "HARMONIZED")
        self.assertEqual(heal_res["harness_report"]["overall_status"], "PASS")

        exp_res = execute_terminal_command("export urdf", heal_res["updated_machine_data"])
        self.assertEqual(exp_res["export"]["format"], "urdf")
        self.assertEqual(exp_res["export"]["harness_status"], "PASS")

        ros_res = execute_terminal_command("ros topics", self.twin)
        self.assertIn("/wazuh/safety_interlock", ros_res["output"])


if __name__ == "__main__":
    unittest.main()
