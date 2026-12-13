import os
import tempfile
import unittest

from faultcheck.check import load_config, run_check
from faultcheck.report import write_all

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pendulum.yaml")


class PendulumCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.res = run_check(load_config(CFG), log=lambda *a: None)

    def test_baseline_does_not_fall(self):
        self.assertFalse(self.res["baseline"]["fallen"])

    def test_torque_off_falls_and_powered_reactions_do_not(self):
        r = self.res["reactions"]
        self.assertEqual(r["all/torque_off"]["fall_rate"], 1.0)
        self.assertEqual(r["all/controlled_stop"]["fall_rate"], 0.0)
        self.assertEqual(r["all/hold"]["fall_rate"], 0.0)   # a pendulum has no momentum to carry it over

    def test_reaction_time_limit_found(self):
        lim = self.res["reaction_time_limit"]["all"]
        self.assertIsNotNone(lim["safe_up_to_ms"])
        self.assertIsNotNone(lim["first_fall_at_ms"])
        self.assertLess(lim["safe_up_to_ms"], lim["first_fall_at_ms"])

    def test_report_files(self):
        with tempfile.TemporaryDirectory() as d:
            files = write_all(self.res, d)
            for f in files:
                self.assertTrue(os.path.exists(os.path.join(d, f)), f)
            self.assertIn("Reaction-time limit", open(os.path.join(d, "report.md")).read())

    def test_rejects_position_actuators(self):
        import mujoco
        from faultcheck.sim import check_torque_actuators
        m = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><body><joint name="j"/><geom size=".1"/></body></worldbody>'
            '<actuator><position joint="j" kp="10"/></actuator></mujoco>')
        with self.assertRaises(ValueError):
            check_torque_actuators(m, [0])


if __name__ == "__main__":
    unittest.main()
