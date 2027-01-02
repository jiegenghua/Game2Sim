import unittest

from env.trial import run


class TrialTest(unittest.TestCase):
    def test_wall_shortcut(self):
        result = run("cut_through_wall", 0)
        self.assertFalse(result["completed"])
        self.assertEqual(result["benchmark_score"], 0)
        self.assertEqual(result["events"][0]["event"], "wall_route_rejected")

    def test_unknown_rule(self):
        with self.assertRaises(ValueError):
            run("parallel", 0, ("unknown",))
