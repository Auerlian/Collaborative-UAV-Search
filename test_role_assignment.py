"""Checks for role assignment, grouped by requirement. Every input is a mock."""
import unittest

from mission_models import RoleKind
from role_assignment import RoleError, RoleInputs, RoleRules, choose_roles

EXPLORER, FINDER = RoleKind.EXPLORER, RoleKind.FINDER


def inputs(free=("uav-1", "uav-2", "uav-3"), applied=None, costs=None, frontiers=2,
           backlog=0, verifications=0, busy_explorers=0):
    if costs is None:
        costs = {uav_id: 2.0 for uav_id in free}
    return RoleInputs(tuple(free), dict(applied or {}), costs, frontiers, backlog,
                      verifications, busy_explorers)


def roles(choices):
    return {choice.uav_id: choice.role for choice in choices}


class RoleRuleTests(unittest.TestCase):
    """ROLE-R1, ROLE-R2: fixed baseline and one dynamic rule on the same inputs."""

    def test_fixed_and_dynamic_differ_on_the_same_inputs(self):
        same = inputs(backlog=1)
        fixed = RoleRules("fixed", {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": EXPLORER})
        dynamic = RoleRules("dynamic", inspection_backlog=2)
        self.assertEqual(roles(choose_roles(fixed, same)),
                         {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": EXPLORER})
        self.assertEqual(roles(choose_roles(dynamic, same)),
                         {"uav-1": EXPLORER, "uav-2": EXPLORER, "uav-3": EXPLORER})

    def test_fixed_role_ignores_the_work_and_says_why(self):
        rules = RoleRules("fixed", {"uav-1": EXPLORER, "uav-2": FINDER})
        choices = choose_roles(rules, inputs(backlog=4, frontiers=0))
        self.assertEqual(roles(choices), {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": None})
        self.assertIn("no fixed role", choices[2].reason)

    def test_backlog_just_below_threshold_keeps_everyone_exploring(self):
        choices = choose_roles(RoleRules(inspection_backlog=2), inputs(backlog=1))
        self.assertEqual(set(roles(choices).values()), {EXPLORER})
        self.assertIn("below threshold 2", choices[0].reason)

    def test_backlog_at_threshold_makes_finders(self):
        choices = choose_roles(RoleRules(inspection_backlog=2), inputs(backlog=2))
        self.assertEqual(roles(choices), {"uav-1": FINDER, "uav-2": FINDER, "uav-3": EXPLORER})
        self.assertIn("reached threshold 2", choices[0].reason)

    def test_threshold_is_configurable(self):
        choices = choose_roles(RoleRules(inspection_backlog=1), inputs(backlog=1))
        self.assertEqual(list(roles(choices).values()).count(FINDER), 1)

    def test_verification_gets_a_finder_below_the_backlog_threshold(self):
        choices = choose_roles(RoleRules(inspection_backlog=3), inputs(backlog=1, verifications=1))
        self.assertEqual(list(roles(choices).values()).count(FINDER), 1)
        self.assertIn("verification", choices[0].reason)

    def test_cheapest_uav_becomes_finder(self):
        costs = {"uav-1": 5.0, "uav-2": 1.0, "uav-3": 3.0}
        choices = choose_roles(RoleRules(inspection_backlog=1), inputs(costs=costs, backlog=1))
        self.assertEqual(roles(choices)["uav-2"], FINDER)

    def test_uav_that_cannot_reach_finder_work_explores(self):
        choices = choose_roles(RoleRules(inspection_backlog=1),
                               inputs(costs={"uav-3": 4.0}, backlog=1))
        self.assertEqual(roles(choices), {"uav-1": EXPLORER, "uav-2": EXPLORER, "uav-3": FINDER})

    def test_bad_settings_are_refused(self):
        for settings in ({"mode": "random"}, {"inspection_backlog": 0},
                         {"inspection_backlog": True}, {"switch_penalty_s": -1.0},
                         {"reserve_explorer": "yes"}, {"mode": "fixed"},
                         {"fixed_roles": {"uav-1": RoleKind.IDENTIFIER}}):
            with self.subTest(settings=settings):
                with self.assertRaises(RoleError):
                    RoleRules(**settings)


if __name__ == "__main__":
    unittest.main()
