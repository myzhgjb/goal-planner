# -*- coding: utf-8 -*-
"""goal-planner 单元测试。"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from goal_planner import Action, GoalPlanner, PlanError  # noqa: E402


def linear_actions():
    return [
        Action("a", frozenset({"s0"}), frozenset({"s1"}), cost=1.0),
        Action("b", frozenset({"s1"}), frozenset({"s2"}), cost=1.0),
        Action("c", frozenset({"s2"}), frozenset({"s3"}), cost=1.0),
    ]


class TestAction(unittest.TestCase):
    def test_applicable(self):
        a = Action("a", frozenset({"x"}), frozenset({"y"}))
        self.assertTrue(a.applicable(frozenset({"x"})))
        self.assertFalse(a.applicable(frozenset()))

    def test_apply(self):
        a = Action("a", frozenset({"x"}), frozenset({"y"}), frozenset({"x"}))
        self.assertEqual(a.apply(frozenset({"x"})), frozenset({"y"}))

    def test_apply_not_applicable_raises(self):
        a = Action("a", frozenset({"x"}), frozenset({"y"}))
        with self.assertRaises(PlanError):
            a.apply(frozenset())


class TestPlanner(unittest.TestCase):
    def test_trivial_plan_empty(self):
        p = GoalPlanner(linear_actions()).plan({"s0"}, {"s0"})
        self.assertEqual(len(p.steps), 0)

    def test_linear_plan(self):
        p = GoalPlanner(linear_actions()).plan({"s0"}, {"s3"})
        self.assertEqual(p.action_names(), ["a", "b", "c"])
        self.assertEqual(p.total_cost, 3.0)

    def test_plan_validates(self):
        planner = GoalPlanner(linear_actions())
        p = planner.plan({"s0"}, {"s3"})
        self.assertTrue(planner.validate(p, {"s0"}, {"s3"}))

    def test_unreachable_raises(self):
        with self.assertRaises(PlanError):
            GoalPlanner(linear_actions()).plan({"s0"}, {"impossible"})

    def test_cheapest_path_chosen(self):
        actions = linear_actions() + [
            Action("shortcut", frozenset({"s0"}), frozenset({"s3"}), cost=1.0)
        ]
        p = GoalPlanner(actions).plan({"s0"}, {"s3"})
        self.assertEqual(p.action_names(), ["shortcut"])
        self.assertEqual(p.total_cost, 1.0)

    def test_duplicate_action_names(self):
        with self.assertRaises(ValueError):
            GoalPlanner([Action("x", frozenset(), frozenset()),
                         Action("x", frozenset(), frozenset())])

    def test_noop_action_skipped(self):
        # 效果对状态无变化，规划器应跳过它避免死循环
        actions = linear_actions() + [
            Action("noop", frozenset({"s0"}), frozenset({"s0"}))
        ]
        p = GoalPlanner(actions).plan({"s0"}, {"s3"})
        self.assertNotIn("noop", p.action_names())

    def test_max_depth(self):
        with self.assertRaises(PlanError):
            GoalPlanner(linear_actions(), max_depth=2).plan({"s0"}, {"s3"})

    def test_gate_check(self):
        planner = GoalPlanner(linear_actions())
        p = planner.plan({"s0"}, {"s3"})
        self.assertFalse(planner.validate(p, {"s0"}, {"s3"}, check=lambda n: n != "b"))

    def test_explain(self):
        planner = GoalPlanner(linear_actions())
        p = planner.plan({"s0"}, {"s3"})
        text = planner.explain(p)
        self.assertIn("规划成本", text)
        self.assertIn("路径", text)

    def test_demo_runs(self):
        from goal_planner import demo
        out = demo()
        self.assertIn("确定性目标规划器", out)
        self.assertIn("回放校验通过", out)


if __name__ == "__main__":
    unittest.main()
