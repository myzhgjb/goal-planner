# -*- coding: utf-8 -*-
"""确定性目标规划器（GOAP 风格）。

参考 Embabel 的 GOAP：不让 LLM 决定每一步，而是由代码定义领域动作、
前置条件、成本和效果，规划器在类型安全的状态空间里 A* 搜索最短路径。
独立重写为纯标准库实现，带循环检测、回溯和规划解释。

纯 Python 标准库，零第三方依赖。
"""
from __future__ import annotations

import heapq
from dataclasses import dataclass, field
from typing import Callable


class PlanError(Exception):
    """规划失败。"""


@dataclass(frozen=True)
class Action:
    """一个领域动作：满足 requires 后，将 adds 加入状态、删除 removes。"""

    name: str
    requires: frozenset[str]
    adds: frozenset[str]
    removes: frozenset[str] = frozenset()
    cost: float = 1.0

    def applicable(self, state: frozenset[str]) -> bool:
        return self.requires <= state

    def apply(self, state: frozenset[str]) -> frozenset[str]:
        if not self.applicable(state):
            raise PlanError(f"action {self.name} not applicable")
        return (state - self.removes) | self.adds


@dataclass
class PlanStep:
    action: Action
    state_before: frozenset[str]
    state_after: frozenset[str]

    def describe(self) -> str:
        gained = self.state_after - self.state_before
        lost = self.state_before - self.state_after
        parts = []
        if gained:
            parts.append("+" + ",".join(sorted(gained)))
        if lost:
            parts.append("-" + ",".join(sorted(lost)))
        return f"{self.action.name} ({' '.join(parts)})"


@dataclass
class Plan:
    steps: list[PlanStep]
    total_cost: float
    expanded: int = 0

    def action_names(self) -> list[str]:
        return [s.action.name for s in self.steps]

    def final_state(self) -> frozenset[str]:
        return self.steps[-1].state_after if self.steps else frozenset()

    def render(self) -> str:
        lines = []
        for i, s in enumerate(self.steps, 1):
            lines.append(f"  {i}. {s.describe()}  [cost={s.action.cost}]")
        return "\n".join(lines) or "  (空规划)"


@dataclass(order=True)
class _Node:
    f: float
    g: float
    state: frozenset[str] = field(compare=False)
    path: tuple[Action, ...] = field(compare=False)


class GoalPlanner:
    """A* 目标规划器，状态用 frozenset 表示，保证可哈希与不可变。"""

    def __init__(self, actions: list[Action], *, max_depth: int = 30,
                 max_expanded: int = 20000) -> None:
        self.actions = actions
        self.max_depth = max_depth
        self.max_expanded = max_expanded
        self._by_name = {a.name: a for a in actions}
        if len(self._by_name) != len(actions):
            raise ValueError("duplicate action names")

    def _heuristic(self, state: frozenset[str], goal: frozenset[str]) -> float:
        """可采纳启发式：每个缺失事实至少需要一次动作，取最小成本下界。"""
        missing = goal - state
        if not missing:
            return 0.0
        min_cost = min((a.cost for a in self.actions), default=1.0)
        return len(missing) * min_cost

    def plan(self, initial: set[str] | frozenset[str],
             goal: set[str] | frozenset[str]) -> Plan:
        start = frozenset(initial)
        target = frozenset(goal)
        if target <= start:
            return Plan(steps=[], total_cost=0.0)

        open_heap: list[_Node] = [
            _Node(self._heuristic(start, target), 0.0, start, ())
        ]
        best_g: dict[frozenset[str], float] = {start: 0.0}
        expanded = 0

        while open_heap:
            node = heapq.heappop(open_heap)
            if node.g > best_g.get(node.state, float("inf")):
                continue
            if target <= node.state:
                return self._build_plan(node, expanded, start)

            expanded += 1
            if expanded > self.max_expanded:
                raise PlanError(f"搜索节点超过上限 {self.max_expanded}")
            if len(node.path) >= self.max_depth:
                continue

            for action in self.actions:
                if not action.applicable(node.state):
                    continue
                nxt = action.apply(node.state)
                # 循环剪枝：状态没有变化则跳过
                if nxt == node.state:
                    continue
                ng = node.g + action.cost
                if ng >= best_g.get(nxt, float("inf")):
                    continue
                best_g[nxt] = ng
                f = ng + self._heuristic(nxt, target)
                heapq.heappush(open_heap, _Node(f, ng, nxt, node.path + (action,)))

        raise PlanError(f"无法从 {sorted(start)} 规划到 {sorted(target)}")

    def _build_plan(self, node: _Node, expanded: int,
                    start: frozenset[str]) -> Plan:
        steps: list[PlanStep] = []
        path = list(node.path)
        # 从初始状态正向回放，得到每一步准确的 before/after
        cur = start
        replay_states = [cur]
        for a in path:
            cur = a.apply(cur)
            replay_states.append(cur)
        for i, a in enumerate(path):
            steps.append(PlanStep(a, replay_states[i], replay_states[i + 1]))
        return Plan(steps=steps, total_cost=round(node.g, 4), expanded=expanded)

    def validate(self, plan: Plan, initial: set[str] | frozenset[str],
                 goal: set[str] | frozenset[str], *, verbose: bool = False,
                 check: Callable[[str], bool] | None = None) -> bool:
        """回放校验：每步前置条件满足、动作存在、终态覆盖目标。"""
        state = frozenset(initial)
        for step in plan.steps:
            if step.action.name not in self._by_name:
                if verbose:
                    print(f"未知动作: {step.action.name}")
                return False
            if not step.action.applicable(state):
                if verbose:
                    print(f"前置条件不满足: {step.action.name}")
                return False
            if check and not check(step.action.name):
                if verbose:
                    print(f"外部门禁拒绝: {step.action.name}")
                return False
            state = step.action.apply(state)
        return frozenset(goal) <= state

    def explain(self, plan: Plan) -> str:
        lines = [
            f"规划成本 {plan.total_cost}，扩展节点 {plan.expanded}，步数 {len(plan.steps)}",
            "路径：",
            plan.render(),
        ]
        return "\n".join(lines)


@dataclass
class PlanMetrics:
    """规划质量指标：便于比较不同动作集/成本设定下的规划。"""

    steps: int
    cost: float
    expanded: int
    valid: bool
    has_gate: bool

    @classmethod
    def from_plan(cls, planner: GoalPlanner, plan: Plan,
                  initial: set[str], goal: set[str],
                  *, gate: Callable[[str], bool] | None = None) -> PlanMetrics:
        valid = planner.validate(plan, initial, goal, check=gate)
        return cls(
            steps=len(plan.steps), cost=plan.total_cost,
            expanded=plan.expanded, valid=valid, has_gate=gate is not None,
        )

    def summary(self) -> str:
        return (f"steps={self.steps} cost={self.cost} "
                f"expanded={self.expanded} valid={self.valid} gate={self.has_gate}")


class ActionLibrary:
    """动作库管理：按标签检索、成本调整、派生安全子集。"""

    def __init__(self, actions: list[Action]) -> None:
        self.actions = list(actions)
        self.tags: dict[str, set[str]] = {}

    def tag(self, action_name: str, *tags: str) -> None:
        for t in tags:
            self.tags.setdefault(t, set()).add(action_name)

    def with_tag(self, tag: str) -> list[Action]:
        names = self.tags.get(tag, set())
        return [a for a in self.actions if a.name in names]

    def without(self, *names: str) -> list[Action]:
        banned = set(names)
        return [a for a in self.actions if a.name not in banned]

    def reprice(self, name: str, cost: float) -> bool:
        for a in self.actions:
            if a.name == name:
                # Action 是 frozen dataclass，用新对象替换
                idx = self.actions.index(a)
                self.actions[idx] = Action(
                    a.name, a.requires, a.adds, a.removes, cost
                )
                return True
        return False

    def planner(self) -> GoalPlanner:
        return GoalPlanner(self.actions)


class GoalDecomposer:
    """目标分解：把一个复合目标按动作链的前置条件拆成有序子目标。"""

    def __init__(self, planner: GoalPlanner) -> None:
        self.planner = planner

    def milestones(self, initial: set[str], goal: set[str]) -> list[set[str]]:
        plan = self.planner.plan(initial, goal)
        milestones: list[set[str]] = []
        cur = set(initial)
        for step in plan.steps:
            cur = set(step.state_after)
            milestones.append(set(cur))
        return milestones

    def critical_actions(self, initial: set[str], goal: set[str]) -> list[str]:
        """关键动作：删除后会破坏可达性的动作。"""
        critical: list[str] = []
        for action in self.planner.actions:
            subset = GoalPlanner(
                [a for a in self.planner.actions if a.name != action.name]
            )
            try:
                subset.plan(initial, goal)
            except PlanError:
                critical.append(action.name)
        return critical


def state_diff(before: set[str], after: set[str]) -> dict:
    """状态差异摘要。"""
    return {
        "added": sorted(set(after) - set(before)),
        "removed": sorted(set(before) - set(after)),
        "unchanged": sorted(set(before) & set(after)),
    }


def plan_quality_report(planner: GoalPlanner, initial: set[str],
                        goal: set[str]) -> str:
    """规划质量报告：对比原始规划与逐条禁用动作后的可达性。"""
    lines = []
    try:
        base = planner.plan(initial, goal)
        lines.append(f"基准: cost={base.total_cost} steps={len(base.steps)}")
    except PlanError as exc:
        lines.append(f"基准不可达: {exc}")
        return "\n".join(lines)

    for action in planner.actions:
        subset = GoalPlanner([a for a in planner.actions if a.name != action.name])
        try:
            alt = subset.plan(initial, goal)
            lines.append(
                f"  禁用 {action.name:<8} -> 可行 cost={alt.total_cost} "
                f"steps={len(alt.steps)}"
            )
        except PlanError:
            lines.append(f"  禁用 {action.name:<8} -> 不可达（关键动作）")
    return "\n".join(lines)


def demo() -> str:
    """供应链场景：从缺料到发货。"""
    actions = [
        Action("询价", frozenset({"需求确认"}), frozenset({"报价已收"})),
        Action("比价", frozenset({"报价已收"}), frozenset({"供应商选定"})),
        Action("下单", frozenset({"供应商选定"}), frozenset({"采购单已下"})),
        Action("验收入库", frozenset({"采购单已下"}), frozenset({"库存充足"})),
        Action("生产", frozenset({"库存充足"}), frozenset({"成品完成"})),
        Action("发货", frozenset({"成品完成"}), frozenset({"已发货"})),
        Action("加急采购", frozenset({"需求确认"}), frozenset({"库存充足"}), cost=3.0),
        Action("取消订单", frozenset({"采购单已下"}), frozenset(), frozenset({"采购单已下"})),
    ]
    planner = GoalPlanner(actions)
    plan = planner.plan({"需求确认"}, {"库存充足", "已发货"})
    valid = planner.validate(plan, {"需求确认"}, {"库存充足", "已发货"})

    # 门禁：把「加急采购」动作从动作库移除后重新规划，验证仍可行
    allowed = [a for a in actions if a.name != "加急采购"]
    gated_planner = GoalPlanner(allowed)
    gated = gated_planner.plan({"需求确认"}, {"库存充足"})
    gated_ok = gated_planner.validate(gated, {"需求确认"}, {"库存充足"})

    # 不可达目标
    try:
        planner.plan({"需求确认"}, {"老板签字"})
        unreachable = "未报错（异常）"
    except PlanError as exc:
        unreachable = str(exc)

    lines = [
        "== 确定性目标规划器 ==",
        planner.explain(plan),
        f"回放校验通过: {valid}",
        "",
        f"加急采购被门禁拒绝时，替代方案校验: {gated_ok}",
        f"不可达目标: {unreachable}",
        "",
        "动作库:",
    ]
    for a in actions:
        lines.append(
            f"  {a.name:<8} requires={{{','.join(sorted(a.requires))}}} "
            f"adds={{{','.join(sorted(a.adds))}}} cost={a.cost}"
        )
    # 新增：动作库标签检索 + 规划质量指标
    lib = ActionLibrary(actions)
    lib.tag("加急采购", "采购", "高风险")
    lib.tag("询价", "采购", "低风险")
    lines.append(f"动作库 tag=采购: {[a.name for a in lib.with_tag('采购')]}")
    metrics = PlanMetrics.from_plan(planner, plan, {"需求确认"},
                                    {"库存充足", "已发货"})
    lines.append("规划指标: " + metrics.summary())
    lines.append("质量报告（部分）:")
    for ln in plan_quality_report(planner, {"需求确认"}, {"库存充足"}).splitlines()[:4]:
        lines.append("  " + ln)
    return "\n".join(lines)


if __name__ == "__main__":
    print(demo())
