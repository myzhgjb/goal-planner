# goal-planner · 确定性目标规划器

> 不让 LLM 决定每一步：用 A* 在类型安全的动作空间里搜索最短路径，代码兜底规划。

## 一、项目介绍

GOAP（Goal-Oriented Action Planning）的核心主张是：由代码定义领域动作（前置条件、效果、成本），规划器在状态空间里搜索达成目标的最短路径，而不是把每一步都交给语言模型「凭感觉」决定。本项目实现了一个纯标准库的 A* 目标规划器：状态用不可变 `frozenset` 表示，带可采纳启发式、循环剪枝、深度上限、路径回放校验与外部门禁钩子。

灵感来自 **Embabel**（Spring 之父 Rod Johnson 的作品，稀土掘金 2026-11 报道）的 GOAP 设计：「不能凭 vibe-code 编写严肃软件，规划由代码兜底」。本项目是其**独立重写**，算法全部重新实现。

- 参考项目：https://github.com/embabel/embabel-agent
- 出处：稀土掘金《2026 年 Java AI Agent 生态全景盘点》（https://juejin.cn/post/7709344829042163747）
- 差异：Embabel 是 Java 框架 + LLM 集成；本项目是纯 Python 标准库规划内核。

## 二、核心架构

```
Action(name, requires, adds, removes, cost)
        │
        ▼
GoalPlanner.plan(initial, goal)
  ├─ A*: f = g(累计成本) + h(缺失事实数 × 最小动作成本)
  ├─ 循环剪枝：状态无变化跳过
  ├─ max_depth / max_expanded 防爆炸
  └─ Plan(steps with before/after) 
        │
        ▼
validate() 回放校验：前置条件 / 动作存在 / 门禁 check / 终态覆盖
```

关键设计：
- **可采纳启发式**：`h = |goal − state| × min(cost)`，不高估，保证 A* 找到最优解。
- **不可变状态**：`frozenset` 保证可哈希，避免共享可变状态导致的规划错误。
- **回放校验**：`validate()` 逐步重放，可注入 `check(name)` 门禁函数（如禁止「加急采购」）。
- **规划解释**：`explain()` 输出每步的状态增删与成本，便于审计。

## 三、目录结构

```
goal-planner/
├── src/goal_planner.py           # 核心实现（约 300 行）
├── tests/
│   ├── test_goal_planner.py      # 14 项单元测试
│   └── make_screenshots.py
├── screenshots/
│   ├── 01-tests.png
│   └── 02-demo.png
├── README.md
└── .gitignore
```

## 四、运行过程（真实实测输出）

```bash
python src/goal_planner.py
python -m unittest discover -s tests
# Ran 14 tests ... OK
```

demo 真实输出（供应链场景：从需求确认到发货）：

```
== 确定性目标规划器 ==
规划成本 5.0，扩展节点 8，步数 3
路径：
  1. 加急采购 (+库存充足)  [cost=3.0]
  2. 生产 (+成品完成)  [cost=1.0]
  3. 发货 (+已发货)  [cost=1.0]
回放校验通过: True

加急采购被门禁拒绝时，替代方案校验: True
不可达目标: 无法从 ['需求确认'] 规划到 ['老板签字']
```

## 五、截图说明

- `screenshots/01-tests.png`：微软雅黑渲染的 `unittest -v` 真实输出（14 项全过）。
- `screenshots/02-demo.png`：微软雅黑渲染的 demo 输出，展示 A* 最短路径、门禁替代方案与不可达目标。

截图脚本用 `C:/Windows/Fonts/msyh.ttc` 渲染中文，`subprocess` 使用 `stderr=subprocess.STDOUT` 捕获测试输出。

## 六、与参考项目的差距 + 许可

| 维度 | Embabel（参考） | 本项目 |
|---|---|---|
| 语言 | Java | Python 标准库 |
| 规划 | GOAP + LLM 动作注册 | A* 纯代码动作定义 |
| 状态 | 类型化领域对象 | frozenset 事实集合 |
| 集成 | Spring / MCP / A2A | 无外部集成 |

差距：本项目不做类型化领域对象（用字符串事实代替）、不接 LLM 与工具调用、不支持分层任务网络（HTN）；它实现的是「确定性规划」最小内核。

**许可证**：MIT License © 2026 myzhgjb
