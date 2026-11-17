# MTC 术语速查

> **按需查阅，不属于常驻提示词。** 首次接触 MTC 概念时读这份。
> 讲解时第一次出现术语仍须当场给中文解释（规则见 `~/agent-prompts/AGENTS.md`「输出与维护」）。
> 标注 [本地核对] 的条目已于 2026-11-17 对照本地 MTC 源码静态核验，依据见表后；未复验容器安装产物。其余为**合理推断**，使用具体接口前仍须核对。

| 术语 | 一句话解释 |
|---|---|
| `SerialContainer` | 按顺序组织子阶段，将状态可衔接的子解组合为完整解；求解可包含双向传播。[本地核对] |
| `Alternatives` | 组织多个备选分支，汇集各分支的解并按代价排序，不因一条成功就自动丢弃其它分支。[本地核对] |
| Generator（`GenerateGraspPose` / `GeneratePlacePose`） | 生成供其它阶段使用的候选状态；抓取、放置位姿生成器是具体类型。[本地核对] |
| `ComputeIK` | 把末端目标位姿换算成关节角；同一个位姿可能有多个解 |
| `Connect` | 把两段已知状态用一条无碰撞路径接起来，中间怎么走交给规划器 |
| `MoveTo` | 规划到指定目标，接口支持关节状态、命名状态、位姿或位置目标。[本地核对] |
| `MoveRelative` | 按给定方向或关节增量规划相对运动，可描述平移、转动或关节变化。[本地核对] |
| Propagator | 从一侧的已知状态推导另一侧状态，可以向前或向后传播；方向由阶段及上下文确定。[本地核对] |
| ACM（Allowed Collision Matrix） | 允许碰撞对列表：决定哪些几何体之间不检查碰撞 |
| attached object | 挂在机器人某个 link 上的物体，之后规划时它跟着动 |
| `InterfaceState` | 描述阶段可能的起点或终点，包含规划场景中的机器人与环境状态。[本地核对] |

本地核对依据：

- 容器：[SerialContainer](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/container.h#L95)、[Alternatives](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/container.h#L148)、[串行子解组装](../third_party/moveit_task_constructor/core/src/container.cpp#L515)。
- 传播与生成：[PropagatingEitherWay](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/stage.h#L282)、[Generator](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/stage.h#L359)。
- 运动目标：[MoveTo::setGoal](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/stages/move_to.h#L74)、[MoveRelative::setDirection](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/stages/move_relative.h#L89)。
- 状态：[InterfaceState](../third_party/moveit_task_constructor/core/include/moveit/task_constructor/storage.h#L73)。

`solutions=N` 要结合打印它的对象判断：阶段解数量与 Task 完整解数量不是同一层次，不能仅凭日志文字判定。历史记录中曾有 Alternatives 的 323 个解来自 60 个分支解数之和（已知但未复验）；该数值不代表其它运行。
