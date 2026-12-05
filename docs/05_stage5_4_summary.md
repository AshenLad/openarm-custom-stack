# Stage 5.4 小结：抓取姿态、ComputeIK 与 Connect

> 日期：2026-12-05 · 范围：实验 3（IK + FK）与实验 4（Connect），全程只规划、不执行、不碰物体归属。
> 阶段任务依据见 [05_stage5_plan.md](05_stage5_plan.md) §5.4；本文只沉淀本次建立的知识点与踩过的坑。

## 一、目标与完成状态

目标：从“物体位姿”得到“机械臂能到达的抓取状态”，并连成路径。

| 实验 | 内容 | 结果 |
|---|---|---|
| 实验 3 | IK 求解 + FK 核对 | 位置误差 0 m，朝向误差 2e-6 rad |
| 实验 4 | Connect 路径 + 轨迹首末核对 | 117 路点，首=home 姿态，末≈IK 目标（~1e-4 rad） |

## 二、核心知识链

### 对象层级（层层包含）

```text
Task → 根容器 → Stage → Solution → InterfaceState → PlanningScene → RobotState
```

- `InterfaceState` = 场景快照 + 属性表（properties）+ 轨迹连接。
- `PlanningScene` = 机器人状态 + 世界物体 + 附着物体 + 碰撞规则。
- `RobotState` = 关节角。
- `CurrentState` 是 Stage（动作）；`moveit_msgs::msg::RobotState` 是消息格式；都不是 `RobotState` 数据对象。
- `Solution` 有 `start()`/`end()` 两个 `InterfaceState` 边界；成功解进 `solutions()`，失败进 `failures()`。

### 抓取数据流

```text
GenerateGraspPose 写 target_pose（InterfaceState.properties，T_object_tcp）
   → ComputeIK 求 left_arm 七关节角（写进输出场景的 RobotState）
   → FK 回算 TCP，与目标比较
```

### 三个名字的职责

| 名字 | 职责 |
|---|---|
| `group` | 求解哪个关节组（`left_arm`） |
| `eef` | 端执行器语义（`left_ee`，关联 left_gripper + 父 link） |
| `ik_frame` | 哪个 link 到达目标（选 TCP `openarm_left_grasp_frame`） |

### 两个关键配置

- `configureInitFrom(INTERFACE, {"target_pose"})`：让 IK 从输入接口属性取目标（否则 `performInitFrom` 不复制）。
- `forwarded_properties = {"target_pose"}`：把输入候选的目标转发到输出状态（否则输出态无此属性）。

### Connect 规则

- 只规划你指定的关节组；其余关节两端必须一致。
- 不识别 mimic 关系。

## 三、实际踩过的坑

1. `target_pose` undefined → 缺 `configureInitFrom(INTERFACE)`。
2. `target_pose` undeclared（输出态）→ 缺 `forwarded_properties`。
3. `Alternatives + plan(0)` 挂死 → 每轮无条件重跑 `CurrentState`，重复无超时服务调用（`spin_until_future_complete` 默认无超时）。`SerialContainer` 先查 `canCompute`，`CurrentState` 只跑一次。
4. Connect 夹爪偏差 `finger_joint1` → 夹爪不在 `left_arm`，两端不一致。
5. Connect mimic 偏差 `finger_joint2` → 被动关节不在任何规划组 → Connect 前用 `MoveTo` 先开夹爪（标准 pick 模式）。
6. `open` Stage 创建了但没 `task.add` → 不运行。
7. `getCurrentState()` 返回引用不是指针 → 不要加 `*`。
8. IK 默认 `max_ik_solutions=1` → 只试当前种子一次、超时约 5 ms；全失败不代表绝对不可达。
9. 环境：每个新终端要 `export ROS_DOMAIN_ID=86`；`move_group` 需含 `MoveGroupGetPlanningSceneService` 才有 `/get_planning_scene`。

## 四、容器行为差异

- `GenerateGraspPose` 一次 compute 产全部 4 候选；`ComputeIK` 一次 compute 解 1 个。
- `Alternatives` 每轮无条件重跑所有子 Stage（备选语义）；`SerialContainer` 按 `canCompute` 调度。
- “观察候选”用 `Alternatives + plan(1)`；“连路径”用 `SerialContainer + Connect`。

## 五、最终任务结构

```text
SerialContainer
├── CurrentState           读场景
├── MoveTo(open gripper)   先开夹爪（含 mimic）
├── Connect                left_arm(OMPL) + left_gripper，连路径
└── ComputeIK(GenerateGraspPose)  候选 → IK
```

## 六、失败分层诊断法

```text
有没有候选？(grasp_stage->solutions)
 → 有没有 IK 解？(ik_stage->solutions / failures)
   → 两端有了，路径成功？(connect->failures)
```

某 Stage 没解可能是上游没给输入，不能一律认定它是根因。

## 七、FK 与 Eigen 要点

- 类型：`Vector3d` 位置、`Matrix3d` 旋转、`Isometry3d` 位姿、`AngleAxisd` 轴角。
- `T_A_B` = B 在 A 中的位姿；变换复合用 `*`：`T_world_tcp = T_world_object × T_object_tcp`。
- `getGlobalLinkTransform`/`getFrameTransform` 取 world 位姿；`tf2::fromMsg` 转 ROS 位姿。
- `.translation()` 取位置、`.rotation()` 取旋转；旋转矩阵转置 = 逆。
- 位置误差 = 平移差 `.norm()`；朝向误差 = `AngleAxisd(R_actual × R_targetᵀ).angle()`。