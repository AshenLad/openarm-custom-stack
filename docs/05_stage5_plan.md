# OpenArm Stage 5：MoveIt Task Constructor 与程序化抓放

**版本：V1.2 · 2026-11-17**

**当前进度以 [路线图顶部「当前节点」](ROADMAP.md) 为准。教学方法见 `~/agent-prompts/teaching.md`；本文只维护本阶段任务、实验安排、验收与证据。**

**本阶段目标：独立编写简化版 MTC C++ 程序，在 Fake Hardware 中完成单臂 Pick & Place，并实现左右臂分别抓取目标的基本流程。**

计划依据：[总体路线图](ROADMAP.md)、[Stage 4 计划](04_stage4_plan.md)、[Stage 4 完结总结](04_stage4_summary.md)。本文包含阶段安排和带日期的历史记录；拟建内容不代表已经实现，历史结果只证明记录中的版本与范围。

本版修订：移除旧开课与通用教学指令，实验闭环限定于代码实验；阶段目标、实验顺序、验收标准和已有证据记录保留。

---

## 一、阶段定位与系统全景

Stage 4 已解决“给定一个目标，如何规划、执行并检查运动结果”。Stage 5 要解决“抓取任务包含多个动作和场景变化，如何组合出一条完整可行的任务解”。

可以把 Stage 4 的轨迹看成一道工序的施工方案；MTC 则负责组织整套工序，检查前后状态是否衔接，并在候选抓取姿态、IK 和运动路径之间寻找可行组合。

```text
[固定物体位姿 + 放置目标 + 当前机器人状态]
                         |
                         v
 [★ Stage 5：学员手写 MTC Task]
   CurrentState -> 打开夹爪 -> 接近 -> 抓取 -> 抬升
                  -> 搬运 -> 放置 -> 撤离 -> 返回
                         |
        Stage / Container / Solution
                         |
             运动规划 + PlanningScene 状态变化
                         |
                         v
 [move_group：MTC 任务执行能力]
                         |
             机械臂 / 夹爪控制器 Action
                         |
                         v
 [ros2_control] -> [mock_components/GenericSystem]
                         |
                  /joint_states
                         |
                  [结果观测与验证]
后续接口：Stage 7 外部 Pose -> Stage 8 GDRNPP 位姿估计
后续物理：Stage 6 Gazebo 接触、重力、执行误差
```

上图描述任务行为顺序。MTC 内部求解可以从生成器向前、向后传播，再由 Connect 衔接；不能把它理解成按源码顺序逐个调用 `plan()` 的脚本。

参考：[MTC 基本概念](https://moveit.github.io/moveit_task_constructor/basics.html)。

本阶段沿用 **CachyOS + Distrobox + Ubuntu 24.04 + ROS 2 Jazzy + C++17**。所有运动实验限定在已经核实的 Fake Hardware 环境。

## 二、从 Stage 4 继承什么

已经完成的能力直接复用，遇到具体问题再补充：

- `MoveGroupInterface` 关节目标、末端位姿目标、规划与执行。
- RobotState、FK / IK、`world` 坐标下的位姿和误差检查。
- PlanningScene 添加、查询、删除碰撞物体。
- Executor 与后台线程、节点参数作用域、CMake 和安装规则。
- 状态读取失败、不可达目标和起点碰撞的分层诊断。

新增重点是 **任务解的组合、Stage 间状态传递、抓取坐标关系、附着物体生命周期和多阶段失败定位**。

### 2.1 已确认的项目基础

| 项目 | 当前依据 | Stage 5 用法 |
|---|---|---|
| Stage 4 学习包 | `src/openarm_moveit_learning/` | 保留已完成实验，复用构建和参数加载经验 |
| 已有 MTC 包 | `src/openarm_mtc_pick/` | 作为可运行基线和按需查阅的工程参考 |
| Fake 演示入口 | `fake_pick_place.launch.py` | 先只规划，确认环境后执行 |
| Fake 演示配置 | `config/fake_pick_place.yaml` | 当前使用右臂，物体与支撑面由固定场景提供 |
| Stage 4 主臂 | `left_arm` | 手写最小 MTC 从熟悉的左臂起步 |
| 规划参考系 | `world` | 初期固定物体与放置目标统一在此表达 |
| 机器人模型 | `openarm_v20` / `openarm_v2.0` 配置目录 | 继续复用现有模型与 MoveIt 配置 |

这些是文档和源码确认的事实；已有演示本轮没有重新运行，运行状态在 5.1～5.2 验证。

### 2.2 开始前需要核对的差异

1. **左右臂配置分开核对。** 当前 SRDF 定义了 `left_arm/right_arm`、`left_gripper/right_gripper`、`left_ee/right_ee`。末端 Link 分别为 `openarm_left_ee_base_link` 和 `openarm_right_ee_base_link`，EEF 名称、Planning Group 与 Link 不是同一种标识。

2. **夹爪没有现成的 `open/closed` 命名状态。** 已检查的 v2.0 SRDF 只有机械臂 `home/hands_up` 命名状态。学习程序先使用经限位核对的夹爪关节目标，不能直接照搬 Panda 教程的 `setGoal("open")`。

3. **夹爪 Action 类型必须运行时确认。** 当前 MoveIt 控制器 YAML 对左右夹爪的类型配置不同；还需结合 Launch 实际加载的 ros2_control 配置和 `ros2 action list -t` 判断，不能只凭某个 YAML 判定接口可用。

4. **TCP 与末端 Link 的固定变换必须从模型确认。** 现有右臂演示配置了 `openarm_right_grasp_frame`；手写程序使用的 TCP 是否存在、如何从末端 Link 得到，都要核实。

---

## 三、最终验收标准

完成 Stage 5 必须具备以下结果：

1. 跑通已有 Fake Pick & Place，分别保留规划与执行证据。
2. 独立编写简化 MTC C++ 程序，能够解释每个 Stage 的输入、输出和作用。
3. 程序完成打开夹爪、接近、抓取、Attach、抬升、搬运、放置、Detach、撤离的闭环。
4. 能修改抓取姿态、接近距离、物体位置，并解释成功或失败发生在哪个阶段。
5. 同一套任务构建逻辑支持左右臂分别操作各自目标，完成顺序执行实验。
6. 至少保留三个可复现、可解释的失败案例。
7. 从干净初始场景按记录步骤重复运行，结果能通过关节反馈与场景查询验证。
8. 在 5.4～5.6 维护状态转移记录，至少记录机器人状态、世界物体与附着物体归属、必要碰撞例外及其验证证据。

**完成含义：任务规划、控制器执行以及 PlanningScene 状态变化在 Mock 环境中闭环。物体附着成功不能证明真实夹持、摩擦或物理抓取成功。**

## 四、分阶段学习与实践

以下按实验依赖安排任务，可跨多轮讲解和实践；代码实验按本节验收条件核对结果，概念讨论不以终端输出作为继续条件。

### 5.1 MTC 架构与实际环境

**目标：明确 MTC 增加在哪一层，确认模型、规划与执行接口可用。**

学习内容：

- `Task`、`Stage`、`Container`、`Solution` 的职责。
- Generator、Propagator、Connector 的状态流向。
- `init()`、`plan()`、解的可视化、`execute()` 的边界。
- MTC 客户端加载模型和规划器，与 `move_group` 执行任务的关系。

实践按顺序拆开：

1. 只读检查现有 Fake Launch、MTC 依赖、机器人模型和控制器配置。
2. 确认容器内实际使用的包前缀与源码版本，排除旧 overlay。
3. 启动已确认的 Fake 环境，查看节点、状态话题、控制器和 Action。
4. 核对 `/execute_task_solution` 及其类型；现有 `demo.launch.py` 配置了 `move_group/ExecuteTaskSolutionCapability`，仍需确认服务端运行正常。
5. 按实际启动方式运行已有的 `mtc_environment_check`，观察仅含 `CurrentState` 的任务能否取得场景并产生解。

**交付：** 一张实际系统拓扑图，以及左右臂 Group、EEF、Link、TCP、夹爪关节和 Action 对照表。

**验收：** 能说明“模型加载成功”“取得当前场景”“任务规划成功”“任务执行成功”分别证明了什么。

### 5.2 跑通已有 Fake Pick & Place

**目标：先看到完整任务结果，建立后续手写程序的参照。**

使用已存在的右臂演示；先确认没有另一套机器人启动栈在同一 ROS domain 内运行，并核实实际硬件插件为 `mock_components/GenericSystem`。

已核对的入口：

```bash
# 容器内，已加载 Jazzy 和本工作空间 overlay；先只规划
ros2 launch openarm_mtc_pick fake_pick_place.launch.py execute_fake:=false

# 前一次进程已退出，完成规划检查与 Mock 环境确认后再运行
ros2 launch openarm_mtc_pick fake_pick_place.launch.py execute_fake:=true
```

演示 Launch 自带 Fake MoveIt 启动流程；不要再叠加一套 `demo.launch.py`。默认关闭 RViz，后续按需连接 RViz 查看任务解，终端日志和状态反馈也必须保留。

记录四类证据：任务树和完整解、执行返回结果、关节反馈、物体最终场景状态。执行完成以最终结果为准，不能只看 Goal 被接受或动画播放。

**验收：** 能将演示动作对应到抓取、附着、搬运、释放等阶段，并指出哪些行为只是 Mock 场景状态变化。

**范围控制：** 现有程序还包含视觉检查和较多工程逻辑。本节只追踪任务主线，不逐行讲解整个 `mtc_pregrasp.cpp`。

#### 5.2 验收记录 · 2026-11-01 · 进行中

- **本次范围：** 用户在 `ros-jazzy` 容器运行已有右臂演示，仅规划完整任务；Agent 只读核对本地源码与日志。没有执行任务解或轨迹；任务树理解验收尚未进行，本节不标记已完成。
- **验证日期与代码版本：** 2026-11-01，`main @ 0e4e123`；启动前最近一次及日志归档前的宿主 `git status --porcelain` 输出均为空。本次 Agent 仅新增证据和文档记录。本次沿用既有安装产物，没有重新编译，源码与二进制的对应关系未重新验证。
- **安装产物指纹：** 归档时 `install/openarm_mtc_pick/lib/openarm_mtc_pick/mtc_pregrasp` 指向 `build/openarm_mtc_pick/mtc_pregrasp`，SHA256 为 `9ef2218ea63cca273012fdd20045542e72bdf5cc99010b483b14b240eadb41e2`；该指纹记录归档时文件，不单独证明运行瞬间的二进制内容。
- **验证命令：** 在工作空间根目录加载 Jazzy 与 `install/setup.bash`，设置 `ROS_DOMAIN_ID=86`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`；用户先执行 `ros2 node list`，贴回内容未列节点，随后执行：

  ```bash
  ros2 launch openarm_mtc_pick fake_pick_place.launch.py execute_fake:=false \
    2>&1 | tee "/tmp/openarm-stage5-2-plan-$(date +%Y%m%d-%H%M%S).log"
  ```

- **关键输出（已验证）：** `run_mode=full execute=0 allow_execution=0 allow_full_execution=0 -> will_execute=0`；`run_mode=full plan succeeded with 5 solution(s)`；`Final: solutions = 5`；`PLAN ONLY: no trajectory was executed.`；MTC 进程正常退出。抓取候选 0、3 各为零解，候选 1、2 各有 3 个 IK 解；放置候选容器共 315 个局部解，这些都不等同于完整任务解数。
- **结论：** 完整任务只规划验证通过，未取得本次执行、执行后关节反馈或最终服务端场景证据。任务树解读继续，节点仍为 5.2 进行中。
- **退出异常：** 完整解和只规划结束标记之后，`move_group` 在清理阶段段错误，退出码 `-11`；另有控制器统计发布线程的 context 无效错误。属于退出状态与时序问题，具体根因未知；本次不修改代码、不扩展排查，也不认定整套启动流程干净退出。
- **证据：** [完整运行日志](evidence/stage5/plan_only_20261101.log)，来自 `/tmp/openarm-stage5-2-plan-20261101-162011.log`，SHA256：`1481876f5cd61513ba3ad8a55facf711b669c53b5397b4bbfd294e8ed88a4f6d`。

#### 5.2 可视化接入与通信排查记录 · 2026-11-01

- **验证日期与代码范围：** 2026-11-01；用户在 `ros-jazzy` 容器执行命令并贴回输出，Agent 核对源码与截图。宿主只读复核为 `main @ 1a8c46c`，本记录写入前工作区干净；没有修改源码、重新编译或核验容器内安装产物与此提交的对应关系。本记录只证明下述消息读取观察。
- **可视化配置：** 用户截图显示插件分类为 `moveit_task_constructor_visualization`，显示项为 `Motion Planning Tasks`；`Robot Description=robot_description`、`Task Solution Topic=/solution`，`Robot Model: Successfully loaded`。当时 `Task Monitor: No messages received`，尚未展示本次任务树或抓放轨迹。
- **故障与检查命令：** 观测终端设置 `ROS_DOMAIN_ID=86`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`；`ros2 topic list --no-daemon` 只列出 `/parameter_events`、`/rosout`。用户通过 `pgrep` 定位进程，并读取 `/proc/<pid>/environ` 中的 `ROS_DOMAIN_ID`、`ROS_AUTOMATIC_DISCOVERY_RANGE`、`ROS_LOCALHOST_ONLY`、`RMW_IMPLEMENTATION`：假物体发布进程、`ros2_control_node`、`rviz2` 均只显示 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`，未显示 `ROS_DOMAIN_ID`。
- **本次修复：** 分两次在各自原启动终端停止进程，仅设置 `export ROS_DOMAIN_ID=86` 后重新启动假物体发布程序和原 Fake 基础栈；没有同时修改发现范围。假物体程序使用 `fake_pick_place.yaml`；基础栈入口为 `ros2 launch openarm_bimanual_moveit_config demo.launch.py arm_type:=openarm_v2.0 use_fake_hardware:=true robot_controller:=joint_trajectory_controller launch_rviz:=true`。
- **验证命令与关键输出（用户贴回）：**

  ```text
  ros2 topic echo /blue_cube/dimensions --once
  frame_id: world
  vector: {x: 0.035, y: 0.033, z: 0.042}

  ros2 topic echo /joint_states --once
  A message was lost!!! total count change: 1; total count: 1
  frame_id: base_link
  name: 左右臂各 7 个机械臂关节及 1 个夹爪主动关节，共 16 个
  position / velocity / effort: 各 16 个值，均为 0.0
  ```

  上述为原始输出的字段摘录，关节列表和丢消息提示已压缩表述，不是完整原始日志。
- **结论与边界：** 发布端和基础栈分别设置通信域并重启后，观测终端分别成功读取物体尺寸与关节状态。本次未运行新的 MTC 抓放规划或执行，不据单条消息宣称持续通信稳定；丢消息提示的具体原因未排查。RViz 配置保存后重新载入的结果尚未取得截图。
- **验收证据：待核验。** 当前容器安装产物指纹及其与宿主提交的对应关系未核验，本次完整抓放规划、动画观察、执行与服务端场景终态证据仍未取得。本记录不将 5.2 标记为已完成。

#### 5.2 本次只规划与动画观察记录 · 2026-11-01

- **验证日期与版本：** 2026-11-01；宿主源码基线 `main @ 1a8c46c`。归档前工作区有两份文档未暂存修改（本文件与 `ROADMAP.md`），无暂存改动、无未跟踪文件；完整差异见 [工作区补丁](evidence/stage5/rviz_plan_20261101_workspace.patch)，状态与提交全号见 [归档清单](evidence/stage5/rviz_plan_20261101_manifest.json)。该快照在日志归档时取得，不冒充启动瞬间快照。
- **前置场景观察：** 用户通过 `scene_manager.launch.py` 加载本包 `config/fake_pick_place.yaml`。贴回输出显示 `Applied padded collision object 'table'`，碰撞盒尺寸 `[0.293, 0.209, 0.247] m`、中心约 `[0.324, -0.034, 0.126] m`、参考系 `world`；场景进程正常退出。此处只证明服务端接受场景写入，尚未保存独立的服务端场景查询快照。
- **验证命令：** 用户在已加载环境、`ROS_DOMAIN_ID=86` 的观测终端运行以下命令，复用另两个终端中的 Fake 基础栈与物体消息发布程序：

  ```bash
  ros2 launch openarm_mtc_pick dev_pick.launch.py \
    config_file:=/home/ashenlad/code/openarm-custom-stack/src/openarm_mtc_pick/config/fake_pick_place.yaml \
    run_mode:=full execute:=false allow_execution:=false \
    allow_full_execution:=false shutdown_on_exit:=true \
    2>&1 | tee /tmp/openarm-stage5-rviz-plan.log
  ```

- **关键输出：** Agent 读取并归档完整日志：[本次只规划日志](evidence/stage5/rviz_plan_only_20261101.log)，SHA256 `afe162481b61310546a9d136d0a223259d3fce4701c20ce3834fe777ce5c18e5`。日志包含 `will_execute=0`、`plan succeeded with 5 solution(s)`、`Final: solutions = 5`、所选解 `cost=28.457377`、`PLAN ONLY: no trajectory was executed.`，以及任务进程正常退出。用户随后明确反馈“确实出现了轨迹动画”；本次未保存动画截图或录屏。
- **安装产物边界：** 归档时 `install/openarm_mtc_pick/lib/openarm_mtc_pick/mtc_pregrasp` 指向 `build/openarm_mtc_pick/mtc_pregrasp`，SHA256 为 `97a004df36667560f137d6066076f3ea12dfcc9a8d872f9203c985baaea1b43c`，与前一次只规划记录中的归档指纹不同。本次没有重新编译，也未核验该产物与宿主提交的对应关系；当前指纹不证明运行瞬间文件内容，两个运行记录分别保留。
- **结论：** 本次完整任务只规划取得 5 条解；用户确认 RViz 出现轨迹动画。未下发任务轨迹，不据动画宣称控制器执行成功、物体真实抓取成功或执行后场景正确；任务动作与 Stage 的对应解读继续，5.2 不标记已完成。
- **本地归档边界：** 当前 `.gitignore` 排除了 `docs/evidence/`，本次日志、清单、补丁与证据索引已写入本地，但尚未纳入 Git；普通提交不会携带这些文件，不能假定证据会随仓库迁移。本次没有修改忽略规则或执行 Git 暂存操作。
- **验收证据：待核验。** 源码与运行产物对应关系、任务树理解验收、本次任务执行结果及执行后关节反馈与服务端场景终态证据仍未齐备。基础栈继续运行，任务进程正常退出不代表已验证整套基础栈干净退出。

#### 5.2 任务关系讲解记录 · 2026-11-04

- **讲解范围：** 任务树层级与局部/完整任务解；抓取目标、抓取关节角与反向求出的预抓取状态；关闭夹爪与 Attach 的独立职责；Detach、恢复指定碰撞对检查与撤离的关系。依据当前参考源码讲解，没有修改任务核心逻辑。
- **用户反馈：** 用户能指出，当前 Fake 场景缺少 Attach 时物体不会凭手指接触而随动。对于忘记恢复碰撞检查的风险，用户回答“夹爪与障碍物的碰撞”；Agent 已将范围纠正为“指定夹爪部件与该目标物体的碰撞”，尚未取得针对该范围的独立复述或变式验证，不据讲解本身认定理解验收全部通过。
- **运行边界：** 11 月 1 日的 5 条完整解与动画记录保留在上节；11 月 4 日本轮尚未重新查询容器运行状态，不能据历史记录认定当前实例仍在运行或仍为 Mock。下一项是 Fake 执行前的运行时硬件核对；尚未下发本轮任务轨迹。

#### 5.2 本轮 Fake 执行前检查记录 · 2026-11-04

- **范围与版本：** 用户在 `ros-jazzy` 容器执行只读查询并贴回输出；Agent 宿主源码参考为 `main @ 1a8c46c`，工作区仅本计划与路线图有未提交文档修改。没有重新编译或核对安装产物与源码提交的对应关系，本节记录运行时接口观察，不作为源码构建测试结论。
- **启动前观察：** domain 86 查询不到 `/controller_manager/list_hardware_components`，`ros2 node list --no-daemon` 未列节点。随后用户在明确设置 `ROS_DOMAIN_ID=86`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 的终端启动 `openarm_bimanual_moveit_config/demo.launch.py`，参数为 `arm_type:=openarm_v2.0 use_fake_hardware:=true robot_controller:=joint_trajectory_controller launch_rviz:=true`。未据空列表断言其他通信域也不存在实例。
- **硬件核对：** `timeout 15s ros2 control list_hardware_components` 返回 `openarm_right_hardware_interface`、`openarm_left_hardware_interface`，两者 `plugin name: mock_components/GenericSystem`、`state: id=3 label=active`、读写频率 `100 Hz`；两侧机械臂及夹爪的 position 命令接口均为 claimed。
- **控制器核对：** `timeout 15s ros2 control list_controllers` 返回左右机械臂与左右夹爪的四个 `joint_trajectory_controller/JointTrajectoryController`，以及 `joint_state_broadcaster/JointStateBroadcaster`，五者均为 active。
- **Action 核对：** `ros2 action list -t` 列出 `/execute_task_solution [moveit_task_constructor_msgs/action/ExecuteTaskSolution]`、四个对应控制器的 `/follow_joint_trajectory [control_msgs/action/FollowJointTrajectory]`，另有 `/move_action`、`/execute_trajectory`。
- **结论与未验证项：** 本轮实际硬件为 Mock、控制器激活状态及所需 Action 名称和类型已核对。Action 列表不单独证明目标能被接受或成功执行。本轮尚未准备固定物体与桌面输入，尚未运行本轮完整任务规划/执行、反馈与场景终态核验；不沿用 11 月 1 日结果证明当前执行成功。

#### 5.2 本轮 Fake 完整任务执行记录 · 2026-11-04

- **日期与版本绑定：** 2026-11-04，宿主基线 `main @ 1a8c46c`，执行前两份文档有未暂存修改，无暂存或未跟踪文件；完整差异见 [执行前工作区补丁](evidence/stage5/fake_execute_20261104_before.patch)，版本、配置源码指纹及安装入口符号链接见 [执行前清单](evidence/stage5/fake_execute_20261104_before.json)。容器侧安装入口使用 `/run/host/home/...` 链接；Agent 宿主视图未直接读取链接目标，不将路径映射推断冒充安装内容实测。
- **安装产物：** 用户在实际运行终端执行 `ros2 pkg prefix openarm_mtc_pick`，返回本工作空间 `install/openarm_mtc_pick`；执行前后该包 `mtc_pregrasp` 指纹均为 `97a004df36667560f137d6066076f3ea12dfcc9a8d872f9203c985baaea1b43c`，见 [执行后归档清单](evidence/stage5/fake_execute_20261104_after.json)。未重新编译，源码与二进制的编译对应关系仍未复验。
- **初始输入：** 用户运行固定物体发布器，并用本包 `fake_pick_place.yaml` 运行场景程序。尺寸话题读到 `world` 下 `[0.035, 0.033, 0.042] m`；[场景日志](evidence/stage5/scene_20261104.log)显示 padded `table` 写入成功且场景程序正常退出。[执行前关节消息](evidence/stage5/fake_execute_20261104_joints_before.yaml)中 16 个关节位置、速度与力矩均为零，原始单次丢消息通知一并保留，不据单条消息判断持续通信稳定。
- **验证命令：** 在已核实 Mock 硬件、控制器与 Action 的环境中，用户执行 `ros2 launch openarm_mtc_pick dev_pick.launch.py config_file:=/home/ashenlad/code/openarm-custom-stack/src/openarm_mtc_pick/config/fake_pick_place.yaml run_mode:=full execute:=true allow_execution:=true allow_full_execution:=true shutdown_on_exit:=true 2>&1 | tee /tmp/openarm-stage5-fake-execute-20261104.log`，另两个终端保持基础栈与物体发布器运行。
- **关键输出：** [完整执行日志](evidence/stage5/fake_execute_20261104.log)显示 `will_execute=1`、5 条完整解，所选解 `cost=26.768342`；11 段运动轨迹，合计规划时长 `49.238 s`；随后 `run_mode=full execution completed`、`FULL TEST COMPLETE - robot returned to initial joints`，任务进程正常退出。源码中的成功打印要求 Action 最终状态成功且 MoveIt 返回成功码；源码与本二进制的编译对应关系未复验，日志中也未单独打印该最终码数值。
- **结论与待补证据：** 本次 Mock 环境完整任务已报告执行成功。当前仍需独立读取执行后关节反馈及服务端 PlanningScene，核对返回关节误差、物体回到世界集合、无残留附着和放置几何；不得仅据完成日志认定这些终态检查均已通过。基础栈仍运行，整套基础栈退出状态未检验。
- **归档与验收边界：** 本节引用文件已本地保存，`docs/evidence/` 仍被 Git 忽略；没有修改忽略规则或暂存。验收证据：待核验，当前缺独立终态核验、源码/运行产物对应关系及用户对 5.2 完成的明确确认；节点仍为 5.2 进行中。

#### 5.2 独立终态核验记录 · 2026-11-04

- **日期与版本：** 2026-11-04；延续上节同一次执行，绑定 `main @ 1a8c46c` 的宿主源码参考、执行前文档差异快照及执行前后二进制指纹 `97a004df36667560f137d6066076f3ea12dfcc9a8d872f9203c985baaea1b43c`。本节开始核对时宿主仅有本计划与路线图的未提交文档修改；归档结束时新发现发布器参数调用的换行格式修改，解析后的程序结构与 HEAD 一致，未覆盖该修改，完整当前差异与检查结果见 [核验后快照](evidence/stage5/fake_execute_20261104_post_verification_workspace.json)及其引用的补丁。本轮 Agent 未修改源码或重建，源码/二进制编译对应关系未重新验证。
- **验证命令：** 用户保持执行后的场景，运行 `ros2 topic echo /joint_states --once | tee /tmp/openarm-stage5-joints-after-20261104.yaml`，随后运行 `timeout 15s ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene "{components: {components: 22}}" > /tmp/openarm-stage5-scene-after-20261104.txt`。22 请求机器人状态、附着物体和世界物体几何，不包含允许碰撞矩阵。两次读取是先后采样，不称为原子快照。
- **证据：** [执行后关节原始消息](evidence/stage5/fake_execute_20261104_joints_after.yaml)、[服务原始响应](evidence/stage5/fake_execute_20261104_scene_after.txt)、[响应结构化转存](evidence/stage5/fake_execute_20261104_scene_after.json)、[核验数值与原始文件 SHA256](evidence/stage5/fake_execute_20261104_verification.json)。Agent 用受限 AST 解析消息构造器文本，只转换字段，不执行响应中的代码；按关节名对齐前后状态，避免关节顺序差异及服务端额外 mimic 关节造成错配。
- **关节反馈：** 以执行前状态为基准，7 个右臂关节最大绝对返回误差为 `8.253025487065488e-05 rad`（约 `0.0047286°`），小于采样前约定的 `0.001 rad`；左臂 7 个关节变化为零，右夹爪主动关节为 `0.0 rad`。服务端状态与话题中同名的 16 个关节位置完全一致。单次丢消息通知保留在原始消息中，持续通信质量未作验收。
- **物体集合：** 服务端世界集合包含 `blue_cube`、`table`；`attached_collision_objects=[]`。`blue_cube` 的世界坐标中心为 `[0.300576662094937, -0.03210335131868887, 0.27000000024752885] m`，偏航约 `-0.080796326285 rad`。
- **放置几何：** 根据服务端箱体尺寸和配置中的 padding，物理桌面高度为 `0.244 m`，碰撞盒顶面为 `0.249 m`。使用物体实际姿态变换其 8 个箱体角点，物体最低点约 `0.249000000227 m`，距物理桌面约 `0.005000000227 m`，符合 `surface_clearance=0.005 m`；角点投影到旋转桌面局部坐标后，距物理桌面边缘的最小余量约 `0.043499999238 m`，大于 `edge_clearance=0.02 m`。几何数值比较容差为 `1e-6 m`，只用于浮点计算核验。
- **结论层级：** 本次安装产物在 Mock 环境中的集成测试通过，范围为参考完整任务的执行报告、返回关节反馈、解除附着及放置几何终态。不据 5 mm 规划净空宣称重力支撑或物理稳放成功。未请求碰撞矩阵，因此响应中该字段的默认空值不能证明临时碰撞例外已在服务端独立核验恢复；未检验整套基础栈退出，也未执行本轮源码构建测试。
- **验收边界：** 上述证据已本地归档，仍受 `docs/evidence/` 的 Git 忽略规则影响。本轮运行闭环的终态证据已补齐；理解收尾及用户对 5.2 完成的明确确认尚未取得，节点位置与进行中状态保持不变。

#### 5.2 理解收尾检查记录 · 2026-11-04

- **验收方法：** 运行部分核对完整任务解与动画、执行返回、独立关节反馈和服务端物体终态；理解部分核对任务顺序及场景变化、局部解与完整解的关系、Fake 证据边界。运行结果不能代替理解检查；Agent 在此标准解释清楚之前曾提前要求用户确认完成，已纠正该验收流程。
- **任务顺序与物体归属：** 用户能说明关闭夹爪后 Attach，到达放置位置后打开夹爪并 Detach，随后机械臂撤离。Agent 补充本参考程序在连接预抓取状态之前就打开夹爪；本项核心理解通过。
- **局部解与完整解：** 用户提出放置后碰撞规则改变可能使原先可用状态不再合法。Agent 明确 Detach 与恢复碰撞检查是独立阶段，恢复检查后若仍存在重叠，失败的是该场景状态的碰撞合法性，并不意味着关节角不再满足位姿方程。本项核心理解通过；该反例未注入运行验证。
- **证据职责与验证边界：** 用户最初表示不会区分三份证据；Agent 解释执行日志、关节反馈、场景查询各自的检查对象。用户随后正确指出，物体仍附着应由场景检查发现，并说明本次 Fake 不含接触动力学，物理仿真也不能直接保证真机抓牢，仍有仿真与实物差异。本项核心理解通过；记录只覆盖实际问答，不声称做过无 AI 复现。
- **结论与节点：** 本轮规定范围内的 Mock 运行核验与三项核心理解检查均通过。用户尚未明确确认“5.2 已完成并进入 5.3”，因此路线图仍为 5.2 进行中，不提前创建学习包或推进小节。

#### 5.2 用户验收确认 · 2026-11-04

- **用户明确确认：** “将 **5.2 记为已完成，并进入 5.3 手写最小 MTC 任务**”。
- **验收范围：** 参考右臂 Fake 抓放任务的完整规划与动画观察、Mock 执行返回、独立关节与物体终态核验，以及三项核心理解检查。验证日期、代码/安装产物版本、工作区差异、验证命令、关键输出与结论见上方各条记录；不是自主抓放程序、接触动力学或真机抓取验收。
- **证据索引：** 11 月 1 日只规划与动画观察记录、11 月 4 日执行前后清单及完整日志、关节快照、服务端场景响应与数值核验、理解收尾问答记录均已保存或在上节注明来源。证据目录被 Git 忽略、源码/产物编译对应关系未复验、碰撞矩阵未独立查询等边界继续保留，不据确认删除。
- **验收结论：** 用户确认 5.2 已完成，授权进入 5.3；路线图当前节点据此切换到 5.3 实验 A，状态为进行中。

### 5.3 独立编写最小 MTC C++ 程序

**目标：从熟悉的左臂单次运动，建立最小 Task 的编写、构建与执行闭环。**

拟新增学习包 `openarm_mtc_learning`，复用原有 OpenArm 模型和 MoveIt 配置。学员独立敲写 C++；导师提供接口说明、局部骨架和代码审查。

依次实现两个微实验：

```text
实验 A：CurrentState -> 解的输出与检查
实验 B：CurrentState -> MoveTo（已核对的左臂关节目标）
```

学习 `Task` 的创建、机器人模型加载、Stage 所有权移交、初始化错误输出、解集合检查和执行结果检查。先只规划，确认轨迹后再在 Mock 中执行。

Launch 必须为学习节点提供它实际需要的模型、SRDF、IK、关节限制与规划流水线参数。Stage 4 客户端能运行，不代表 MTC 客户端已经拿到了本地规划所需的全部参数。

**验收：** 程序可编译、可从安装目录启动；有解才允许执行，执行后从 `/joint_states` 验证目标。异常退出时后台 spin 线程能正常清理。

#### 实验 A：接口与输入输出设计约定 · 2026-11-04

- **本步目标：** 学员设计并手写仅含 `CurrentState` 的最小 Task，先明确模型参数、运行时场景、Stage 结果和任务解的关系，再实现与运行。根据本地 `core/src/stages/current_state.cpp`，该 Stage 通过 `get_planning_scene` 服务取得场景消息并生成起始状态，不能将它等同于只订阅 `/joint_states`。
- **拟新增位置与归属：** 拟在 `src/openarm_mtc_learning/` 新建独立学习包。Agent 负责重复性构建和启动配置，Task 构建、Stage 组织及结果判断由学员实现；本轮仅进行设计讨论，尚未创建包或新增核心 C++。
- **实验 A 验收条件：** 加载预期机器人模型；从现有 MoveIt 服务端取得当前场景；任务得到成功结果并检查非空解集合；输出可核对的结果；正常与异常路径均能回收执行资源。仅含 CurrentState 的实验不下发运动轨迹，后续实验 B 再加入左臂 MoveTo。
- **代码边界：** 所有权、节点与 Executor 生命周期、错误返回及线程回收必须明确；不能因使用教学骨架而省略。当前设计讨论不代表已编译或运行学习包。

#### 实验 A1：学习包脚手架与模型加载入口 · 2026-11-04

- **用户提出的思路与纠正：** 用户提出先建 package，再写 node“订阅 move_group”，最后检查状态。Agent 明确 `move_group` 是节点名，读取其场景要使用 `/get_planning_scene` 服务；`CurrentState` 已封装服务调用，无需在本练习中另写一个场景订阅器。
- **本步降维：** 用户表示完全没有实现思路，因此将首次实现缩为 `run_learning_task(node)` 内创建 Task、加载机器人模型、打印成功日志；在模型加载核验后再加入 CurrentState 和解检查，不在同一步堆叠这些内容。
- **已建立的脚手架：** `src/openarm_mtc_learning/package.xml`、`CMakeLists.txt`、`launch/learning_mtc.launch.py`、`src/minimal_mtc_demo.cpp`。这些是 Agent 生成的 L4 脚手架；C++ 核心函数只含 TODO 和会被捕获的占位异常，尚未实现 Task 构建。启动配置提供机器人模型、语义、运动学、关节限制和规划器参数，仅启动学习客户端，复用现有基础栈。
- **生命周期：** A1 只读取本节点已有的模型参数，没有学员自建的订阅、定时器或后台线程。函数内 Task 应先于节点及 ROS 上下文析构；主入口捕获标准与未知异常并返回非零退出码。后续 CurrentState 的服务调用与其内部节点以所读本地 MTC 实现为依据，不将此简化推广为所有 ROS 程序都无需 Executor。
- **已做检查：** 静态检查通过：启动文件的 Python 语法解析、包清单 XML 解析、直接依赖与目标安装声明核对。没有执行 C++ 编译、ROS 启动或学习任务运行；不将脚手架存在或静态检查冒充实验 A1 通过。占位异常未替换时，程序设计上应返回失败。

#### 实验 A1：学员初稿审查 · 2026-11-04

- **审查对象：** `main @ 2fd1c82` 工作区中尚未跟踪的 `src/openarm_mtc_learning/src/minimal_mtc_demo.cpp`。HEAD 相比上次参考的 `1a8c46c` 已变化；本条只审查读取到的函数初稿，不将旧运行结果用于证明这份学习代码。
- **初稿内容：** 用户用 `std::make_shared<moveit::task_constructor::Task>()` 创建任务，通过 `task->loadRobotModel(node)` 加载模型，移除了占位异常；Task 指针访问与参数传递符合已读本地头文件声明，局部持有的 Task 会在函数退出时释放。
- **静态发现：** `RCLCPP_INFO(logger, "完成A1")` 中 `logger` 在当前作用域未声明；应从已有节点取得日志对象。建议显式包含 `<memory>` 以声明 `std::make_shared` 的头文件来源。Agent 未改写学员函数。
- **验证边界：** 尚未编译或运行该初稿，因此 A1 模型加载结果仍待核验；先修正日志对象，再按学习包选择构建、重新加载安装环境并通过学习启动文件运行。

#### 实验 A：CurrentState 单阶段任务运行核验 · 2026-11-04

- **版本与范围：** 用户在 `ros-jazzy` 容器构建、运行，Agent 读取实际源码及日志。宿主 `main @ 2fd1c82`，归档时本计划、路线图有未提交修改，整个学习包尚未跟踪；暂存与未暂存补丁、全部未跟踪文件、日志和安装产物 SHA256 均见 [实验 A 归档清单](evidence/stage5/current_state_20261104/manifest.json)。快照在运行后归档，不冒充启动瞬间快照。
- **构建证据：** [构建命令记录](evidence/stage5/current_state_20261104/build_command.log)与[构建输出](evidence/stage5/current_state_20261104/build_stdout_stderr.log)记录 `cmake --build` 和 `cmake --install` 返回 0，学习客户端编译与安装通过。用户执行构建，不将此记录当作 Agent 沙箱内构建能力验证。
- **运行命令与结果：** 用户执行 `ros2 launch openarm_mtc_learning learning_mtc.launch.py`。[节点日志](evidence/stage5/current_state_20261104/run_node.log)包含 `openarm_v20` 模型加载、`完成A1`、`解数量：1`；[启动日志](evidence/stage5/current_state_20261104/launch.log)记录任务进程正常退出。安装产物路径与指纹记录在清单中，Agent 未重新构建。
- **学员实现：** 创建 Task 并加载模型，用 `make_unique` 创建 CurrentState，通过 `add(std::move(...))` 移交阶段所有权；调用 `plan(1)`，以 `MoveItErrorCode::SUCCESS` 判断结果，失败抛出 `runtime_error`，成功打印解数量。`throw` 后仍留有不可达 `return`，不影响本次成功路径，后续可清理；Agent 未代写该函数。
- **结论与边界：** 编译通过；仅含 CurrentState 的场景读取与解输出运行核验通过。该解描述任务起始场景，无运动阶段；不据此宣称运动规划、控制器执行或起始状态无碰撞。本地 CurrentState 实现取得场景后直接生成起始状态，没有显式碰撞检查。异常分支尚未做故障注入验证。
- **保留项：** 同名 rosout 发布器警告未阻断本次模型与场景读取，具体来源尚未定位；不据此断言另有一套机器人栈。证据已本地保存，但目录仍被 Git 忽略。实验 A 的资源/错误返回理解检查和后续左臂 MoveTo 实验继续，5.3 不标记已完成。

#### 实验 B 只规划运行核验 · 2026-11-16

- 用户在 `ros-jazzy` 容器构建并运行。宿主源码基线为 `main @ 0f599aa`。归档时有三个未暂存文件，无暂存或未跟踪文件，完整差异和源码、安装产物的 SHA256 见归档。快照采集于运行后。 [归档清单](evidence/stage5/move_to_plan_20261116/manifest.txt) · [未暂存差异](evidence/stage5/move_to_plan_20261116/workspace_unstaged.patch)
- `colcon build --base-paths src/openarm_mtc_learning --packages-select openarm_mtc_learning` 构建了一个包，日志记录 `minimal_mtc_demo` 链接和安装通过。扫描范围限定到源码包，解决了此前验收归档副本与源码包重名的问题。 [构建输出](evidence/stage5/move_to_plan_20261116/build_stdout_stderr.log)
- 首次启动学习程序时，`CurrentState` 等待场景超时。用户查询到终端 2 使用 domain `86`、`LOCALHOST`，而当时运行的 `move_group` 未设置 `ROS_DOMAIN_ID`，发现范围是 `SUBNET`。终端设置对齐后，重试前查到 `/get_planning_scene`。对应启动日志记录两侧 `mock_components/GenericSystem` 加载并激活。 [Fake 硬件日志](evidence/stage5/move_to_plan_20261116/fake_hardware.log)
- 用户运行 `ros2 launch openarm_mtc_learning learning_mtc.launch.py`。学员实现的 Task 依次加入 `CurrentState` 和 `MoveTo`，组为 `left_arm`，显式目标为 `openarm_left_joint1 = 0.1 rad`，调用 `plan(1)`。运行日志显示 `left_arm` 使用 `geometric::RRTConnect`，输出 `解数量：1`，进程正常退出。 [终端输出](evidence/stage5/move_to_plan_20261116/plan_terminal.log) · [启动日志](evidence/stage5/move_to_plan_20261116/launch.log)
- 实验 B 的只规划运行通过。本次日志证明得到一个完整任务解，观察范围到程序退出为止。验收证据：待核验。轨迹首末角度值未在本次日志中输出，独立复述与复写待验收。

### 5.4 抓取姿态、ComputeIK 与 Connect

**目标：从“物体位姿”得到“机械臂能到达的抓取状态”。**

在固定场景中加入一个简单物体，先使用少量抓取候选：

```text
[CurrentState -> 打开夹爪] --Connect-- [抓取目标侧状态]
                                           ^
                              ComputeIK(GenerateGraspPose)
```

学习重点：

- `GenerateGraspPose` 生成候选目标，`ComputeIK` 将候选转换为关节解。
- `Connect` 衔接两侧已得到的兼容状态；有 IK 解仍不保证连接路径存在。
- `group`、`eef`、`ik_frame`、`target_pose` 的来源和含义。
- 父容器属性与接口属性的传递；只在当前任务需要时学习 `PARENT/INTERFACE`。
- 被监视 Stage 提供哪个场景状态，以及它的生命周期。

坐标关系按以下记号统一：`T_A_B` 表示 B 坐标系在 A 中的位姿。

```text
T_world_tcp = T_world_object * T_object_tcp
T_world_ee  = T_world_tcp * inverse(T_ee_tcp)
```

先说明几何目标，再核对 `setIKFrame()` 的具体语义，避免代码重复施加 TCP 偏移。位置用 m、角度用 rad；ROS 四元数顺序为 `(x, y, z, w)`，Eigen 构造顺序为 `(w, x, y, z)`，有效四元数使用前归一化。

**验收：** 至少得到一条连接到抓取状态的可行解；能区分“没有生成有效候选”“IK 无解”和“Connect 失败”。本节不要求已经完成夹持。

### 5.5 接近、夹紧、Attach 与抬升

**目标：把到达抓取位置扩展成一个有正确场景变化的 Pick 子任务。**

使用 `SerialContainer` 组织抓取阶段：

```text
接近 MoveRelative -> 抓取状态 -> 允许必要接触
       -> 关闭夹爪 MoveTo -> Attach -> 抬升 MoveRelative
```

以上是行为顺序；实现时要结合 5.4 的生成器和传播方向安排 Stage 接口。

每次只增加一个机制：

1. 接近与抬升：用 `MoveRelative` 和笛卡尔规划器，明确方向向量所在坐标系和距离范围。
2. 夹爪开合：使用已核对的关节值、限位和实际控制器接口。
3. 接触与附着：通过 `ModifyPlanningScene` 设置必要碰撞例外并 Attach 物体。
4. 验证抬升时附着物体随机器人参与后续碰撞检查。

| 状态 | 世界物体 | Attached Object | 应验证的含义 |
|---|---|---|---|
| 抓取前 | 目标存在 | 无该目标 | 物体位姿固定在环境中 |
| Attach 后 | 目标从世界物体集合移出 | 附着到指定 Link | 物体相对该 Link 的位姿保持固定 |
| 抬升后 | 无独立的该目标 | 继续附着 | 后续规划考虑持物几何 |

只放开物体与指定接触 Link 等必要碰撞对。若支撑面接触需要例外，明确允许和恢复的阶段，不得关闭整机碰撞检查。

**验收：** 可以规划并在 Mock 中执行到抬升结束，通过场景查询确认附着对象 ID 和 Link。规划分支中的场景变化与执行后服务端场景必须分别验证。

### 5.6 放置、Detach 与完整 Pick & Place

**目标：形成单臂完整抓放闭环。**

```text
持物状态 -> Connect -> 放置接近 -> 放置状态
        -> 打开夹爪 -> Detach -> 撤离 -> 返回
```

学习 `GeneratePlacePose` 与 `ComputeIK` 的组合，确保放置候选继承正确的持物状态。目标物体的放置位姿与末端目标位姿要通过附着关系转换，不能直接把物体中心当作 TCP 目标。

实践：

1. 先设置一个固定可达的放置目标，完成持物搬运和下降规划。
2. 添加打开夹爪、Detach、撤离与必要碰撞规则恢复。
3. 返回记录的起始关节状态或已验证的安全关节目标。
4. 规划完整任务，选择一条完整解，执行该解并检查终态。
5. 从重置后的相同场景重复运行，检查物体残留、附着残留和初始状态。

**验收：** 完整任务执行成功；目标已 Detach 并出现在世界场景的预期放置位姿，机器人最终关节反馈符合目标。返回动作结束后的 TCP 不能用来衡量先前放置点误差。

#### 贯穿 5.4～5.6 的状态转移核对表

每次增加一个 Stage，都要更新这张表。表中的内容是预期状态，不是未经验证的事实；具体查询命令和接口以当前 Jazzy/MTC 环境实际提供的能力为准。

| 阶段 | 机器人预期状态 | 物体预期状态 | 必须保留的验证证据 |
|---|---|---|---|
| 初始状态 | 从当前关节反馈建立起始状态 | 目标在世界物体集合中，不在附着物体集合中 | 初始关节状态、物体 ID 与位姿、场景快照 |
| 接近与抓取目标 | 末端到达候选抓取状态附近 | Attach 前仍属于世界物体 | 任务解对应的抓取目标、相关 Stage 结果 |
| 关闭夹爪并 Attach | 夹爪执行已核对的关节目标 | 目标从世界物体集合移出，并附着到预期 Link | 执行结果；世界物体与附着物体查询；附着 Link 和相对位姿 |
| 抬升与搬运 | 机器人沿规划路径持物运动 | 附着关系持续存在，持物几何参与后续碰撞检查 | 完整解中的阶段结果、执行后场景状态 |
| 放置接近与下降 | 末端到达放置目标对应的状态 | Detach 前仍附着于机器人 | 放置目标推导、任务解与执行结果 |
| 打开夹爪并 Detach | 夹爪执行打开目标，机器人与物体分离 | 目标不再附着，并回到世界物体集合中的预期放置位姿 | 附着集合与世界集合查询、最终物体位姿 |
| 撤离与返回 | 机器人到达记录的安全目标或起始关节目标 | 放置物体留在世界场景中 | 最终关节反馈、场景终态、执行结果 |

**重要区分：** MTC 求解过程中各分支的场景状态，与任务执行结束后服务端的实际 PlanningScene 状态，必须分别核对。夹爪关闭或 Attach 成功本身不证明发生了真实物理夹持。

### 5.7 单变量实验与任务失败分析

**目标：理解任务为什么有解、为什么失败，完成 Roadmap 要求的参数修改实验。**

| 实验 | 只修改的输入 | 主要观察 |
|---|---|---|
| 抓取姿态 | 抓取方向或候选角度 | 候选数量、IK、连接路径和关节限位 |
| 接近距离 | 接近距离范围 | 直线路径、碰撞和可达范围 |
| 物体位置 | `world` 中的物体位置 | 抓取与放置两段是否仍有完整解 |

每组先保留可成功的基线，再逐步修改；每次重置初始状态和场景。记录失败样本，不通过同时修改多个参数掩盖原因。

至少完成三类故障：

- 初始化或属性错误：例如错误的 Group、缺失的必要属性。
- 几何规划失败：例如不可达抓取目标、接近路径碰撞。
- 执行链路失败：在 Fake 中使指定控制器不可用，区分完整任务有解与执行失败；实验后恢复控制器。

**验收：** 能根据初始化异常、Stage 解/失败信息、碰撞对、Action 结果逐层定位。任务树里某个 Stage 没有解可能是上游未提供输入，不能一律认定它就是根因。

### 5.8 左右臂分别抓取目标

**目标：完成 Roadmap 的双臂基本流程，形成可复用任务构建逻辑。**

将已经跑通的单臂程序提取为接收机械臂配置和任务输入的构建函数，参数至少覆盖 Group、夹爪、EEF、末端/TCP、物体 ID、抓放目标和开合目标。

按顺序验证：

1. 左臂抓放自己的目标，右臂保持在已知安全姿态。
2. 右臂抓放自己的目标，左臂保持在已知安全姿态。
3. 在同一场景放置两个不同 ID 的目标。左臂任务执行结束并确认最终执行结果后，重新读取 `/joint_states` 与 PlanningScene；基于更新后的机器人状态和场景，重新构建右臂 Task，再规划并执行右臂任务。不得复用左臂执行前生成的旧 Task 或旧 Solution。

两臂始终保留在完整机器人碰撞模型中。先完成的放置物体必须继续参与另一臂的碰撞检查。一次双臂顺序试验中，不得在左右臂任务之间重置场景；只有开始下一次独立复现实验时，才按记录恢复干净初始状态。

**验收：** 同一份核心任务逻辑支持两臂，完成顺序抓放并分别记录执行与场景结果。双臂同时运动、交接、相对位姿对齐属于 Stage 9。

### 5.9 阶段复盘与交付

从干净启动状态按文档复现：已有演示、手写单臂任务、参数变化实验、失败案例、双臂顺序任务。

固定场景至少重复三次，逐次记录成功或失败及原因。每次独立重复开始前，都从记录的干净初始状态恢复机器人与场景；但在单次双臂顺序试验内部，左臂完成后必须保留其放置结果供右臂规划使用。这只是基础可重复性检查，不据此宣称系统具有工业可靠性或真实抓取成功率。

最终独立解释：

```text
Stage 3：Trajectory -> Controller -> Hardware
Stage 4：Target -> Motion Planning -> Trajectory
Stage 5：Task -> Stages / Scene States -> Complete Solution -> Execution
```

---

## 五、代码、构建与实验记录

### 拟新增的学习交付物

下面是后续逐步创建的结构，本次制定计划不生成完整抓放实现：

```text
src/openarm_mtc_learning/
├── CMakeLists.txt
├── package.xml
├── src/
│   ├── minimal_mtc_demo.cpp
│   └── pick_place_demo.cpp
├── launch/
│   └── learning_mtc.launch.py
└── config/
    └── learning_task.yaml
docs/
├── 05_stage5_plan.md
├── 05_mtc_basics.md       # 学员实验记录，逐步填写
└── 05_stage_summary.md   # 完成验收后再写
```

初期只创建最小实验需要的文件。抓放程序成熟后再提取共用函数，避免过早设计框架。

### 构建闭环

每次新增接口或依赖，同步核对 `package.xml` 和 `CMakeLists.txt`。核心依赖包括 `rclcpp`、`moveit_task_constructor_core`；场景消息、几何消息和其他库按实际使用添加。

CMake 必须覆盖 C++17、`find_package`、目标链接、`ament_target_dependencies`、`install(TARGETS ... DESTINATION lib/${PROJECT_NAME})`，以及 Launch/配置目录安装。Launch 使用的 Python 包也应在清单中声明运行依赖。

一次代码实验的实现与验证覆盖以下链路，可分多轮完成：

```text
学员编写/修改
  -> 核对 CMakeLists.txt + package.xml
  -> colcon build --packages-select openarm_mtc_learning
  -> source install/setup.bash
  -> 启动已确认的 Fake 基础环境
  -> 运行学习程序
  -> CLI / 任务解 / PlanningScene 验证
```

依赖包需事先已构建并加载；若尚未满足，先定位缺失依赖再补齐。具体 Launch 参数随实现定义，不把本文拟定名称当成已经存在的命令。

每次实验明确容器、工作空间、终端用途与 overlay。只读查询无需重新编译；文档修改也无需启动机器人。

### 记录字段

| 字段 | 含义 |
|---|---|
| `arm_group / object_id` | 本次使用的机械臂与目标 |
| `initial_state / scene` | 起始关节和碰撞场景，可复现实验的前提 |
| `object_pose / place_pose` | 输入位姿，含坐标系与单位 |
| `grasp_parameters / approach_distance` | 抓取设置和接近距离 |
| `planning_success / solution_count` | 是否存在完整任务解及其数量 |
| `planning_time / trajectory_duration` | 规划耗时与运动轨迹时长，分开记录 |
| `failure_stage / evidence` | 失败环节及日志、碰撞或接口依据 |
| `stage_state_transition` | 每个关键 Stage 前后的机器人状态、世界物体 ID、附着物体 ID 与必要碰撞例外 |
| `execution_result` | 最终执行结果，不使用 Goal 接受状态代替 |
| `final_joint_error / final_object_state` | 关节误差与目标所在场景集合、位姿 |

先用 Markdown 表格或简单 CSV，不开发复杂 Benchmark 系统。

## 六、避坑与面试赋能

### 工程排雷

1. **所有权：** `task.add(std::move(stage))` 后原 `unique_ptr` 为空，禁止继续通过它调用方法。监视 Stage 所用的非拥有指针必须对应仍由 Task/Container 持有的对象，任务重建后不能复用旧指针。

2. **版本：** 以容器中实际安装或构建的 Jazzy 依赖为准。本仓库 MTC 使用 `task.h`、`stages/compute_ik.h` 等真实存在的 ROS 2 头文件；不能仅为统一扩展名改成不存在的 `.hpp`。ROS 2 消息及 MoveIt 接口按实际提供的 `.hpp` 使用。

3. **场景与控制：** 核对物体 ID、EEF、Link、TCP 和 Action 类型。恢复碰撞规则时要结合撤离过程，避免尚在接触就引入碰撞，也避免任务结束后遗留不必要例外。

4. **C++ 生命周期：** 消息智能指针使用 `->`；回调不捕获即将销毁的局部引用；成功和异常路径都要处理 Executor 停止与线程回收。

### 面试快问快答

**MTC 与连续调用 MoveGroupInterface 有什么区别？**

MTC 将多阶段任务表达为带机器人和场景状态的子问题，并组合候选解。某个抓取姿态有 IK 解，还需要与接近、搬运、放置等阶段共同形成完整可行解。

**GenerateGraspPose、ComputeIK、Connect 各做什么？**

三者分别负责抓取目标候选、目标对应的关节解，以及两侧状态之间的运动连接。三层都可能失败，所以“目标已生成”不能代表“机器人能完成抓取”。

**Attach 是否意味着真的抓住了物体？**

Attach 改变 PlanningScene 中物体与机器人 Link 的关系，使后续规划按持物几何检查碰撞。它不验证接触力、摩擦和滑落，Fake Hardware 也无法提供这些物理证据。

**为什么规划成功仍可能执行失败？**

规划证明在模型和场景条件下存在任务解；执行还依赖控制器、Action 接口、当前状态以及轨迹约束。应结合最终执行结果、关节反馈和场景终态判断，不能以 Goal 接受为成功依据。

## 七、范围、时间与止损

建议按约 **3～5 周、累计 18～30 小时**安排，只作为初始预算区间，不是硬性期限或质量指标。若环境、API 或控制器问题导致某一环节超时，优先回退到最近一次成功的最小任务，保留日志并定位根因；不要为了赶进度同时引入多个新机制。

| 内容 | 建议投入 |
|---|---:|
| 5.1～5.2 架构与已有演示 | 3～5 小时 |
| 5.3～5.4 最小程序与抓取候选 | 4～6 小时 |
| 5.5～5.6 完整单臂抓放 | 6～10 小时 |
| 5.7～5.9 变化实验、双臂与复盘 | 5～9 小时 |

必须深入：Stage 数据流、完整 Solution、TCP、Attach/Detach、碰撞例外和失败分析。Alternatives、Fallbacks、自定义代价等按需了解；自定义 Stage 与复杂任务框架作为选修。

后续阶段处理：Gazebo 物理抓取、RGB-D 与 CameraInfo、外部 Pose 接口、GDRNPP、双臂协调对齐、MuJoCo 与 Sim-to-Sim。已有仓库包含相关实现不代表本阶段需要全部讲解。

卡住时先把任务缩回最近一次成功的最小结构，固定场景、减少候选，再定位配置、几何规划或执行层。保留已有程序作为对照，按根因做单变量修改。

## 八、参考资料

参考资料以本地 `third_party/moveit_task_constructor` 和容器实际头文件为 API 依据；[MTC 基本概念](https://moveit.github.io/moveit_task_constructor/basics.html) 与 [MoveIt 官方抓放教程](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html) 用于理解结构，后者为 Rolling 文档，示例须核对后再用于 Jazzy/OpenArm。
