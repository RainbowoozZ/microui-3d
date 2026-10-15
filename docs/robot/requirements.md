# robotics Phase 1 机械臂 —— 需求台账

> 本文件是机械臂仿真的单一事实来源。文档 Web 页（`docs/robot/index.html`）由
> `scripts/build_site_robot.py` 从本文件 + `diagrams/robot/*.puml` + `tests/robot/output.txt`
> 生成，因此页、图、代码不会漂移。

## 0. 目标与边界（Phase 1）

**目标**：一个**纯命令行、无窗口**的 6-DOF 机械臂仿真。用一段 **Lua 脚本**驱动机械臂动作，
脚本执行过程被记录成**事件日志**——每一句输入命令 + 每个时间片（time slice）上各关键点的
**世界坐标**与**运动信息**（关节速度 / 末端线速度），可**开关调试**。

**边界（本阶段不做）**：无动力学（力矩/惯量/重力仿真）、无碰撞检测、无物理引擎、无图形显示。
这些是 Phase 2/3 的内容；Phase 1 只做**运动学**（kinematics）+ **脚本驱动** + **事件输出**。

## 1. 核心架构原则

**「纯逻辑可测，IO 只负责打印。」**

- **纯逻辑层**（`math4` / `robot` / `kinematics` / `arm`）零依赖、零 IO，可脱离 Lua 直接 UT。
- `arm` 的日志通过**注入的 sink**（`arm_printf_fn`）输出：默认 `printf`，测试里换成计数函数——
  这样运动引擎本身依然可测。
- **IO 层**（`lua_bind` / `headless_main`）只做两件事：把 `arm` 暴露给 Lua，把 sink 接上 stdout。
- 一个文件一个关注点；新增机器人构型 = 在 `robot.c` 加一张 DH 表 + 一个 `robot_xxx()` 构造器。

## 2. 功能需求（FR）

| 编号 | 需求 | 模块 | 状态 |
|---|---|---|---|
| FR-1 | 正运动学：4×4 DH 变换 + 全帧（`fk_frames`）+ 末端/关键点世界坐标 | kinematics | ✅ |
| FR-2 | 逆运动学：阻尼最小二乘（DLS）求末端位点，带关节限位 | kinematics | ✅ |
| FR-3 | 几何雅可比（3×N 线速度），并列式数值校验 | kinematics | ✅ |
| FR-4 | 机器人数据模型：DH 关节表 + 限位 + home；内建 6-DOF 构型 | robot | ✅ |
| FR-5 | 3D 数学原语：vec3 / 列主序 mat4 / 四元数（含 slerp） | math4 | ✅ |
| FR-6 | 运动引擎：关节空间插值，按 dt 时间片推进，速度上限 | arm | ✅ |
| FR-7 | Lua 脚本驱动：`arm` 模块（home/set/move/pose/step/where/…） | lua_bind | ✅ |
| FR-8 | 事件输出：输入逻辑 + 每个时间片的状态/关键点世界坐标/运动信息 | arm | ✅ |
| FR-9 | 调试开关：`arm.debug(bool)` 切换详细（关键点+运动）/ 精简（状态行） | arm | ✅ |
| FR-10 | 单元测试 + 微基准，校验 FK/Jacobian/IK 鲁棒性并产出指标 | tests/robot | ✅ |
| FR-11 | 自动化 Web 文档页（架构 / 需求 / 性能 / 测试） | docs/robot | ✅ |
| FR-12 | 交互式 REPL（`-i`）：单行读入/求值，实时逐条驱动机械臂 | lua_bind / lua_repl | ✅ |

## 3. 非功能需求

| 指标 | 说明 |
|---|---|
| 无 IO 的纯逻辑可测 | math4 / robot / kinematics / arm 不 `#include` 任何 Lua/SDL/Windows 头 |
| 确定性 | 同一脚本同一输入，事件日志逐字节一致（无随机、无时钟抖动） |
| 可整体删除 | 机器人相关代码全部位于 `examples/robot/` + `tests/robot/` + `docs/robot/` + `diagrams/robot/`，单一子树 |
| 鲁棒性 | IK 不可达目标返回失败并记录残差；关节越界自动钳位 |

## 4. 性能指标（本机微基准，见 `tests/robot/output.txt`）

| 对象 | 吞吐 | 单次耗时 |
|---|---|---|
| `mat4_mul`（4×4 列主序矩阵乘） | ~87 M ops/s | ~11 ns |
| `quat_slerp`（四元数球面插值） | ~20 M ops/s | ~50 ns |
| `fk_end_position`（6-DOF 正运动学） | ~2.1 M ops/s | ~490 ns |

> 注：上述为 UCRT64 / 本机相对量级，随硬件波动；权威数值以
> `python scripts/build.py robot-test` 写出的 `tests/robot/output.txt` 为准。

## 5. 验收口径

- `python scripts/build.py robot` 编译出 `bin/robot_headless.exe`（内嵌 Lua 5.4）。
- `bin/robot_headless.exe examples/robot/scripts/demo.lua` 打印完整事件日志：`[input]` 行 +
  每个时间片的 `[state]` + `keypoints (world)` + `motion`，切换 `arm.debug` 生效。
- `bin/robot_headless.exe -i [script]` 进入交互式 REPL，逐条命令实时驱动机械臂。
- `python scripts/build.py robot-test` → **0 失败**，并输出三项微基准。
- `python scripts/render_diagrams.py` 渲染含 `diagrams/robot/` 的 `*.puml`。
- `python scripts/build_site_robot.py` 生成 `docs/robot/index.html`，无未解析占位符。