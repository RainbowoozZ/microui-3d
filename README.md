# microui-3d

基于 [rxi/microui](https://github.com/rxi/microui) 即时代模式 GUI 的 **3D 演示工程**：
旋转方块 + 锥桶 + RGB 世界坐标系的固定功能 OpenGL 场景（`glBegin/glEnd`），
microui 负责 2D 覆盖层（相机切换 / 转速滑条 / 坐标轴开关）+ 底部状态栏 + 事件历史栏。

本仓库从原「microui 架构解析工程」中**独立抽出**，配套完整的
**架构 · 需求 · 性能 · 测试** Web 文档页。

## 成果一览

| 交付物 | 位置 |
|---|---|
| 🚀 3D demo（模块化：10 模块 + main 组合根，含 Lua 驱动机械臂动画 + 终端实时交互） | [`examples/3d/main.c`](examples/3d/main.c) |
| 🧪 单元测试 + 微基准（42 例，零依赖） | [`tests/3d/`](tests/3d/) |
| 🖼️ 5 张 PlantUML 架构图（源 + SVG） | [`diagrams/3d/`](diagrams/3d/) |
| 📄 架构 / 需求 / 性能 / 测试 Web 页 | [`docs/3d/index.html`](docs/3d/index.html) |
| 📋 需求台账（含性能指标） | [`docs/3d/requirements.md`](docs/3d/requirements.md) |
| 🔧 编译脚本 | [`scripts/build.py`](scripts/build.py) |
| 🔧 拉 SDL2 脚本 | [`scripts/fetch_sdl.py`](scripts/fetch_sdl.py) |
| 🔧 渲染 puml→svg / 生成 Web 页 | [`scripts/render_diagrams.py`](scripts/render_diagrams.py) · [`scripts/build_site_3d.py`](scripts/build_site_3d.py) |
| 🤖 机械臂 Phase 1（Lua 驱动 headless + 事件日志） | [`examples/robot/`](examples/robot/) |
| 🧪 机械臂单元测试 + 微基准（150 例） | [`tests/robot/`](tests/robot/) |
| 🖼️ 机械臂 4 张 PlantUML 架构图 | [`diagrams/robot/`](diagrams/robot/) |
| 📄 机械臂 Web 文档页 + 需求台账 | [`docs/robot/index.html`](docs/robot/index.html) · [`docs/robot/requirements.md`](docs/robot/requirements.md) |
| 🔧 拉 Lua 5.4 / 生成机械臂文档页 | [`scripts/fetch_lua.py`](scripts/fetch_lua.py) · [`scripts/build_site_robot.py`](scripts/build_site_robot.py) |

## 核心架构原则

**「增加一个模块 ≈ 需求 2 天；删除一个模块 ≈ 10 分钟。」**

`examples/3d/` 按一个文件一个关注点拆分：纯逻辑层（`math3d` / `camera` / `eventlog`，
零依赖、可 UT）+ IO 层（`renderer` / `scene` / `metrics` / `ui`），`main.c` 里一张
`Module[] g_modules` 注册表完成 init → step → render → shutdown 编排（表序 = 执行序 / Z 序）。
增/删/替换模块 = 增/删一个文件 + 注册表一行（+ 可选链接库）。

## 快速开始

```bash
# 1. SDL2 开发库（缺省用 D:/msys64/ucrt64；否则先拉一份）
python scripts/fetch_sdl.py

# 2. 编译
python scripts/build.py                 # 3D demo + 单元测试
python scripts/build.py 3d              # 只编 3D demo
python scripts/build.py test            # 只编 + 跑单元测试/微基准

# 3. 运行
./bin/microui_3d_demo.exe               # ESC 退出鼠标锁定，关窗退出
```

## 机械臂 Phase 1（Lua 驱动 headless）

纯命令行、无窗口的 6-DOF 机械臂仿真：用一段 **Lua 脚本**驱动机械臂动作，执行过程记录为
**事件日志**（输入逻辑 + 每个时间片各关键点的**世界坐标** + **运动信息**），`arm.debug(bool)` 开关调试。

```bash
# 拉真 Lua 5.4（vendor 到 third_party/lua，首次）
python scripts/fetch_lua.py

# 编译 headless 执行器（内嵌 Lua）+ 单元测试
python scripts/build.py robot           # -> bin/robot_headless.exe
python scripts/build.py robot-test      # 150 例 UT + 微基准 -> tests/robot/output.txt

# 运行：加载一段 Lua 脚本让机械臂执行动作
./bin/robot_headless.exe examples/robot/scripts/demo.lua

# 交互式 REPL：逐条键入 arm 命令实时驱动（-i 后可选先跑一段脚本）
./bin/robot_headless.exe -i
./bin/robot_headless.exe -i examples/robot/scripts/demo.lua
```

Lua 侧暴露 `arm` 模块（关节号 1-based）：`arm.home()` / `arm.set_joint(i, q)` /
`arm.set_q{…}` / `arm.move_joint(i, q)` / `arm.move_q{…}` / `arm.move_pose(x,y,z)`（IK 逆解）/
`arm.step()` / `arm.where()` / `arm.debug(bool)` / `arm.speed(v)` / `arm.dt(s)`。
逆解采用阻尼最小二乘（DLS），带关节限位；不可达目标会记录残差并返回失败。

> 纯逻辑层（`math4` / `robot` / `kinematics` / `arm`）零依赖、零 IO：脱离 Lua 直接可测；
> `arm` 的事件日志走注入的 sink，默认 `printf`，测试里换成计数函数。

## 3D demo 里的机械臂动画

3D demo 现在也在场景里渲染 6-DOF 机械臂：启动时加载一段 Lua 脚本（默认
`examples/robot/scripts/demo3d.lua`，用环境变量 `MICROUI_ROBOT_LUA` 覆盖），把
`home / move_joint / move_q / move_pose / wait` 逐个入队为**关节空间路点**，逐帧
插值播放并循环。`move_pose(x,y,z)` 用 Y-up 世界坐标（与场景坐标轴一致），**加载时**
做 DLS 逆解；渲染时把 DH 的 Z-up 基座换成场景的 Y-up。脚本加载失败不致命——机械臂
停在 home 位姿，demo 照常运行。

```bash
python scripts/build.py 3d              # 3D demo 已内嵌 Lua 5.4 + 机械臂核心
./bin/microui_3d_demo.exe               # 场景里的机械臂按脚本循环运动
MICROUI_ROBOT_LUA=my_script.lua ./bin/microui_3d_demo.exe   # 换一段脚本
```

**终端实时交互**：demo 从终端启动后，聚焦该终端即可直接敲 `arm` 命令实时指挥机械臂，
例如 `arm.move_joint(2, 0.9)`、`arm.move_pose(0.5, 0.4, 0.2)`。命令以非阻塞方式入队
（`move_pose(...)` 返回 `true`/`false`），窗口里的机械臂会实时跟过去；`Ctrl+Z` 停止输入，
demo 照常运行。后台线程读 stdin、主线程逐行 eval，渲染循环永不阻塞。

> 相比 headless 的 `scripts/demo.lua`，3D 侧的绑定是**非阻塞**的：`move_*` 只入队不
> 阻塞到收敛，时间片推进交给 `robot3d_step`（每帧调用一次 `arm_step_once`）。

> **操作**：点击 3D 区域（左上角面板之外）进入自由视角——`W/A/S/D` 移动、鼠标转头，
> `ESC` 退出锁定；左上角面板可切换 透视/顶视/前视/侧视/自由 相机。microui 自带字体图集
> `atlas.inl` 只有 ASCII 字形，所以面板文案用英文。
>
> **状态栏**：实时 FPS、CPU 占用、DDR 总量、本程序内存、GPU 使用率（Windows API，
> 需 `-lpsapi -lpdh`；GPU 计数器不可用时显示 `N/A`）。**事件历史栏**记录相机切换 /
> 鼠标锁定进出 / 转速 / 坐标轴 / 方块锥桶开关。

## 重新生成图表与文档页

```bash
python scripts/build.py test           # 跑 3D UT + 微基准 -> tests/3d/output.txt
python scripts/build.py robot-test     # 跑机器人 UT + 微基准 -> tests/robot/output.txt
python scripts/render_diagrams.py      # diagrams/**/*.puml -> *.svg（含 robot/）
python scripts/build_site_3d.py        # 生成 docs/3d/index.html
python scripts/build_site_robot.py     # 生成 docs/robot/index.html
```

> ⚠️ Windows 中文环境 JVM 默认 GBK，`render_diagrams.py` 已自动带
> `-Dfile.encoding=UTF-8 -Dsun.jnu.encoding=UTF-8`。

## microui 依赖与 submodule（联网后）

当前 `microui/` 是本地 vendored 的 rxi/microui v2.01 副本。要转成 git submodule，联网后执行：

```bash
git rm -r --cached microui
rm -rf microui
git submodule add https://github.com/rxi/microui microui
git commit -m "Track microui as a git submodule"
```

之后他人克隆本仓库用 `git clone --recurse-submodules <url>`（或克隆后
`git submodule update --init`）即可拿到 microui。

## 目录结构

```
microui-3d/
├── microui/                  # rxi/microui v2.01（vendored / 见上转 submodule）
├── examples/3d/              # 模块化 3D demo（math3d/camera/eventlog/metrics/
│                             #   renderer/scene/robot3d/term/ui + main 组合根 + module.h）
├── examples/robot/           # 机械臂：math4/robot/kinematics/arm（纯逻辑）
│                             #   + lua_bind/lua_repl/headless_main（IO · Lua · REPL）
│                             #   + scripts/demo.lua、scripts/demo3d.lua
├── tests/3d/                 # 单元测试 + 微基准（零依赖，42 例）
├── tests/robot/              # 机械臂单元测试 + 微基准（150 例）
├── scripts/                  # build / fetch_sdl / fetch_lua / render /
│                             #   build_site_3d / build_site_robot
├── diagrams/3d/              # 架构 5 图（*.puml + *.svg）
├── diagrams/robot/           # 机械臂架构 4 图（*.puml + *.svg）
├── docs/3d/                  # index.html + site.template.html + requirements.md
├── docs/robot/               # 同上（机械臂）
├── bin/                      # 编译产物（gitignore）
└── third_party/              # 下载的 SDL2 / Lua（gitignore）
```

## License

microui 本体为 MIT（© rxi）。本工程的示例、图表、脚本与文档仅作学习交流用途。