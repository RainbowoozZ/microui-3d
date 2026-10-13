# microui-3d

基于 [rxi/microui](https://github.com/rxi/microui) 即时代模式 GUI 的 **3D 演示工程**：
旋转方块 + 锥桶 + RGB 世界坐标系的固定功能 OpenGL 场景（`glBegin/glEnd`），
microui 负责 2D 覆盖层（相机切换 / 转速滑条 / 坐标轴开关）+ 底部状态栏 + 事件历史栏。

本仓库从原「microui 架构解析工程」中**独立抽出**，配套完整的
**架构 · 需求 · 性能 · 测试** Web 文档页。

## 成果一览

| 交付物 | 位置 |
|---|---|
| 🚀 3D demo（模块化：8 模块 + main 组合根） | [`examples/3d/main.c`](examples/3d/main.c) |
| 🧪 单元测试 + 微基准（42 例，零依赖） | [`tests/3d/`](tests/3d/) |
| 🖼️ 5 张 PlantUML 架构图（源 + SVG） | [`diagrams/3d/`](diagrams/3d/) |
| 📄 架构 / 需求 / 性能 / 测试 Web 页 | [`docs/3d/index.html`](docs/3d/index.html) |
| 📋 需求台账（含性能指标） | [`docs/3d/requirements.md`](docs/3d/requirements.md) |
| 🔧 编译脚本 | [`scripts/build.py`](scripts/build.py) |
| 🔧 拉 SDL2 脚本 | [`scripts/fetch_sdl.py`](scripts/fetch_sdl.py) |
| 🔧 渲染 puml→svg / 生成 Web 页 | [`scripts/render_diagrams.py`](scripts/render_diagrams.py) · [`scripts/build_site_3d.py`](scripts/build_site_3d.py) |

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

> **操作**：点击 3D 区域（左上角面板之外）进入自由视角——`W/A/S/D` 移动、鼠标转头，
> `ESC` 退出锁定；左上角面板可切换 透视/顶视/前视/侧视/自由 相机。microui 自带字体图集
> `atlas.inl` 只有 ASCII 字形，所以面板文案用英文。
>
> **状态栏**：实时 FPS、CPU 占用、DDR 总量、本程序内存、GPU 使用率（Windows API，
> 需 `-lpsapi -lpdh`；GPU 计数器不可用时显示 `N/A`）。**事件历史栏**记录相机切换 /
> 鼠标锁定进出 / 转速 / 坐标轴开关。

## 重新生成图表与文档页

```bash
python scripts/build.py test          # 跑 UT + 微基准 -> tests/3d/output.txt
python scripts/render_diagrams.py     # diagrams/3d/*.puml -> *.svg
python scripts/build_site_3d.py       # 从模板 + puml + 测试输出生成 docs/3d/index.html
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
│                             #   renderer/scene/ui + main 组合根 + module.h）
├── tests/3d/                 # 单元测试 + 微基准（零依赖，42 例）
├── scripts/                  # build / fetch_sdl / render / build_site_3d
├── diagrams/3d/              # 架构 5 图（*.puml + *.svg）
├── docs/3d/                  # index.html + site.template.html + requirements.md
├── bin/                      # 编译产物（gitignore）
└── third_party/              # 下载的 SDL2（gitignore）
```

## License

microui 本体为 MIT（© rxi）。本工程的示例、图表、脚本与文档仅作学习交流用途。