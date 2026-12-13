# Sunday Manipulator

以下基础版包含 rTT02 躯干与 RX75S 左右臂，共 24 个刚体、4 个固定关节和 19 个可动关节，其中躯干 5 轴、左右臂各 7 轴。原始质量之和为 66.391 kg。基座为 `base_link`，Z 轴向上，两腕末端坐标系为 `l_link8` 和 `r_link8`。

| 使用环境 | 资产入口 | 加载方式 |
| --- | --- | --- |
| URDF | [urdf/sunday.urdf](urdf/sunday.urdf) | 与仓库中的 meshes 目录一同使用，网格路径相对于 URDF 文件解析 |
| MuJoCo | [mujoco/sunday.xml](mujoco/sunday.xml) | 原生 MJCF，包含 19 个同名位置执行器，依赖 meshes 目录 |
| NVIDIA Isaac Sim | [usd/sunday.usdc](usd/sunday.usdc) | 可单独复制，在场景中作为 USD Reference 加载，默认 prim 为 `/Sunday` |
| 浏览器 | [preview](preview) | 本地生成网页资源后可使用关节滑块、末端拖动及坐标读数 |

## 液晶仪表抓放工作站

![MuJoCo 整机与料框视图](assets/workcell.jpg)

| 资产 | MuJoCo | Isaac Sim / USD | 可编辑源 |
| --- | --- | --- | --- |
| 抓放工作站 | [workcell.xml](mujoco/workcell.xml) | [workcell.usdc](usd/workcell.usdc) | [场景构建脚本](scripts/build_workcell.py) |
| 带手整机，39 自由度 | [sunday_full.xml](mujoco/sunday_full.xml) | [sunday_full.usdc](usd/sunday_full.usdc) | [完整 URDF](urdf/sunday_full.urdf) |
| 液晶仪表总成，自由刚体 | [panel.xml](mujoco/panel.xml) | [panel.usdc](usd/panel.usdc) | [Blender](assets/panel/instrument.blend) · [STEP 压缩包](assets/panel/SC3EA-3820010-D2.step.gz) |
| 两列八槽料框，固定 | [bin.xml](mujoco/bin.xml) | [bin.usdc](usd/bin.usdc) | [槽位与尺寸参数，米](assets/bin/layout.json) |

从仓库根目录运行以下命令可以打开工作站，验证模型，或将面板复位到指定槽位。Isaac Sim 中打开 `usd/workcell.usdc` 并播放即可。单独引用面板 USD 时请保留相邻的 `meshes/panel` 相对目录，以解析标签纹理。

```sh
uv sync --locked
uv run python -m mujoco.viewer --mjcf=mujoco/workcell.xml
uv run python scripts/panel_task.py --panel panel_03
uv run python scripts/validate_workcell.py
uv run python scripts/reset_panel.py --row 7 --column 1
/path/to/isaac-sim/python.sh scripts/validate_workcell_isaac.py
```

- **机器人**。整机 STEP 中的左右五指手、相机支架与 Gemini 相机外壳按各自腕部零位配准。五指各有两段独立驱动，正角度闭合。驱动名称如 `l_index_1_joint` 与 `r_thumb_2_joint`，MuJoCo 以弧度设置位置目标。手指分段、铰轴、行程、力矩、附件质量和惯量均为仿真假设，原始总装未给出执行器和传动参数。相机入口为 MuJoCo 的 `l_wrist_camera`、`r_wrist_camera` 和 USD 对应相机外壳下的 `wrist_camera`。视场与光轴根据外壳及手指位置估计。
- **面板**。包围盒为 242.97 × 129.75 × 57.66 mm。物体原点在 CAD 包围盒中心，X 朝屏幕右侧、Y 朝屏幕上侧、Z 指向屏幕外。运行时网格按部件和材质减面，保留熄屏玻璃、外壳、卡扣和标签。完整分辨率外观见 [Blender 四视图](assets/panel/preview.jpg)。物理模型使用 0.48 kg 的估计质量和六个接触盒。实物标签为 SC3EBE-3820010-D2，CAD 型号为 SC3EA-3820010-D2，两者的几何差异仍待实测。
- **工位**。依据 1.jpg 和 1.qt 重建料框外壁、纵向隔板及中间下凹的横向隔板。槽中心距估计为横向 260 mm、纵向 79 mm。料框直接落地，默认装八件独立的自由刚体。行号 0 至 7 从机器人侧起算，列号 0 至 1 沿料框 +X 排列。带面上的黑色定位工装沿 +Y 输送 350 mm，`place_pose` 随工装运动。料框位置、已装槽位和工装行程见 [任务配置](assets/bin/task.json)。
- **作业流程**。视频约 0–3 秒可见多件竖放的低位周转框，约 6–12 秒可见带面上的黑色定位工装与屏面朝上的仪表。按本任务要求把单只工作料框直接放在地面。一个回合从八件中选一件，提离框沿，翻转至屏面朝上，放入工装，释放后稳定 0.25 秒，再沿带线送出。几何尺度与 0.12 m/s 的指令速度是仿真设定。
- **MuJoCo 策略接入**。在仓库根目录从 `scripts.panel_task` 导入 `PanelTask`。调用 `mujoco.mj_resetData(model, data)` 后，用 `task = PanelTask(model, data, panel="panel_03")` 选择目标。命名顺序为 `panel`、`panel_01` 至 `panel_07`，对应配置中的槽位顺序。每步写入机器人驱动，调用 `mujoco.mj_step(model, data)` 后调用 `task.update()`。返回值依次为 `pick`、`place`、`dispatch`、`success`；任务对象控制第 40 个执行器 `belt_index`。提离判据要求目标仍与手部接触且整个面板超过框沿。落座判据检查指定面板与工装接触、手部脱离、朝向及中心偏差。用 `reset_panel(model, data, row, column, panel)` 可把指定面板移到空槽。
- **Isaac 接入**。抓取物体位于 `/workcell/panel*`，移动工装位于 `/workcell/carrier`，目标坐标系是其下的 `place_pose`。通过 `/workcell/belt_index` 的线性 drive 目标控制送出。Python 阶段判定器使用 MuJoCo 接口。验证覆盖初始多件稳定接触、指定点的位置可达性和落座后的输送，完整抓放轨迹由策略生成。
- **重新生成**。修改完整 URDF 后执行 `uv run python scripts/build_physics.py --full`。修改料框参数或工位后执行 `uv run python scripts/build_workcell.py`。如修改 Blender 面板材质或形状，先用 Blender 5.2 执行 `blender -b assets/panel/instrument.blend -P scripts/export_panel.py`，再构建工位。面板与料框的 MJCF 和 USD 均可独立复用。

## 加载

在仓库根目录运行以下命令建立或复现工具环境。使用已安装的模拟器直接加载对应资产时，可跳过此步。

```sh
uv sync --locked
uv run python scripts/validate.py
```

MuJoCo 桌面预览可通过以下命令启动。程序控制时按关节名称访问执行器，例如 `data.actuator("l_joint4").ctrl[0] = 0.2`。转动关节使用弧度，升降轴使用米。

```sh
uv run python -m mujoco.viewer --mjcf=mujoco/sunday.xml
```

在 Isaac Sim 的场景中添加 USD Reference，选取 `usd/sunday.usdc`。例如引用到 `/World/Robot` 后，可通过物理张量接口的 `/World/Robot/base_link` 获取 articulation。场景可自行配置地面、重力、时间步长和照明。USD 含固定到世界的关节、全部刚体、质量属性、凸碰撞体及位置驱动。USD 属性中的角度使用度，PhysX 张量 API 的转动关节目标使用弧度。

网页预览通过本机 HTTP 服务提供。运行后打开终端显示的地址，拖动腕部圆点可操作单臂的位置逆运动学。

```sh
uv run python scripts/build_preview.py
uv run python -m http.server 8000 --bind 127.0.0.1 --directory preview
```

## 模型约定

- URDF 是装配、限位、质量、质心和惯量的来源。固定关节将法兰安装在 Link3 的 X = ±40 mm、Y = 0、Z = 353 mm 处。每侧校验 Ø92 mm 节圆上的 6 个螺栓孔及 1 个定位孔。
- 三种格式均保留原始可视三角面。URDF 保留原始碰撞网格。MuJoCo 与 Isaac 使用每连杆一个凸包的接触近似，默认关闭整机自碰撞，并保留与外部物体的碰撞能力。精细间隙和穿孔接触需更精细的碰撞分解。
- 仿真位置驱动的增益属于预设参数。双臂沿用源 URDF 的力矩上限。躯干源文件将 effort 和 velocity 写为 0，其真实执行器规格未知，因此仿真驱动未施加躯干力上限。速度限制没有作为运行时速度控制器实现。
- 升降轴为 `joint1`，其余躯干关节为 `joint2` 至 `joint5`。臂关节为 `l_joint1…7` 与 `r_joint1…7`。跨引擎控制时按名称映射自由度，各引擎的内部排列可以不同。

## 重新生成与验证

修改 URDF 或源 STL 后，在仓库根目录执行以下命令。构建只依赖仓库内的源资产及 uv 锁定依赖。

```sh
uv run python scripts/build_physics.py
uv run python scripts/build_preview.py
uv run python scripts/validate.py
```

验证器通过 yourdfpy 加载全部可视与碰撞网格，核对法兰孔，用 OpenUSD 检查刚体、质量、安装坐标系、轴向和限位，并对比 MuJoCo 与 URDF 的 6 组全身正运动学结果。MuJoCo 验证还包括 1000 步重力仿真。

独立的 [Isaac 物理验证](scripts/validate_isaac.py) 应使用 Isaac Sim 自带或已安装 Isaac Sim 的 Python。它把资产作为外部引用加载，使用 PhysX 张量接口控制升降轴和两臂，并检查 60 Hz 重力仿真中的关节范围。此次验证使用 MuJoCo 4.1.0、OpenUSD 26.11 和 Isaac Sim 5.1.0 的 Kit/PhysX 运行时。

```sh
/path/to/isaac-sim/python.sh scripts/validate_isaac.py
```

几何与惯量来自工作区中的 rTT02shuangbi2026、RXL75S-6F-4C 和 RXR75S-6F-4C 模型。详细 STEP 总装、未引用零件与原始压缩包不属于运行时依赖。
