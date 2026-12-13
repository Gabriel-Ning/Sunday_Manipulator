# Sunday Manipulator

rTT02 躯干与 RX75S 左右臂的完整固定基座模型。整机包含 24 个刚体、4 个固定关节和 19 个可动关节，其中躯干 5 轴、左右臂各 7 轴。原始质量之和为 66.391 kg。基座为 `base_link`，Z 轴向上，两腕末端坐标系为 `l_link8` 和 `r_link8`。

| 使用环境 | 资产入口 | 加载方式 |
| --- | --- | --- |
| URDF | [urdf/sunday.urdf](urdf/sunday.urdf) | 与仓库中的 meshes 目录一同使用，网格路径相对于 URDF 文件解析 |
| MuJoCo | [mujoco/sunday.xml](mujoco/sunday.xml) | 原生 MJCF，包含 19 个同名位置执行器，依赖 meshes 目录 |
| NVIDIA Isaac Sim | [usd/sunday.usdc](usd/sunday.usdc) | 可单独复制，在场景中作为 USD Reference 加载，默认 prim 为 `/Sunday` |
| 浏览器 | [preview](preview) | 本地生成网页资源后可使用关节滑块、末端拖动及坐标读数 |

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
