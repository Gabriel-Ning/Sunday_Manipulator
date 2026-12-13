# Sunday Manipulator

从地面料框中取出竖放的液晶仪表，翻转至屏面朝上，放入输送线上的定位工装。本仓库提供同一任务的两套入口：可交互的机器人工作站，以及从单张 RGB 图像估计面板六自由度位姿的基线。

[仿真加载与控制](SIMULATION.md) · [位姿识别案例](perception/README.md) · [下一轮实验计划](perception/NEXT_ITERATION.md)

## 工作站与面板资产

![双臂机器人、地面多件料框、输送线与料框俯视图](assets/workcell.jpg)

双臂机器人有 39 个驱动自由度，包含左右五指手、腕部相机和支架。地面料框有两列八槽，默认装八件独立面板。工装可沿输送线送出 350 mm。仿真已验证手指驱动、槽内支撑和面板落座后的输送；端到端取放成功率仍需用策略评测。

| 资产 | MuJoCo | Isaac Sim | 可编辑源 |
|---|---|---|---|
| 完整工作站 | [MJCF](mujoco/workcell.xml) | [USD](usd/workcell.usdc) | [任务配置](assets/bin/task.json) |
| 带手与腕部相机的整机 | [MJCF](mujoco/sunday_full.xml) | [USD](usd/sunday_full.usdc) | [URDF](urdf/sunday_full.urdf) |
| 液晶面板总成 | [MJCF](mujoco/panel.xml) | [USD](usd/panel.usdc) | [Blender](assets/panel/instrument.blend) · [STEP](assets/panel/SC3EA-3820010-D2.step.gz) |
| 分隔料框 | [MJCF](mujoco/bin.xml) | [USD](usd/bin.usdc) | [尺寸与槽距](assets/bin/layout.json) |

![面板背壳与标签、熄屏玻璃、框内遮挡和工装内正面](assets/panel/preview.jpg)

面板 CAD 包围盒为 **242.97 × 129.75 × 57.66 mm**。外观依据现场照片和视频重建，包括熄屏玻璃、背壳、金属卡扣与绿色标签。CAD 料号为 SC3EA-3820010-D2，实物标签为 SC3EBE-3820010-D2，抓取面的尺寸差异仍待实测。

## 单张 RGB 的面板位姿识别

输入 RGB、相机内参和 CAD。基线先定位料框，再判断每个槽的占用与面板朝向，最后将 CAD 上沿与图像边缘配准。图中的**预测可见 Mask**由预测位姿、估计框位及邻件遮挡共同投影生成；**真值 Mask**来自 Blender 的实例通道。局部 XYZ 轴直接显示面板正反朝向。

[![常规场景的 RGB、预测分割、真值分割与姿态对照](perception/examples/bin320-000005/comparison.jpg)](perception/examples/bin320-000005/comparison.jpg)

**遮挡下的失败案例。** 下图选中面板的平移误差为 7.7 mm，旋转误差为 177.3°。对照最下方的局部坐标轴，可以看到轮廓仍然相近时，抓取方向已经翻转。

[![低视角下的正反翻转案例](perception/examples/stress48-000002/comparison.jpg)](perception/examples/stress48-000002/comparison.jpg)

| 独立测试组 | 检出 / 目标 | 误检 | 平移中位误差 | 旋转中位误差 | 5 mm 且 5° 联合召回 |
|---|---:|---:|---:|---:|---:|
| 常规视角，64 幅 | 476 / 498 | 16 | 7.13 mm | 4.23° | 20.3% |
| 密集低视角，48 幅 | 224 / 627 | 30 | 5.74 mm | 4.70° | 10.4% |

中位误差仅统计检出的对应实例，联合召回以全部目标为分母。数据来自 Blender Cycles，共 368 幅、3,241 件，当前结果衡量合成场景表现。[全部四组图、原图、逐像素 Mask 和 R/t](perception/README.md) · [常规集完整指标](perception/regular_metrics.json) · [压力集完整指标](perception/stress_metrics.json)

## 本地运行

在仓库根目录打开工作站，或用附带的留出图运行识别并导出可见实例 ID 图。

```bash
uv run python scripts/panel_task.py --panel panel_03

uv run --group perception python perception/project_mask.py \
  perception/examples/bin320-000005/rgb.png \
  perception/examples/bin320-000005/sample.json predicted_mask.png
```
