# RGB 位姿识别案例

点击对照图可查看原尺寸。上半部对比 RGB、预测可见 Mask 与 Blender 真值 Mask，同一槽位在两张图中使用相同颜色。轮廓视图叠加青色真值与橙色预测的完整 CAD 凸包，包含被隔板遮住的部分。底部放大同一件面板，在相同像素范围绘制真值和预测 XYZ 轴。

基线由料框定位、槽位分类和上沿配准组成。可见实例分割通过投射预测位姿下的面板与料框几何得到，投射时按深度处理隔板和邻件遮挡。输入为 RGB 与 K。真值用于展示和评分。两种 Mask 的 PNG 均保存原始 8 位实例 ID，背景为 0，槽号加一为像素值；可视化着色见对照图。

以下四个留出场景为有意选取的成功和失败案例。完整评测见[常规集](regular_metrics.json)和[压力集](stress_metrics.json)。

## 常规视角 · 五件竖放

场景 `bin320-000005`。5 件中检出 5 件，误检 0 件，漏检 0 件。局部图选取零基槽号 1，结果为 3.7 mm　3.2°。

[![常规视角 · 五件竖放的掩膜与位姿对照](examples/bin320-000005/comparison.jpg)](examples/bin320-000005/comparison.jpg)

[输入 RGB](examples/bin320-000005/rgb.png) · [预测 ID Mask](examples/bin320-000005/mask_pred.png) · [真值 ID Mask](examples/bin320-000005/mask_gt.png) · [内参与预测、真值位姿 JSON](examples/bin320-000005/sample.json)

## 常规视角 · 密集装载

场景 `bin320-000020`。14 件中检出 14 件，误检 0 件，漏检 0 件。局部图选取零基槽号 10，结果为 7.6 mm　4.5°。

[![常规视角 · 密集装载的掩膜与位姿对照](examples/bin320-000020/comparison.jpg)](examples/bin320-000020/comparison.jpg)

[输入 RGB](examples/bin320-000020/rgb.png) · [预测 ID Mask](examples/bin320-000020/mask_pred.png) · [真值 ID Mask](examples/bin320-000020/mask_gt.png) · [内参与预测、真值位姿 JSON](examples/bin320-000020/sample.json)

## 低视角 · 面板翻面误判

场景 `stress48-000002`。14 件中检出 14 件，误检 2 件，漏检 0 件。局部图选取零基槽号 1，结果为 7.7 mm　177.3°。

[![低视角 · 面板翻面误判的掩膜与位姿对照](examples/stress48-000002/comparison.jpg)](examples/stress48-000002/comparison.jpg)

[输入 RGB](examples/stress48-000002/rgb.png) · [预测 ID Mask](examples/stress48-000002/mask_pred.png) · [真值 ID Mask](examples/stress48-000002/mask_gt.png) · [内参与预测、真值位姿 JSON](examples/stress48-000002/sample.json)

## 低视角 · 整框漏检

场景 `stress48-000000`。16 件中检出 0 件，误检 0 件，漏检 16 件。局部图选取零基槽号 0，结果为 漏检。

[![低视角 · 整框漏检的掩膜与位姿对照](examples/stress48-000000/comparison.jpg)](examples/stress48-000000/comparison.jpg)

[输入 RGB](examples/stress48-000000/rgb.png) · [预测 ID Mask](examples/stress48-000000/mask_pred.png) · [真值 ID Mask](examples/stress48-000000/mask_gt.png) · [内参与预测、真值位姿 JSON](examples/stress48-000000/sample.json)

## 复现一个案例

从仓库根目录运行。此命令从输入 JSON 中仅读取 K，重新估计位姿后导出实例 ID 图。

```sh
uv run --group perception python perception/project_mask.py perception/examples/bin320-000005/rgb.png perception/examples/bin320-000005/sample.json predicted_mask.png
```

如只需要位姿，使用 [inference.py](inference.py) 的 `--K` 和 `--model` 参数。输出 R 为从面板到相机的旋转矩阵，t 为毫米单位的平移。面板 +Z 指向屏幕外，相机采用 OpenCV 坐标。

[回到工作站与资产](../README.md) · [继续迭代](NEXT_ITERATION.md)
