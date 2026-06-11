# 快速入门

本文是 Airbot Calib 的最短上手路径，覆盖安装、启动、眼在手外标定和结果检查。完整 CLI 说明见 [`01-cli-usage.md`](01-cli-usage.md)。

## 1. 安装与启动

```bash
# 安装运行环境
uv sync --no-dev --inexact

# 交互式菜单（推荐）
uv run airbot-calib
# 在主菜单选择 [3] 相机外参标定（眼在手外）

# 或使用快速启动脚本
./quick_start.sh

# 也可以直接运行模块（跳过 CLI，需预先配置 config/calib_config.yaml）
uv run python -m airbot_calib.calibration.calib_hand_out_eye
```

> 目前**仅支持手动标定模式**；CLI 入口没有眼在手外的子命令，只能从交互菜单 `[3]` 进入。

## 2. 标定过程

1. **准备**：
   - 标定板固定在机械臂末端
   - 相机固定在外部（不移动）
   - 确认标定板到末端偏移（默认 +x 8mm）

2. **采集数据**：
   - 进入重力补偿模式
   - 拖动机械臂到不同位姿
   - 看到标定板在视野中时按 `s` 保存
   - 建议采集 30-50 个样本
   - 按 `q` 结束采集

3. **自动计算**：
   程序会自动：
   - 保存原始数据
   - 显示数据诊断
   - 尝试 5 种标定算法
   - 选择重投影误差最小的结果
   - 保存标定结果和可视化图

## 3. 查看结果

标定完成后，在终端会看到：

```
========== 数据诊断 ==========
样本数量: 51
末端位置范围 (base坐标系) [米]:
  X: [-0.081, 0.079]
  Y: [-0.070, 0.081]
  Z: [0.294, 0.395]

[正确方法] 使用 marker->base, cam->marker
  Tsai        : 位置=[0.6521, -0.2864, 0.5697]  误差= 38.3mm
  Park        : 位置=[0.6529, -0.2846, 0.5655]  误差= 35.9mm ✓
  Horaud      : 位置=[0.6529, -0.2847, 0.5655]  误差= 35.9mm ✓
  Daniilidis  : 位置=[0.6528, -0.2887, 0.5713]  误差= 36.5mm
  Andreff     : 位置=[0.2886, -0.1283, 0.5013]  误差=400.2mm

选择最佳方法: Park (重投影误差: 35.9mm)

========== [标定结果] Eye-to-Hand (camera-to-base) ==========
平移 (x,y,z) [米]: [0.652937, -0.284605, 0.565498]
旋转矩阵:
[[-0.10516823 -0.87203693  0.47842985]
 [ 0.26624996 -0.48809254 -0.83130536]
 [ 0.95821178 -0.03204259  0.28431913]]
四元数 [x,y,z,w]: [0.72901, 0.44473, -0.29149, -0.43104]
```

## 4. 结果文件

在 `results/calib_YYYYMMDD_HHMMSS/extrinsic_hand_out_eye/` 目录下：

- `res_YYYYMMDD_HHMMSS.yaml` - 标定结果（可用于应用）
- `raw_data_YYYYMMDD_HHMMSS.npz` - 原始数据（供分析）
- `raw_data_YYYYMMDD_HHMMSS.txt` - 可读数据（供查看）
- `visualization_YYYYMMDD_HHMMSS.png` - 坐标系可视化

## 质量检查

### 重投影误差

- **优秀**: < 20mm
- **良好**: 20-40mm ✓（当前结果）
- **一般**: 40-80mm
- **需改进**: > 80mm

### 与实际测量对比

用卷尺粗略测量相机到机械臂 base 的距离，应该接近标定结果（误差 < 10cm）。

## 高级功能

### 分析标定质量

```bash
uv run python -m airbot_calib.calibration.analyze_hand_out_eye \
    results/calib_XXX/extrinsic_hand_out_eye/raw_data_XXX.npz \
    --tx 0.652937 --ty -0.284605 --tz 0.565498 \
    --qx 0.729010 --qy 0.444725 --qz -0.291493 --qw -0.431041
```

会显示：
- 详细的重投影误差统计
- 标定质量评估
- 改进建议

### 配置标定参数

编辑 `config/calib_config.yaml`:

```yaml
extrinsic:
  hand_out_eye:
    marker_length: 0.078           # ArUco 标定板边长 (米)
    marker_dict: "DICT_6X6_250"
    marker_id: 0
    board_to_end_mm: [8, 0, 0]     # 标定板中心相对末端坐标系的偏移 (mm)
    init_joint_pose: [-0.50, 0.087, 0.3, -1.524, -0.036, 1.5413]
    dist_recommended_min: 0.2       # 推荐拍摄距离下限 (米)
    dist_recommended_max: 0.5       # 推荐拍摄距离上限 (米)
```

## 常见问题

### Q: 重投影误差很大怎么办？

A: 检查以下几点：
1. 标定板到末端的偏移量是否正确
2. 相机内参是否准确标定
3. 采集的样本数量是否足够（建议 > 30）
4. 样本位姿是否分布广泛

### Q: 不同算法结果差异很大？

A: 正常现象。程序会自动选择重投影误差最小的。如果所有算法误差都很大（> 100mm），说明数据质量有问题。

### Q: 如何提高标定精度？

A:
1. 增加样本数量（50-100 个）
2. 增大机械臂运动范围
3. 精确测量标定板偏移
4. 重新标定相机内参
5. 多次标定取平均

### Q: 标定结果如何应用？

A: 标定得到 `T_base_cam` 后，将相机检测到的物体位姿转换到机械臂坐标系：

```python
import numpy as np

# 从 YAML 加载 T_base_cam
T_base_cam = np.array([...])  # 4x4 矩阵

# 相机检测到物体
T_cam_object = detect_object_in_camera()  # 4x4 矩阵

# 转换到 base 坐标系
T_base_object = T_base_cam @ T_cam_object

# 提取位置和姿态
position = T_base_object[:3, 3]
rotation = T_base_object[:3, :3]

# 机械臂移动到该位置
robot.move_to(position, rotation)
```

## 预期结果

使用修复后的代码，您应该能得到：

| 指标 | 预期值 |
|------|--------|
| 重投影误差 | < 40mm |
| 与实际测量误差 | < 10cm |
| 最佳算法 | Park 或 Horaud |
| 样本数量 | 30-100 个 |

## 获取帮助

如果遇到问题：

1. 查看 [`02-hand-out-eye-operation.md`](02-hand-out-eye-operation.md) - 详细操作步骤
2. 查看 [`03-hand-out-eye-check.md`](03-hand-out-eye-check.md) - 结果检查清单
3. 查看 [`../CALIBRATION_FIX_SUMMARY.md`](../CALIBRATION_FIX_SUMMARY.md) - 坐标系修复原理
4. 检查保存的 `raw_data_XXX.txt` - 原始数据
5. 使用 `analyze_hand_out_eye.py` - 分析工具

---

**完成标定前，请以结果检查清单为准。**
