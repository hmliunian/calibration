# 眼在手外标定：详细操作文档

> 场景：相机固定在外部不动，ArUco 标定板安装在机械臂末端。目标：标定 **camera-to-base** 变换 `T_base_cam`。

本文档面向**第一次上手**或需要**回顾标准步骤**的操作者。快速精简版见 [`00-get-started.md`](00-get-started.md)；结果检查与验收标准见 [`03-hand-out-eye-check.md`](03-hand-out-eye-check.md)。

---

## 1. 前置条件

### 1.1 硬件

| 项 | 要求 |
|----|------|
| 机械臂 | airbot_play，SDK 端口默认 `localhost:50051` |
| 相机 | Intel RealSense（720p，1280×720 @ 30fps） |
| ArUco 标定板 | 字典 `DICT_6X6_250`，ID=0，边长与 config 中 `marker_length` 一致（默认 **78mm**） |
| 标定板安装 | **刚性固定**在机械臂末端（拧紧或粘牢），去掉夹爪。记录标定板中心相对末端坐标系的偏移，填入 `board_to_end_mm` |

### 1.2 软件

```bash
uv sync --no-dev --inexact

# 按实际机械臂产品安装 Airbot 提供的私有 SDK wheel
# airbot_play
uv pip install /path/to/arm_sdk-*.whl

# airbot_p7
uv pip install /path/to/arm_p7_sdk-*.whl
```

确保以下服务正常：
- RealSense：`realsense-viewer` 能看到画面
- arm_sdk：机械臂控制器已启动且监听 `50051` 端口

### 1.3 前置标定

**必须先完成相机内参标定**（菜单 `[1]`，`--camera-type out_of_hand`）。内参由 `RealsenseCamera` 自动加载：
- 若检测到 yaml 配置，从配置加载
- 否则从 RealSense pipeline 直接获取 720p 默认内参

眼在手外使用的是**外部固定相机的内参**，不要和手上相机的内参混用。

---

## 2. 配置文件

编辑 `config/calib_config.yaml` 的 `extrinsic.hand_out_eye`：

```yaml
extrinsic:
  hand_out_eye:
    marker_length: 0.078              # ArUco 标定板边长（米），必须与实测一致
    marker_dict: "DICT_6X6_250"
    marker_id: 0
    board_to_end_mm: [8, 0, 0]        # 标定板中心相对末端坐标系的偏移（毫米）
    init_joint_pose: [-0.50, 0.087, 0.3, -1.524, -0.036, 1.5413]  # 必填
    dist_recommended_min: 0.2         # 推荐拍摄距离下限（米）
    dist_recommended_max: 0.5         # 推荐拍摄距离上限（米）
```

**注意**：
- `init_joint_pose` **必填**。CLI `step3` 在缺失时会直接拒绝开始（`cli.py:370-372`）。
- `board_to_end_mm` 的精度直接决定标定精度上限：用卡尺/量规测量到 **1mm** 以内。
- `marker_length` 必须与实际打印的标定板一致，**包含白边**按 ArUco 标定板定义边长。

### 2.1 ChArUco 整板模式（推荐）

如果末端装的是 **ChArUco 板**（棋盘格 + 格内 ArUco marker），用整块板解算位姿比单个
小 marker 稳得多、准得多。把 `board_type` 设为 `charuco` 并填写板的几何参数：

```yaml
extrinsic:
  hand_out_eye:
    board_type: "charuco"            # charuco=整板检测；aruco=单 marker（旧行为，默认）
    charuco_squares_x: 12            # 列方向格子数 (squaresX)；标注 "9x12" 的板实测为 (12, 9)
    charuco_squares_y: 9             # 行方向格子数 (squaresY)
    charuco_square_length: 0.015     # 棋盘格边长（米）= 15mm
    marker_length: 0.01125           # 格内 ArUco 边长（米）= 11.25mm
    marker_dict: "DICT_5X5_250"      # 必须与板生成时的字典完全一致
    board_to_end_mm:                 # 末端 → 板【中心】偏移（mm）
      airbot_play: [8, 0, 0]
      airbot_p7:   [19.53, 0, 0]
    init_joint_pose: { ... }         # 必填，同上
```

**ChArUco 模式要点**：
- **字典必须完全匹配**：`marker_dict` 的位数与数量（`DICT_5X5_50/_100/_250/_1000`）要和生成/打印这块板时用的字典一致，否则识别不到 marker。
- **`squares_x`/`squares_y` 对应板的列/行格子数，且顺序就是 OpenCV 的 `(squaresX, squaresY)`**，**不一定等于板上标注的 "AxB"**。本仓库随附的 "CharuCo-200 / 9x12" 板，实测必须填 `squares_x=12, squares_y=9`（用实拍图验证可识别 88/88 角点、重投影 ~1px）。若识别到 marker 但 `charuco_corners=0`，基本就是这两个值反了，**互换即可**。
- **位姿参考点是「板中心」**：`board_to_end_mm` 填末端到**板几何中心**的偏移，而不是某个角点或某个 marker 中心。
- `marker_id` 在 charuco 模式下**被忽略**（整板用到全部 marker）。
- 采样窗口左上角的 `X/Y/Z` 与距离表示**板中心**到相机的位置；ArUco 单 marker 模式（`board_type: aruco` 或缺省）行为不变。

---

## 3. 标准操作流程

### 3.1 启动

```bash
uv run airbot-calib
```

主菜单选择 **`[3] 相机外参标定（眼在手外）`**。

### 3.2 程序引导的步骤

1. **配置打印**：CLI 会打印 `marker_length`、`board_to_end_mm`、推荐距离，请核对
2. **初始化**：机械臂移动到 `init_joint_pose`，进入**重力补偿**模式
3. **可视化窗口**：弹出 `Hand-Out-Eye Manual - s: save, q: quit` 窗口

### 3.3 采样

画面左上角会实时显示 ArUco 在相机坐标系下的 `X/Y/Z` 与总距离：

| 颜色 | 含义 | 动作 |
|------|------|------|
| 🟢 绿色 | 距离在 `[dist_recommended_min, dist_recommended_max]` 内 | 可以按 `s` 保存 |
| 🔴 红色（文字 "OUT OF RANGE" 或 "ArUco not detected"） | 超出推荐距离 / 未识别到 | 调整位置后再采 |

**采样策略**（参考 `calib_hand_out_eye.py:170-255`）：

1. **数量**：不少于 **30 个**，推荐 **50 个**左右
2. **位姿多样性**：
   - 每次只动一个轴方向，积累后覆盖 6 个自由度
   - **绕 X/Y/Z 各转 ±15°~±30°**（让 Hand-Eye 方程的旋转部分良态）
   - 沿 base 坐标系 **X/Y 各平移 ±5~10 cm**、Z 稍微升降 2~5 cm
3. **距离分布**：均匀分布在 `0.2-0.5m` 内，不要全部贴在一个距离
4. **朝向**：标定板不要长时间正对相机（z 轴方向奇异），适度倾斜让多个轴都起作用
5. **静止后采**：拖动到目标位姿后，**松手等 0.5s 左右再按 `s`**，避免抖动

按 `q` 结束采集。**样本数 < 5** 会直接放弃计算。

### 3.4 自动求解

样本达到阈值后，程序自动：

1. 从 `T_base_end @ T_end_board` 算出 `T_base_marker`（末端到 base）
2. 对 `base→marker` 求逆得到 `marker→base`（这是 OpenCV eye-to-hand 需要的方向）
3. 依次尝试 **5 种算法**：`TSAI / PARK / HORAUD / ANDREFF / DANIILIDIS`
4. 对每个算法计算**重投影误差**（`T_base_cam @ T_cam_marker vs T_base_marker`）
5. 选择误差**最小**的算法作为最终结果
6. 保存结果与中间数据（见下）

---

## 4. 输出文件

所有产物在 `results/calib_YYYYMMDD_HHMMSS/extrinsic_hand_out_eye/` 下：

| 文件 | 内容 |
|------|------|
| `res_YYYYMMDD_HHMMSS.yaml` | 最终标定结果，`camera_config.yaml` 风格，含相机内参 + camera-to-base 外参 |
| `raw_data_YYYYMMDD_HHMMSS.npz` | 原始采样（`R_base_end`, `t_base_end`, `R_cam_marker`, `t_cam_marker`, `R_base_marker`, `t_base_marker`, `board_to_end_mm`, `marker_length`） |
| `raw_data_YYYYMMDD_HHMMSS.txt` | 同上，人类可读 |
| `diagnose_YYYYMMDD_HHMMSS.txt` | 位姿分布诊断（range/相邻位移） |
| `visualization_YYYYMMDD_HHMMSS.png` | base 与 camera 坐标系的三维关系图 |

---

## 5. 异常与排障

### 5.1 启动前

| 现象 | 原因与处理 |
|------|------------|
| `✗ 需要配置 init_joint_pose` | 在 `extrinsic.hand_out_eye` 中补上 6 个关节角（弧度） |
| `连接失败` | 检查 arm_sdk 服务是否启动，端口 `50051` 是否占用 |
| 相机黑屏 / 画面卡死 | `realsense-viewer` 测试相机；检查 USB 3.0 线与供电 |

### 5.2 采样时

| 现象 | 处理 |
|------|------|
| 持续显示 "ArUco not detected" / "ChArUco board not detected" | 检查标定板朝向、光照；确认 `marker_length` 与实物一致、ArUco 字典配置正确；ChArUco 模式还需确认 `marker_dict` 与板一致、必要时互换 `charuco_squares_x/y` |
| 距离始终红色 | 调节相机或机械臂位置，把工作空间调到 `0.2-0.5m` 范围 |
| 按 `s` 无反应 | 终端会打印"未检测到 ArUco，无法保存"；调整后再试 |
| 机械臂不能拖动 | 确认进入重力补偿成功；再次尝试 `step3` 前先手动退出重力补偿 |

### 5.3 求解失败

| 现象 | 处理 |
|------|------|
| `所有手眼标定方法均失败` | 样本位姿太接近共面 / 共线。重新采集，**增大角度范围**与**分散度** |
| 所有算法重投影误差 > 100mm | 数据质量问题。优先检查：`board_to_end_mm` 测量、`marker_length`、相机内参是否过期 |
| 仅 `Andreff` 异常大 | 正常现象（它对数据质量敏感），程序会自动选其他方法 |

---

## 6. 结果使用

在应用代码中加载 `res_*.yaml` 的 `camera.extrinsics` 为 `T_base_cam`（4×4），将相机检测到的目标位姿 `T_cam_obj` 转换到 base：

```python
T_base_obj = T_base_cam @ T_cam_obj
```

完整验收流程与应用前检查见 [`03-hand-out-eye-check.md`](03-hand-out-eye-check.md)。
