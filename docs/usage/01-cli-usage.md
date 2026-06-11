# Airbot Calib CLI 使用指南

## 快速开始

### 安装

```bash
cd /path/to/airbot_calib

# 运行环境
uv sync --no-dev --inexact

# 开发环境（包含 pre-commit / build）
uv sync --inexact
```

> `--inexact` 用于保留手动安装到 `.venv` 的 Airbot 私有机械臂 SDK。

### 启动CLI

```bash
# 交互式模式（推荐）
uv run airbot-calib

# 或直接运行
uv run python -m airbot_calib.cli

# 或使用快速启动脚本（会先执行 uv sync --no-dev --inexact）
./quick_start.sh
```

## 功能概述

### 产品选择

启动 CLI 后**第一步**先选机械臂产品（airbot_play / airbot_p7）。
该选择在整个会话内粘性，主菜单 `[6]` 可随时切换；切换会清当前会话目录避免不同 DOF 数据混入。
选择产品后会提示输入机械臂 SDK 服务 `host/IP` 与 `port`，默认值来自
`config/calib_config.yaml`；直接按 Enter 使用默认值。若地址前缀为
`192.168.25.xxx`，`host/IP` 可只输入最后三位，例如 `203`。随后 CLI 会立即测试机械臂连接。

```
请选择机械臂产品:
  [1] airbot_play (6 DOF) (默认)
  [2] airbot_p7 (7 DOF)
请选择 (1-2, 默认 1):
```

> 子命令模式可显式指定 `--product {airbot_play, airbot_p7}`；缺省时回退到 `config/calib_config.yaml` 的 `arm.product`。

### 主菜单

```
╔════════════════════════════════════════════════════════════╗
║         Airbot 相机标定工具                                  ║
║                   v0.1.0.dev1                              ║
╚════════════════════════════════════════════════════════════╝

📁 当前会话: calib_20260121_143052

╔════════════════════════════════════════════════════════════╗
║  当前产品: airbot_play (6 DOF)                              ║
╠════════════════════════════════════════════════════════════╣
║  [1] 相机内参标定                                          ║
║  [2] 相机外参标定（眼在手上）                              ║
║  [3] 相机外参标定（眼在手外）                              ║
║  [4] 抓取测试                                              ║
║  [5] 生成标定报告                                          ║
║  [6] 切换机械臂产品                                        ║
║  [0] 退出                                                  ║
╚════════════════════════════════════════════════════════════╝
```

## 功能详解

### 1. 相机内参标定

**功能**：标定相机的内参矩阵和畸变系数

**准备工作**：
- 打印棋盘格标定板（默认：8×11 内角点，20mm 格子）
- 确保 RealSense 相机已连接

**操作流程**：
1. 选择菜单 `[1]`，按向导依次选择：相机来源（USB / RealSense）、分辨率（480p / 720p）、**相机安装场景**、采集方式（视场景而定）
2. **相机安装场景**（均为**内参**流程，仅影响保存子目录，避免与外参「眼在手上/眼在手外」混淆）：
   - **臂载相机**：相机装在机械臂上；可选手动采集或自动轨迹采集
   - **环境相机**：相机固定于环境中；仅支持手动采集（重力补偿 + 按 `s` 保存）
3. 程序打开相机实时视频流（自动模式由机械臂带相机运动，手动模式可拖动臂或移动标定板）
4. 移动标定板到不同位置和角度（或变换机械臂位姿）
5. 当角点检测成功（显示绿色）时，按 `s` 键保存图像（自动模式在检测到棋盘格时自动保存）
6. 采集足够图像后（建议 ≥50 张），按 `q` 键结束采集（自动模式跑完轨迹即结束）
7. 程序自动计算内参并保存结果

**输出文件**：
```
results/calib_YYYYMMDD_HHMMSS/
  └── intrinsic_hand/
      ├── calib_hand_*.png           # 采集的图像
      ├── calib_hand_*_corners.npz   # 角点缓存
      ├── camera_params.txt          # 内参结果
      └── error_analysis.png         # 误差分析图
```

**按键说明**：
- `s` - 保存当前帧（仅当角点检测成功时有效）
- `q` - 结束采集

### 2. 相机外参标定（眼在手上）

**功能**：标定相机相对于机械臂末端的位姿关系

**准备工作**：
- 完成相机内参标定
- 打印 ArUco 标定板（6x6，ID=0，边长以配置 `marker_length` 为准）
- 确保机械臂已连接且工作空间无障碍物
- 将 ArUco 板固定在相机视野范围内
- 如果跳过本次内参标定、直接做手眼标定，可在向导中输入已有
  `camera_params.txt`，例如
  `results/calib_20260520_213211/intrinsic_hand/camera_params.txt`；直接按 Enter
  则不加载内参文件，改从相机获取默认/出厂内参

**操作流程**：
1. 选择菜单 `[2]`
2. 确认安全提示
3. 程序自动控制机械臂进行 17 点采样
4. 每个点采集 60 帧图像取平均
5. 自动计算外参并保存结果

**输出文件**：
```
results/calib_YYYYMMDD_HHMMSS/
  └── extrinsic_hand_in_eye/
      ├── res_YYYYMMDD_HHMMSS.yaml        # 外参结果（YAML格式）
      └── visualization_YYYYMMDD_HHMMSS.png  # 坐标系可视化
```

### 3. 相机外参标定（眼在手外）

**功能**：标定相机相对于机械臂 base 的位姿（camera-to-base）；标定板安装在机械臂末端，相机固定。

**准备工作**：
- 完成相机内参标定
- ArUco 标定板安装在机械臂末端（尺寸与眼在手上一致，默认 `marker_length=0.078 m`）
- 配置 `config/calib_config.yaml` 中 `extrinsic.hand_out_eye`：
  - `marker_length`：标定板边长（米）
  - `board_to_end_mm`：标定板中心相对末端的偏移，默认 `[8, 0, 0]`
  - `init_joint_pose`：初始关节角（**必填**，否则 CLI 会直接拒绝）
  - `dist_recommended_min` / `dist_recommended_max`：推荐拍摄距离（米）

**模式**：仅支持**手动标定**。流程：
1. 移动到 `init_joint_pose`，进入重力补偿
2. 拖动机械臂，左上角实时显示 ArUco 在相机坐标系下的 `X/Y/Z` 与总距离；绿色=在推荐距离内，红色=超出或未检测到
3. 按 `s` 保存当前位姿与视觉样本，按 `q` 结束
4. 样本数 ≥ 5 自动触发求解；依次尝试 Tsai/Park/Horaud/Andreff/Daniilidis，选择**重投影误差最小**的结果

**输出文件**：
```
results/calib_YYYYMMDD_HHMMSS/
  └── extrinsic_hand_out_eye/
      ├── res_YYYYMMDD_HHMMSS.yaml            # 外参（camera-to-base）YAML
      ├── raw_data_YYYYMMDD_HHMMSS.npz/.txt    # 原始采样数据 + 可读文本
      ├── diagnose_YYYYMMDD_HHMMSS.txt         # 数据诊断（位姿分布范围）
      └── visualization_YYYYMMDD_HHMMSS.png    # base 与 camera 三维关系图
```

> 详细操作与结果检查：参见 [`02-hand-out-eye-operation.md`](02-hand-out-eye-operation.md) 与 [`03-hand-out-eye-check.md`](03-hand-out-eye-check.md)。

### 4. 抓取测试

**功能**：使用眼在手上外参结果，将相机识别到的 ArUco 方块坐标转换到机械臂 base 坐标，并执行一次抓取测试。

**准备工作**：
- 已完成相机内参与眼在手上外参标定
- 准备眼在手上外参结果 YAML，例如
  `results/calib_20260521_110311/extrinsic_hand_in_eye/res_20260521_110455.yaml`
- 默认抓取目标为 `6x6_250` ArUco Marker，`id=0`，黑色边长 `0.04m`（40mm）
- 确保夹爪、工作空间和放置位置安全

**操作流程**：
1. 选择菜单 `[4]`
2. 输入外参结果 YAML 路径；直接 Enter 可使用最近一次眼在手上外参结果
3. 按向导确认或修改 ArUco 字典、Marker ID、Marker 边长
4. 预览窗口会逐个高亮编号 `0-4` 的引导框；将目标方块放入当前高亮区域
5. 当前编号稳定识别后，终端提示确认；确认后立即自动抓取，再进入下一个编号
6. 完成后打印成功次数与成功率

### 5. 生成标定报告

**功能**：汇总标定结果，生成报告

**操作流程**：
1. 选择菜单 `[5]`
2. 选择要查看的会话
3. 程序扫描并显示所有标定结果

## 命令行模式

除了交互式模式，还支持命令行直接调用：

```bash
# 相机内参标定（--camera-type：hand=臂载相机，out_of_hand=环境相机，仅影响输出子目录）
uv run airbot-calib intrinsic --camera-type hand

# 相机外参标定（眼在手上）
uv run airbot-calib extrinsic

# 指定机械臂产品（airbot_play / airbot_p7）
uv run airbot-calib intrinsic --product airbot_p7 --camera-type hand
uv run airbot-calib extrinsic --product airbot_play

# 生成报告
uv run airbot-calib report

# 查看帮助
uv run airbot-calib --help

# 查看版本
uv run airbot-calib --version
```

> `--product` 默认从 `config/calib_config.yaml` 的 `arm.product` 读取，缺失时回退到 `airbot_play`。
>
> **注意**：眼在手外标定和抓取测试目前**仅支持从交互菜单进入**（选择 `[3]` / `[4]`），没有对应的子命令。

## 配置文件

配置文件位于 `config/calib_config.yaml`，可以自定义：

```yaml
# 机械臂产品 / 连接配置
arm:
  product: airbot_play      # 默认产品；CLI --product 优先级更高
  airbot_play:
    host: localhost
    port: 50051
  airbot_p7:
    host: localhost
    port: 50051

# 内参标定配置
intrinsic:
  pattern_size: [8, 11]     # 棋盘格内角点数量
  square_size: 0.020        # 格子大小（米）
  board_type: "chessboard"  # 标定板类型
  min_images: 50            # 最少图像数量
  init_joint_pose:          # 6 维 / 7 维分别配置，按所选产品挑选
    airbot_play: [-0.107, -0.311, 1.172, -1.374, 1.592, 1.540]
    airbot_p7:   [-0.107, -0.311, 1.172, -1.374, 1.592, 1.540, 0.0]

# 外参标定配置
extrinsic:
  marker_length: 0.096      # ArUco marker 边长（米）
  hand_in_eye:
    sample_counts: 17       # 采样点数量
    angle_span: 20          # 旋转角度范围（度）
    trans_span: 0.1         # 平移范围（米）
    sample_frames: 60       # 每点采样帧数
    init_joint_pose:
      airbot_play: [0, -0.8, 0.954, -1.57, 1.339, 1.544]
      airbot_p7:   [0, -0.8, 0.954, -1.57, 1.339, 1.544, 0.0]
```

> `init_joint_pose` 也兼容旧的 list 形式，但长度必须等于当前产品的 DOF（airbot_play=6, airbot_p7=7），否则 CLI 会拒绝启动并提示你修改。

## 会话管理

每次启动 CLI 会自动创建新的会话目录：

```
results/
  ├── calib_20260121_101520/  # 会话1
  │   ├── intrinsic_hand/
  │   └── extrinsic_hand_in_eye/
  ├── calib_20260121_143052/  # 会话2
  │   └── intrinsic_hand/
  └── ...
```

**优点**：
- 每次标定数据独立保存
- 便于对比不同次标定的结果
- 不会覆盖历史数据

## 故障排查

### 相机无法打开
```
解决方法：
1. 检查 RealSense 相机是否连接
2. 运行 realsense-viewer 测试相机
3. 检查 pyrealsense2 是否正确安装
```

### 角点检测失败
```
解决方法：
1. 确保标定板平整、清晰
2. 调整光照条件
3. 确保标定板完全在视野内
4. 检查配置文件中的 pattern_size 是否正确
```

### 机械臂连接失败
```
解决方法：
1. 检查机械臂电源和网络连接
2. 确认 arm_sdk（机械臂 SDK）已正确安装并运行
3. 检查 gRPC 端口（默认 50051）是否可用
```

## 开发与测试

```bash
# 运行集成测试
uv run python test_cli_integration.py

# 编译检查
uv run python -m py_compile $(find src/airbot_calib -name "*.py")

# 同步开发环境
uv sync --inexact

# 本地构建 wheel（CI 仍使用现有 python -m build 流程）
uv run python -m build
```

## 示例工作流

### 完整标定流程

```bash
# 1. 启动CLI
uv run airbot-calib

# 2. 相机内参标定
选择 [1]
# - 采集 50+ 张图像
# - 等待计算完成

# 3. 相机外参标定
选择 [2]
# - 确认安全
# - 等待自动采样完成

# 4. 抓取测试
选择 [4]
# - 输入眼在手上外参结果 YAML
# - 确认 6x6_250 / id=0 / 0.04m 等抓取参数
# - 按 0 -> 4 逐点引导、确认、自动抓取并统计成功率

# 5. 查看报告
选择 [5]

# 6. 退出
选择 [0]
```

结果保存在 `results/calib_YYYYMMDD_HHMMSS/` 目录。

## 技术支持

如有问题，请查看：
- 主 README: [`../../README.md`](../../README.md)
- 文档索引: [`../README.md`](../README.md)
- 配置文件: [`../../config/calib_config.yaml`](../../config/calib_config.yaml)
