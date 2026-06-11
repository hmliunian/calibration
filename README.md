# airbot_calib

## 功能
- 支持 realsense / USB 相机内参标定（使用棋盘格）
- 支持 airbot_play (6 DOF) 与 airbot_p7 (7 DOF) 两种机械臂相机外参标定（眼在手上）
- 支持 airbot_play (6 DOF) 与 airbot_p7 (7 DOF) 两种机械臂相机外参标定（眼在手外）
- 支持基于眼在手上外参结果的 ArUco 方块抓取测试
- 启动 CLI 时先选择产品；同一会话内可在主菜单切换产品


## 快速开始

### 安装

```bash
cd /path/to/airbot_calib

# 运行环境：按 uv.lock 创建/同步 .venv
uv sync --no-dev --inexact

# 开发环境：额外安装 pre-commit / build 等开发工具
uv sync --inexact
```

> 项目依赖由 `pyproject.toml` 和 `uv.lock` 管理；wheel 打包 CI 会在 `python -m build`
> 前按当前开发版本基线后的提交距离递增 `.devN` 后缀。
> `--inexact` 用于保留手动安装到 `.venv` 的 Airbot 私有 SDK。
>
> 需额外安装 Airbot 提供的机械臂 SDK 到 uv 创建的 `.venv`：
> - airbot_play 用 `arm_sdk`
> - airbot_p7 用 `arm_p7_sdk`
>
> 仅安装实际要使用的那一个即可（缺失的另一个会在选中时报错，不影响其他功能）。例如：
>
> ```bash
> # airbot_play
> uv pip install /path/to/arm_sdk-*.whl
>
> # airbot_p7
> uv pip install /path/to/arm_p7_sdk-*.whl
> ```

### 使用命令行工具

```bash
# 启动交互式菜单（推荐）
uv run airbot-calib
# 等价
uv run python -m airbot_calib.cli

# 或使用快速启动脚本（会先执行 uv sync --no-dev --inexact）
./quick_start.sh
```


### 交互式菜单

启动后先选机械臂产品（airbot_play / airbot_p7）。选择产品后会提示输入机械臂 SDK
服务 `host/IP` 与 `port`，默认值来自 `config/calib_config.yaml`，直接按 Enter 使用默认值；
若地址前缀为 `192.168.25.xxx`，`host/IP` 可只输入最后三位，例如 `203`；
随后程序会立即测试机械臂连接，成功后进入主菜单：

```
请选择机械臂产品:
  [1] airbot_play (6 DOF) (默认)
  [2] airbot_p7 (7 DOF)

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

> 同一会话内通过 `[6]` 可切换产品，切换会清当前会话目录避免不同 DOF 数据混入。
> 子命令模式可通过 `--product {airbot_play, airbot_p7}` 显式指定。


相机内参标定流程：
- 菜单 `[1]` 向导中可选 **臂载相机** / **环境相机**（仅区分保存目录 `intrinsic_hand` / `intrinsic_out_of_hand`，均为内参；与外参菜单用语不同）
- 使用内角点 `8 x 11` 的棋盘格，格子大小为 `20mm`
- 将标定板放在一个固定位置（例如桌面），固定相机姿态，移动标定板位置拍摄图像
- 推荐采集不少于 **50** 张图像
- 机械臂进入重力补偿拖动模式
- 实时显示 OpenCV 视频流与角点检测结果（绿色=可用，红色=不可用）
- 只有当人眼确认检测效果良好时，才按 `s` 键保存当前图像
- 采集完成后进行内参计算，输出相机内参报告

相机外参标定（眼在手上）
- 按程序指引进行自动化标定（机械臂按球形轨迹运动，自动采样）
- 若跳过本次内参标定、直接开始手眼标定，可在向导中输入已有内参文件路径，例如
  `results/calib_20260520_213211/intrinsic_hand/camera_params.txt`；直接按 Enter
  则跳过内参文件并从相机获取默认/出厂内参

相机外参标定（眼在手外）
- 标定板固定在机械臂末端，去掉夹爪；相机固定在外部不动
- 仅支持 **手动标定模式**：进入重力补偿，拖动机械臂，看到标定板清晰且在推荐距离内时按 `s` 保存，按 `q` 结束
- 标定过程中，界面左上角会实时显示 ArUco 在相机坐标系下的 `X/Y/Z` 以及总距离，并根据配置中的推荐距离范围（默认 `0.2-0.5m`）用不同颜色提示是否在合适范围内：
  - 绿色：距离处于推荐范围内
  - 红色：超出推荐范围或未检测到 ArUco
- 标定完成后会自动：
  - 保存原始采样数据（`.npz` + 文本版 `.txt`）
  - 输出数据诊断信息（同时保存为 `diagnose_*.txt`）
  - 尝试多种 Hand-Eye 算法并选择重投影误差最小的结果
  - 生成可视化图像与 `camera_config` 风格的外参 YAML 文件

抓取测试
- 菜单 `[4]` 会提示输入眼在手上外参结果 YAML，例如
  `results/calib_20260521_110311/extrinsic_hand_in_eye/res_20260521_110455.yaml`
- 默认抓取目标为 `6x6_250` ArUco Marker，`id=0`，黑色边长 `0.04m`（40mm）
- 支持在向导中选择字典、输入 Marker ID 与边长；预览窗口会逐个高亮 0-4 引导框，每个位置稳定识别后在终端确认并自动抓取，最后统计成功率


## 结果目录

每次启动 CLI 会创建新的会话目录，所有产物独立保存、互不覆盖：

```
results/
└── calib_YYYYMMDD_HHMMSS/        # 当前会话
    ├── intrinsic_hand/            # 内参（臂载相机）
    │   ├── camera_params.txt
    │   └── error_analysis.png
    ├── intrinsic_out_of_hand/     # 内参（环境相机）
    │   ├── camera_params.txt
    │   └── error_analysis.png
    ├── extrinsic_hand_in_eye/     # 眼在手上
    │   ├── res_YYYYMMDD_HHMMSS.yaml
    │   └── visualization_YYYYMMDD_HHMMSS.png
    └── extrinsic_hand_out_eye/    # 眼在手外
        ├── res_YYYYMMDD_HHMMSS.yaml
        ├── raw_data_YYYYMMDD_HHMMSS.{npz,txt}
        ├── diagnose_YYYYMMDD_HHMMSS.txt
        └── visualization_YYYYMMDD_HHMMSS.png
```


## 文档索引

| 文档 | 用途 |
|------|------|
| [`docs/README.md`](docs/README.md) | 文档总索引 |
| [`docs/usage/00-get-started.md`](docs/usage/00-get-started.md) | 快速入门 |
| [`docs/usage/01-cli-usage.md`](docs/usage/01-cli-usage.md) | CLI 全部功能与子命令说明 |
| [`docs/usage/02-hand-out-eye-operation.md`](docs/usage/02-hand-out-eye-operation.md) | 眼在手外：详细**操作**步骤 |
| [`docs/usage/03-hand-out-eye-check.md`](docs/usage/03-hand-out-eye-check.md) | 眼在手外：结果**检查与验证** |
| [`docs/usage/04-airbot-p7-sdk.md`](docs/usage/04-airbot-p7-sdk.md) | Airbot P7 SDK 使用手册 |
| [`docs/CALIBRATION_FIX_SUMMARY.md`](docs/CALIBRATION_FIX_SUMMARY.md) | 眼在手外坐标系修复记录（原理） |


## 配置

所有标定参数集中在 [`config/calib_config.yaml`](config/calib_config.yaml)：

- `arm.*`：默认机械臂产品 (`product`)，每个产品的 `host` / `port`
- `intrinsic.*`：棋盘格、最少图像数、自动/手动采集的初始关节与轨迹参数
- `extrinsic.hand_in_eye.*`：marker 边长、球形轨迹角度/平移、每点采样帧数、初始关节角
- `extrinsic.hand_out_eye.*`：marker 边长、`board_to_end_mm`（标定板相对末端的偏移）、推荐拍摄距离、初始关节角

`init_joint_pose` 支持两种写法：

- 推荐 per-product dict（airbot_play 6 维 / airbot_p7 7 维分开配置）：

    ```yaml
    init_joint_pose:
      airbot_play: [0, -0.8, 0.954, -1.57, 1.339, 1.544]
      airbot_p7:   [0, -0.8, 0.954, -1.57, 1.339, 1.544, 0.0]
    ```

- 兼容旧的 list 形式：`init_joint_pose: [...]`，但长度必须与当前选中产品的 DOF 一致，否则启动时会拒绝。


