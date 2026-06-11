# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目简介

`airbot_calib` 是 **airbot_play (6 DOF) / airbot_p7 (7 DOF) 机械臂 + RealSense 相机**的标定 CLI 工具。一个 Python 包、一套交互菜单，支持三类标定与一个抓取测试：

1. **相机内参**（棋盘格）— 菜单 `[1]` / 子命令 `airbot-calib intrinsic`
2. **眼在手上**外参（相机装末端，标定板静止）— 菜单 `[2]` / 子命令 `airbot-calib extrinsic`，机械臂按球形轨迹自动采样
3. **眼在手外**外参（标定板装末端，相机固定）— **仅菜单 `[3]`，没有对应子命令**，手动标定模式（重力补偿 + 按 `s` 保存）
4. **抓取测试** — 菜单 `[4]`，输入眼在手上外参结果 YAML 后用 ArUco 方块测试抓取，默认 `6x6_250` / `id=0` / `0.04m`，按 0-4 逐点引导、确认、自动抓取并统计成功率

启动 CLI 时先选机械臂产品（airbot_play / airbot_p7），选择在整个会话粘性，主菜单 `[6]` 可切换；子命令通过 `--product` 显式指定。运行时由 `arm_factory.create_arm_client(product)` 路由到 `ArmSDKClient`（一代）或 `ArmP7SDKClient`（二代）。

主入口：`src/airbot_calib/cli/app.py:main()`（通过 `cli/__init__.py` 暴露为 `airbot_calib.cli.main`），对外命令 `airbot-calib`（见 `pyproject.toml`）。

## 常用命令

```bash
# 同步运行环境
uv sync --no-dev --inexact

# 同步开发环境（包含 pre-commit / build）
uv sync --inexact

# 运行：交互菜单
uv run airbot-calib
# 或: uv run python -m airbot_calib.cli

# 子命令（仅内参、眼在手上、报告；眼在手外和抓取测试只能走菜单）
# --product 可选：airbot_play / airbot_p7，默认从 YAML arm.product 读取
uv run airbot-calib intrinsic --camera-type {hand|out_of_hand} [--product airbot_p7]
uv run airbot-calib extrinsic [--product airbot_p7]
uv run airbot-calib report

# 代码风格 / pre-commit（CI 会跑）
uv run pre-commit run --all-files

# 本地打包（CI 仍使用现有 python -m build 流程）
uv run python -m build
```

`tests/` 目录当前为空；`pyproject.toml` 虽配了 `[tool.pytest.ini_options]` 指向 `tests`，目前没有自动化测试可跑。CI（`.gitlab-ci.yml`）只做 pre-commit 风格检查与 wheel 构建。

## 运行时外部依赖（非项目锁定依赖）

- **RealSense 相机** 物理连接，`realsense-viewer` 可见
- **机械臂 SDK**（专有，不随 `pyproject.toml` / `uv.lock` 的公共依赖安装），按产品分别提供：
  - `arm_sdk` — airbot_play (6 DOF)，封装在 `ArmSDKClient`（`src/airbot_calib/arm/sdk_client/airbot_play.py`）
  - `arm_p7_sdk` — airbot_p7 (7 DOF)，封装在 `ArmP7SDKClient`（`src/airbot_calib/arm/sdk_client/airbot_p7.py`），接口与 `ArmSDKClient` 同名同字段
- 上层始终通过 `from airbot_calib.arm import create_arm_client` 拿客户端，不直接 import 二者；连接默认 `localhost:50051`，可在 YAML `arm.<product>.host/port` 覆盖
- 仅安装实际使用的那一个 SDK 即可；缺失的另一个会在选中时由对应客户端的 `ImportError` 守卫报错，不影响其他功能

## 架构要点

### 模块职责

```
src/airbot_calib/
├── default_calib_config.yaml      # 包内默认 YAML（package-data）
├── arm/                            # 机械臂抽象 + 两种 SDK 实现
│   ├── __init__.py                 # facade：create_arm_client / set_current_product / 常量
│   ├── arm_factory.py              # 工厂 + ArmClient Protocol + PRODUCT_DOF / PRODUCT_LABELS
│   ├── arm_context.py              # 进程内单例：当前会话选中的机械臂产品
│   └── sdk_client/                 # 按产品分文件的 SDK 客户端实现
│       ├── airbot_play.py          # 一代臂 (6 DOF)：ArmSDKClient（基于 arm_sdk）
│       └── airbot_p7.py            # 二代臂 (7 DOF)：ArmP7SDKClient（基于 arm_p7_sdk，接口对齐）
├── calibration/                    # 标定算法
│   ├── calib_cam_intrisics.py      # 棋盘格内参标定（cv2.calibrateCamera）
│   ├── calib_hand_in_eye.py        # 眼在手上：HighPrecisionCalibrator（球形 17 点自动采样 + Daniilidis/Tsai）
│   ├── calib_hand_out_eye.py       # 眼在手外：HandOutEyeCalibrator（仅手动模式，5 种 Hand-Eye 比较选最优）
│   └── analyze_hand_out_eye.py     # 眼在手外结果分析（重投影误差逐样本统计）
├── capture/
│   └── capture_images.py           # 内参图像采集：auto（球形轨迹）与 manual（重力补偿）
├── cli/                            # CLI 子包（拆自原 cli.py）
│   ├── __init__.py                 # 重导出 main，pyproject.scripts 仍命中 airbot_calib.cli:main
│   ├── __main__.py                 # uv run python -m airbot_calib.cli 入口
│   ├── app.py                      # main() + argparse + interactive_mode()
│   ├── steps.py                    # step1/2/3/4/5 编排
│   ├── prompts.py                  # 内参 / 眼在手上 / 抓取测试工作流问卷
│   ├── menu.py                     # 横幅 / 主菜单 / 产品选择 / 会话确认
│   └── config.py                   # YAML 加载 + per-product 字段解析（_resolve_*）
├── detect/
│   ├── airbot_camera.py            # RealsenseCamera：优先读 config/camera_config.yaml，否则从 pipeline 取 720p 默认内参
│   └── aruco.py                    # AirbotAruco：亚像素优化的 ArUco 检测
├── grasp/
│   └── block_grasp_demo.py         # ArUco 方块抓取测试，可被菜单 [4] 直接调用
└── utils/resource_path.py          # 会话目录：每次 CLI 启动创建 results/calib_YYYYMMDD_HHMMSS/
```

### 会话目录模型

- `resource_path._current_session_dir` 是**进程内**的全局变量；一次 CLI 运行所有步骤共享同一个 `results/calib_*/` 子树
- 不同步骤写入各自子目录：`intrinsic_hand/`、`intrinsic_out_of_hand/`、`extrinsic_hand_in_eye/`、`extrinsic_hand_out_eye/`
- 菜单 `[5]`（报告）会扫描会话子目录并罗列产物，但**真正的报告生成尚未实现**

### 眼在手外的关键陷阱（已修复，勿回退）

OpenCV `cv2.calibrateHandEye` 的 eye-to-hand 模式要求第一个输入是 **gripper→base**（此处 marker→base），但代码从机械臂 FK 算出的是 **base→marker**。必须**对 base→marker 求逆**再传入（`calib_hand_out_eye.py:282-283`）。

历史修复记录见 `docs/CALIBRATION_FIX_SUMMARY.md`；改这块时务必保留"求逆"的逻辑，否则重投影误差会飙升到 ~500mm 级别。

### 配置集中在 `config/calib_config.yaml`

- `intrinsic.init_joint_pose` 必填（采集所需）
- `extrinsic.hand_in_eye.init_joint_pose` 与 `extrinsic.hand_out_eye.init_joint_pose` 必填（缺失会被 CLI 拒绝）
- `extrinsic.hand_out_eye.board_to_end_mm`：标定板中心相对末端的偏移（mm），**精度决定标定精度上限**，默认 `[8, 0, 0]`
- `marker_length` 默认是 **0.078m**（非 0.096m——README/文档不同地方有历史遗留的 0.096 值，以 YAML 为准）

## 分支状态

- `main`：当前 HEAD 已经 fast-forward 合并了 `feature/sdk520`（包含眼在手外实现 + sdk_client）
- 其他活跃分支：`feature/umi`（UMI 相关）、`feature/zed`（ZED 相机）—— 未合并到 main，功能完全独立

## 文档入口

| 文档 | 作用 |
|------|------|
| `README.md` | 项目总入口 |
| `docs/README.md` | 文档总索引 |
| `docs/usage/00-get-started.md` | 快速入门 |
| `docs/usage/01-cli-usage.md` | CLI 的全部功能与子命令 |
| `docs/usage/02-hand-out-eye-operation.md` | 眼在手外详细操作（准备、采样策略、排障） |
| `docs/usage/03-hand-out-eye-check.md` | 眼在手外结果检查/验收清单 |
| `docs/usage/04-airbot-p7-sdk.md` | Airbot P7 SDK 使用手册 |
| `docs/CALIBRATION_FIX_SUMMARY.md` | 眼在手外坐标系求逆修复的原理记录 |

## 提示

- 修 `cli.py` 的菜单或子命令时，注意同步更新 `docs/usage/01-cli-usage.md` 与 `README.md` 里的菜单 ASCII 图
- 修 CLI 时按职责改对应文件：菜单展示 `cli/menu.py`、问卷 `cli/prompts.py`、step 编排 `cli/steps.py`、argparse `cli/app.py`、配置解析 `cli/config.py`；同步更新 `docs/usage/01-cli-usage.md` 与 `README.md` 的菜单 ASCII 图
- 标定模块取机械臂客户端**只走** `from airbot_calib.arm import create_arm_client`（facade，等价于 `airbot_calib.arm.arm_factory.create_arm_client`）；不要直接 `from airbot_calib.arm.sdk_client.airbot_play import ArmSDKClient` 或 `airbot_p7`
- `init_joint_pose` 在 YAML 里支持 per-product dict（airbot_play / airbot_p7）也兼容旧 list；解析统一走 `cli.config._resolve_init_joint_pose`，长度按 `airbot_calib.arm.PRODUCT_DOF` 校验
- 改 `board_to_end_mm` 的单位/符号前，去 `calibration/calib_hand_out_eye.py` 的 `build_T_end_board` 函数看一眼——默认是毫米并按 1000 转米
- 所有标定算法都建在 OpenCV `cv2.calibrateHandEye` 之上；如需新增算法在 `calibration/calib_hand_out_eye.py` 的 `methods` 列表里加一行
