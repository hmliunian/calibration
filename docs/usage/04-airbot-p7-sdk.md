# 二代臂Arm SDK 使用手册
## 版本修订记录
| 版本 | 日期 | 修改记录 | 编写人 | 备注 |
| ---- | ---- | ---- | ---- | ---- |
| V1.0 | 2026.4.2 | 初版 | @VitaminT | ● First version |
| V1.1 | 2026.4.15 | 重构SDK接口 | @VitaminT | ● 解耦七轴和六轴臂的SDK，现在七轴和六轴臂的SDK彻底独立<br>● 重构SDK结构和部分接口，以及所有数据模型 |

## Python Wheel 包下载链接
| 软件包描述 | 下载地址 | 备注 | 更新时间 |
| ---- | ---- | ---- | ---- |
| 二代臂Arm SDK decrypted first version | [https://git.qiuzhi.tech/airbot-thin/application/sdk_client/-/jobs/140309/artifacts/browse/dist/x86_64/](https://git.qiuzhi.tech/airbot-thin/application/sdk_client/-/jobs/140309/artifacts/browse/dist/x86_64/) | 二代臂Arm SDK v0.9.0 | 2026-04-03 |
| 二代臂Arm SDK BUG-FIX | [https://git.qiuzhi.tech/airbot-thin/application/sdk_client/-/jobs/142445](https://git.qiuzhi.tech/airbot-thin/application/sdk_client/-/jobs/142445) | 修复混合规划轨迹规划例程和接口 | 2026-04-23 |

---

## 1 二代臂 Arm SDK概述
### 1.1 与一代臂SDK的区别
二代臂 SDK 是在一代臂 SDK（AIRBOT Arm SDK 5.2.X）的基础上进行的系统性重构与优化版本。相比于简单的功能扩展，本次升级重点在于对整体软件架构进行了重新设计，使其能够支持二代臂的控制链路，并提供统一、稳定的对外接口。

在底层实现上，一代臂与二代臂在通信协议（gRPC Proto）、控制接口语义以及后端服务架构上存在明显差异。二代臂 SDK 通过引入后端抽象层（Backend），对不同类型机械臂的协议与控制路径进行了彻底解耦。

在使用层面，SDK 提供统一的 `AirbotClient` 入口：
```python
from arm_p7_sdk import AirbotClient

client = AirbotClient(host="127.0.0.1", port=50051)
```
> 注：二代臂SDK不再兼容一代臂的控制链路。二代臂的SDK与一代臂SDK在命名空间层面已进行区分。

### 1.2 生命周期和控制权机制
SDK 的统一入口是`AirbotClient`，SDK依然采用了一代的基于**控制权-租约**概念的管理模式，通过 `acquire_control()` / `release_control()` 管理独占控制权。多客户端并发时，必须明确控制权归属。

```python
from arm_p7_sdk import AirbotClient
from arm_p7_sdk.models import Controller

# 推荐使用上下文管理器
with AirbotClient(host="127.0.0.1", port=50051) as client:
    ok = client.acquire_control()
    if not ok:
        raise RuntimeError("获取控制权失败")
    ok = client.switch_controller(Controller.direct_control)
    if not ok:
        raise RuntimeError("切换控制模式失败")
    client.release_control()
```

`acquire_control()` 参数说明：
- `lease_ms`：一次租约有效时长，单位毫秒
- `renew_period_s`：SDK 自动续租周期，单位秒

### 1.3 核心枚举与数据模型
#### 1.3.1 Controller
高层控制模式枚举

| 枚举值 | 值 | 含义 | 典型用途 |
| ---- | ---- | ---- | ---- |
| Controller.idle | 0 | 空闲模式 | 停止主动控制、回到空闲态 |
| Controller.direct_control | 1 | 直接控制模式 | 位置式控制、直接关节/笛卡尔下发 |
| Controller.servo_control | 2 | 伺服模式 | 连续高频跟踪、实时流式控制 |
| Controller.planning_control | 3 | 规划模式 | 单段规划、路径规划、路点规划 |
| Controller.mit_control | 4 | 力/阻抗/MIT 风格模式 | 低层力控、扭矩与增益控制 |

#### 1.3.2 EEFControlMode
末端独立控制模式

| 枚举值 | 值 | 含义 |
| ---- | ---- | ---- |
| EEFControlMode.idle | 0 | 末端空闲 |
| EEFControlMode.mit | 1 | 末端 MIT / 力控 |
| EEFControlMode.csp | 2 | 末端位置控制 |

#### 1.3.3 CartesianPose
| 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| position | tuple[float, float, float] | 末端位置 (x, y, z) |
| orientation | tuple[float, float, float, float] | 四元数姿态 (qx, qy, qz, qw) |

#### 1.3.4 ArmJointState
| 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| angles | tuple[float, ...] | 当前关节角，单位通常为弧度 |
| velocities | tuple[float, ...] | 当前关节速度 |
| efforts | tuple[float, ...] | 当前关节 effort-like 反馈 |

#### 1.3.5 ArmMotorState
| 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| motor_temperatures | tuple[float, ...] | 电机温度 |
| mos_temperatures | tuple[float, ...] | MOS 温度 |
| error_ids | tuple[int, ...] | 电机错误码 |

#### 1.3.6 ServiceState
| 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| service_state | bool | 服务是否在线 |
| fsm_state | str | 当前 FSM 状态 |
| controller_state | str | 当前底层控制器状态 |
| valid | bool | 该快照是否有效 |

#### 1.3.7 ImuState
| 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| angular_velocity | bool | 传感器角速度 |
| linear_acceleration | str | 传感器末端线性加速度 |

---

## 2 AirbotClient 接口说明
### 2.1 连接与控制权
| 接口 | 返回值 | 说明 |
| ---- | ---- | ---- |
| close() | None | 关闭客户端 |
| acquire_control(lease_ms=15000, renew_period_s=5.0) | bool | 获取独占控制权 |
| release_control() | None | 释放控制权 |
| get_client_id | str | 当前客户端唯一 ID |

### 2.2 模式切换与系统状态
| 接口 | 返回值 | 说明 |
| ---- | ---- | ---- |
| switch_controller(controller, timeout_ms=1000) | bool | 切换高层控制模式 |
| enter_gravity_compensation_mode(timeout_ms=1000) | bool | 进入重力补偿 |
| get_service_state() | ServiceState \| None | 获取服务状态 |
| get_firmware_info() | ArmFirmwareInfo \| None | 获取固件 / 硬件信息 |
| set_arm_speed(arm_speed) | bool | 设置客户端侧关节速度上限 |
| set_arm_emergency_stop(mode) | bool | 设置或清除急停 |

### 2.3 状态读取
| 接口 | 返回值 | 说明 |
| ---- | ---- | ---- |
| get_arm_joint_state() | ArmJointState \| None | 读取机械臂关节状态 |
| get_arm_motor_state() | ArmMotorState \| None | 读取机械臂电机状态 |
| get_end_pose() | CartesianPose \| None | 读取当前末端位姿 |
| get_eef_joint_state() | EEFJointState \| None | 读取末端关节状态 |
| get_eef_motor_state() | EEFMotorState \| None | 读取末端电机状态 |
| get_eef_mode() | dict[str, object] \| None | 查询末端当前独立模式 |
| get_imu_state() | ImuState \| None | 查询IMU传感器反馈的机械臂数据 |

### 2.4 运动控制
#### 前置注意事项
1. 先切模式，再发运动
2. 同一个接口在不同模式下，底层行为不同
3. `timeout_ms` 不等于运动总时长
4. `blocking=True` 会改变接口返回时机
5. 一代和二代臂对部分参数支持程度不同

| 接口 | 返回值 | 说明 |
| ---- | ---- | ---- |
| move_joint(pos, options, timeout_ms=1000) | bool | 关节空间运动 |
| move_end_pose(pos, options, timeout_ms=1000) | bool | 笛卡尔位姿运动 |
| move_end_pose_linear(start, target, options, timeout_ms=1000) | bool | 笛卡尔直线运动 |
| move_end_pose_circle(start, path, target, options, timeout_ms=3000) | bool | 笛卡尔圆弧运动 |
| move_joint_waypoints(waypoints, options, timeout_ms=1000) | bool | 多关节路点运动 |
| move_end_pose_waypoints(waypoints, options, timeout_ms=1000) | bool | 多笛卡尔路点运动 |

#### 2.4.1 模式与接口对应关系
| 场景 | 推荐模式 | 推荐接口 |
| ---- | ---- | ---- |
| 直接发关节目标 | direct_control | move_joint(...) |
| 直接发末端位姿 | direct_control | move_end_pose(...) |
| 高频跟踪 | servo_control | move_joint(...) / move_end_pose(...) |
| 单段规划 | planning_control | move_joint(...) / move_end_pose(...) |
| 路点规划 | planning_control | move_joint_waypoints(...) / move_end_pose_waypoints(...) |
| 力控 / 阻抗 | mit_control | move_joint(...) / move_end_pose(...) / move_eef(...) |

#### 2.4.2 move_joint(...)
```python
move_joint(
    pos: list[float], # 目标关节位置，长度应与 arm DOF 一致
    options: JointMoveOptions, # 统一关节运动参数
    timeout_ms: int = 1000, # 请求等待超时
) -> bool
```
返回 `True` 并不总表示**机械臂已经完成运动**，通常代表：命令已被接受、已触发执行、阻塞模式下等待动作完成。

##### 2.4.2.1 direct_control
- 适用：单点目标位姿、低频位置控制、无需完整规划路径
- 底层：直接关节位置闭环控制，响应快、即发即达
- 特点：依赖用户控制目标更新节奏

##### 2.4.2.2 servo_control
- 适用：高频连续跟踪、视觉伺服、遥操作、小步实时修正
- 底层：建立专属伺服会话，持续刷新期望状态
- 特点：适合连续小增量更新，不适合大步点到点

##### 2.4.2.3 planning_control
- 适用：标准点到点运动、速度/加速度约束、碰撞检测、OMPL规划
- 流程：规划轨迹→首点对齐→轨迹执行→回归待机
- 特点：运动平滑、支持完整运动约束，阻塞模式可等待执行完毕

##### 2.4.2.4 mit_control
- 适用：力矩阻抗控制、底层动力学研究、算法调试
- 入参：目标位置/速度/KP/KD/前馈扭矩
- 风险：参数不合理易引发抖动、冲击，非专业场景慎用

#### 2.4.3 move_end_pose(...)
```python
move_end_pose(
    pos: CartesianPose, # 目标末端位姿
    options: CartesianMoveOptions, # 统一笛卡尔运动参数
    timeout_ms: int = 1000, # 请求等待超时
) -> bool
```
笛卡尔空间位姿控制，内部自动完成逆解，逻辑与 `move_joint` 一致。

##### 2.4.3.1 direct_control
- 最新目标覆盖旧目标，适合持续刷新目标场景
- 高频调用会打断未完成运动

##### 2.4.3.2 servo_control
- 适合小幅度姿态微调、连续视觉跟踪
- 要求位姿输入连续平滑，禁止大跳变

##### 2.4.3.3 planning_control
- 支持PTP/直线/避障规划，严格路径约束
- 逆解无解、碰撞、超出工作空间会规划失败

#### 2.4.5 move_end_pose_linear(...)
```python
move_end_pose_linear(
    start: CartesianPose, # 起点位姿
    target: CartesianPose, # 终点位姿
    options: CartesianMoveOptions, # 直线运动参数
    timeout_ms: int = 1000, # 请求等待超时
) -> bool
```
- 用途：插拔、贴合、工件对接等刚性直线路径任务
- 限制：**必须在 planning_control 模式下使用**
- 补充：起始位姿偏差过大时，会自动对齐起点

#### 2.4.6 move_end_pose_circle(...)
```python
move_end_pose_circle(
    start: CartesianPose, # 圆弧起点
    path: CartesianPose, # 圆弧中间参考点/圆心
    target: CartesianPose, # 圆弧终点
    options: CartesianMoveOptions, # 圆弧规划参数
    timeout_ms: int = 3000, # 请求等待超时
) -> bool
```
- 关键参数：`options.circ_is_center`
  - `True`：path 为圆心
  - `False`：path 为圆弧途经点
- 限制：**必须在 planning_control 模式下使用**

#### 2.4.7 move_joint_waypoints(...)
多段关节路点批量规划，支持段间融合、速度分段配置、碰撞检测。

#### 2.4.8 move_end_pose_waypoints(...)
笛卡尔多路点连续运动，支持轨迹融合；密集路点、姿态突变易导致规划失败，复杂环境建议开启碰撞检测。

### 2.5 末端控制执行器与错误处理
| 接口 | 返回值 | 说明 |
| ---- | ---- | ---- |
| switch_eef_control_mode(target_mode, timeout_ms=1000) | bool | 切换末端独立模式 |
| move_eef(...) | bool | 末端执行器控制 |
| clear_eef_motor_err() | bool | 清除末端电机错误 |
| clear_arm_motor_err() | bool | 清除机械臂电机错误 |
| return_zero() | bool | 回零位 |

#### 2.5.1 move_eef(...)
```python
move_eef(
    pos: float, # 末端目标位置
    options: EEFMoveOptions, # 末端控制参数
    timeout_ms: int = 1000, # 请求等待超时
) -> bool
```
- 一代臂：末端与机械臂动作强耦合，联动下发
- 二代臂：末端完全独立控模，需先切换 `EEFControlMode` 再控制

---

## 3 控制参数详解
### 3.1 JointMoveOptions
| 字段 | 类型 | 默认值 | 说明 |
| ---- | ---- | ---- | ---- |
| eff | list[float] | [8.0] * 7 | 电流/力阈值参数 |
| torque | list[float] | [3.5] * 7 | MIT / 力控模式下的扭矩命令 |
| kp | list[float] | [0.1] * 7 | 比例增益 |
| kd | list[float] | [0.1] * 7 | 微分增益 |
| motion_type | Literal[...] | "ptp" | 规划方法类型 |
| use_collision | bool | False | 是否开启碰撞检测 |
| velocity_scaling_factor | float | 0.4 | 速度缩放比例 |
| acceleration_scaling_factor | float | 0.3 | 加速度缩放比例 |
| sampling_time | float | 0.01 | 轨迹采样时间 |
| allow_planning_time | float | 0.5 | 允许规划时间 |
| circ_is_center | bool | False | 圆弧参数是否为圆心 |
| max_retry_attempts | int | 1 | 规划最大重试次数 |
| ompl_planner_type | Literal[...] | "rrt_connect" | OMPL 规划器类型 |
| blocking | bool | False | 是否阻塞等待执行完成 |

### 3.2 CartesianMoveOptions
与 `JointMoveOptions` 字段大体一致，面向笛卡尔位姿控制，包含：运动约束、OMPL规划、碰撞检测、阻塞等待等通用参数。

**使用建议**
- 纯点到点位姿：`move_end_pose`
- 严格直线路径：`move_end_pose_linear`
- 圆弧轨迹：`move_end_pose_circle`
- 高频视觉跟踪：`servo_control + move_end_pose`

### 3.3 EEFMoveOptions
| 字段 | 类型 | 默认值 | 说明 |
| ---- | ---- | ---- | ---- |
| eff | float | 8.0 | CSP 末端阈值/effort |
| torque | float | 3.5 | MIT 风格扭矩 |
| kp | float | 0.1 | 比例增益 |
| kd | float | 0.1 | 微分增益 |
| blocking | bool | False | 是否阻塞等待 |

- CSP模式：依赖 `pos + vel + eff`
- MIT模式：依赖 `pos + vel + torque + kp + kd`

### 3.4 JointWaypointsMoveOptions
支持多路点分段配置、轨迹融合、速度/加速度独立缩放、单段规划超时与重试策略，适合复杂连续动作编排。

---

## 4 代码示例
### 4.1 读取状态并做一次关节点到点运动
```python
from arm_p7_sdk import AirbotClient
from arm_p7_sdk.models import Controller, JointMoveOptions

with AirbotClient(host="127.0.0.1", port=50051) as client:
    if not client.acquire_control():
        raise RuntimeError("获取控制权失败")

    print(client.get_service_state())
    print(client.get_arm_joint_state())

    if not client.switch_controller(Controller.direct_control):
        raise RuntimeError("切换到 direct_control 失败")

    ok = client.move_joint(
        pos=[0.0, -0.3, 0.5, 0.0, 0.2, 0.0, 0.0],
        options=JointMoveOptions(
            eff=[8.0] * 7,
            blocking=True,
        ),
        timeout_ms=5000,
    )
    print("move_joint:", ok)
```

### 4.2 做一次笛卡尔线性运动
```python
from arm_p7_sdk import AirbotClient
from arm_p7_sdk.models import Controller, CartesianMoveOptions, CartesianPose

start = CartesianPose(
    position=(0.35, 0.00, 0.25),
    orientation=(0.0, 0.0, 0.0, 1.0),
)

target = CartesianPose(
    position=(0.40, 0.00, 0.25),
    orientation=(0.0, 0.0, 0.0, 1.0),
)

with AirbotClient(host="127.0.0.1", port=50051) as client:
    client.acquire_control()
    client.switch_controller(Controller.planning_control)

    ok = client.move_end_pose_linear(
        start=start,
        target=target,
        options=CartesianMoveOptions(
            use_collision=True,
            velocity_scaling_factor=0.2,
            acceleration_scaling_factor=0.2,
            blocking=True,
        ),
        timeout_ms=10000,
    )
    print("linear:", ok)
```

### 4.3 多关节策略混合规划
```python
from arm_p7_sdk import AirbotClient
from arm_p7_sdk.models import (
    Controller,
    CartesianWaypointsMoveOptions,
    CartesianPose,
)

waypoints = [
    CartesianPose(
        position=(0.1830, 0.2648, 0.3302),
        orientation=(0, 0, 0, 1),
    ),
    CartesianPose(
        position=(0.2161, 0.2082, 0.3302),
        orientation=(0, 0, 0, 1),
    ),
    CartesianPose(
        position=(0.1830, 0.1494, 0.3302),
        orientation=(0, 0, 0, 1),
    ),
]

opts = CartesianWaypointsMoveOptions(
    motion_type="ptp",
    enable_blend=True,
    min_blend_radius=0.01,
    velocity_scaling_factor=0.3,
    acceleration_scaling_factor=0.2,
    allow_planning_time=5.0,
    blocking=True,
    segments=[
        CartesianWaypointsMoveOptions(
            motion_type="ptp",
            enable_blend=True,
            min_blend_radius=0.01,
            velocity_scaling_factor=0.01,
            acceleration_scaling_factor=0.25,
            allow_planning_time=3.0,
            blocking=False,
        ),
        CartesianWaypointsMoveOptions(
            motion_type="lin",
            enable_blend=True,
            min_blend_radius=0.005,
            velocity_scaling_factor=0.05,
            acceleration_scaling_factor=0.10,
            allow_planning_time=5.0,
            blocking=False,
        ),
    ],
)

with AirbotClient(host="172.25.9.227", port=50071) as client:
    if not client.acquire_control():
        raise RuntimeError("获取控制权失败")

    if not client.switch_controller(Controller.planning_control):
        raise RuntimeError("切换到 planning_control 失败")

    ok = client.move_end_pose_waypoints(
        waypoints=waypoints,
        options=opts,
        timeout_ms=15000,
    )
    print("waypoints:", ok)
```

### 4.4 末端独立模式切换与控制
```python
from arm_p7_sdk import AirbotClient
from arm_p7_sdk.models import EEFControlMode, EEFMoveOptions

with AirbotClient(host="127.0.0.1", port=50051) as client:
    client.acquire_control()

    print(client.get_eef_mode())

    ok = client.switch_eef_control_mode(EEFControlMode.csp, timeout_ms=1000)
    print("switch eef mode:", ok)

    ok = client.move_eef(
        pos=0.20,
        options=EEFMoveOptions(
            eff=8.0,
            blocking=True,
        ),
        timeout_ms=3000,
    )
    print("move_eef:", ok)
```

---

我可以帮你：
1. 统一文档标题层级、优化目录锚点；
2. 修正原文少量笔误、统一格式；
需要我优化排版并加上**可跳转目录**吗？
