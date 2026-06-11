"""
该模块封装二代臂 arm_p7_sdk 的 AirbotClient，提供与 sdk_client.ArmSDKClient
对齐的统一机械臂控制接口。

二代臂 SDK 与一代臂 SDK 的关键区别：
- 命名空间：``arm_p7_sdk`` 与 ``arm_p7_sdk.models``
- 七轴（DOF=7）；options 拆分为 ``JointMoveOptions`` / ``CartesianMoveOptions``
  / ``EEFMoveOptions`` 三类，不再共用 ``ArmControlOptions``
- 末端独立模式：``move_eef`` 前需先 ``switch_eef_control_mode(EEFControlMode.csp)``
- 不再提供 ``set_eef_speed``
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from arm_p7_sdk import AirbotClient
    from arm_p7_sdk.models import ArmMotorState

logger = logging.getLogger(__name__)

try:
    from arm_p7_sdk import AirbotClient
    from arm_p7_sdk.models import (
        CartesianMoveOptions,
        CartesianPose,
        Controller,
        EEFControlMode,
        EEFMoveOptions,
        JointMoveOptions,
    )

    ARM_P7_SDK_AVAILABLE = True
except ImportError:
    logger.warning("arm_p7_sdk 未安装，二代臂真机模式不可用")
    ARM_P7_SDK_AVAILABLE = False
    # 占位符：仅用于类型注解延迟求值时不爆炸
    Controller = None  # type: ignore[assignment]
    EEFControlMode = None  # type: ignore[assignment]
    JointMoveOptions = None  # type: ignore[assignment]
    CartesianMoveOptions = None  # type: ignore[assignment]
    EEFMoveOptions = None  # type: ignore[assignment]
    CartesianPose = None  # type: ignore[assignment]


# ===== 与 sdk_client 保持同名同字段，方便上层模块共用 ===== #


@dataclass
class SDKJointState:
    """关节状态数据类（统一接口）"""

    positions: list[float]
    velocities: list[float]
    efforts: list[float]
    motor_temperatures: list[float]
    mos_temperatures: list[float]
    error_ids: list[int]
    is_valid: bool = True


@dataclass
class SDKEEFState:
    """末端执行器状态数据类（统一接口）"""

    position: float
    velocity: float
    effort: float
    motor_temperature: float
    mos_temperature: float
    error_id: int
    is_valid: bool = True


class ArmP7SDKClient:
    """二代臂 arm_p7_sdk 客户端封装

    接口形态与 :class:`airbot_calib.sdk_client.ArmSDKClient` 对齐，
    内部适配 ``arm_p7_sdk`` 的新数据模型（``JointMoveOptions`` 等）与七轴 DOF。
    """

    ARM_DOF = 7
    _EEF_POSITION_M_TO_MM = 1000.0

    def __init__(self, host: str = "localhost", port: int = 50051) -> None:
        """初始化二代臂 SDK 客户端

        Args:
            host: SDK 服务地址
            port: SDK 服务端口，默认 50051
        """
        if not ARM_P7_SDK_AVAILABLE:
            raise ImportError("arm_p7_sdk 未安装，无法使用二代臂真机模式")

        self.host = host
        self.port = port
        self._client: AirbotClient | None = None
        self._connected = False
        self._has_control = False
        self._eef_mode: Any | None = None  # 缓存当前末端独立模式

        self.arm_dof = self.ARM_DOF
        self.default_eff = 8.0
        self.max_motor_speed = 0.25 * math.pi  # rad/s

    # ==================== 连接管理 ==================== #

    def connect(self, acquire_control: bool = True) -> bool:
        """连接到 SDK 服务并获取控制权

        Args:
            acquire_control: 是否获取控制权

        Returns:
            是否连接成功
        """
        try:
            self._client = AirbotClient(host=self.host, port=self.port)
            time.sleep(0.2)

            running = getattr(
                self._client,
                "is_service_running",
                getattr(self._client, "_is_service_running", True),
            )
            if callable(running):
                running = running()
            if not running:
                logger.error("二代臂 SDK 服务未运行")
                return False

            self._connected = True
            logger.info(f"成功连接到二代臂 SDK 服务 {self.host}:{self.port}")

            if acquire_control:
                if not self._client.acquire_control(lease_ms=15000, renew_period_s=5.0):
                    logger.error("获取控制权失败")
                    self._connected = False
                    return False
                self._has_control = True
                logger.info("成功获取控制权")

            # 默认进入 planning_control，与采集/标定流程一致；按文档要求校验返回
            if not self._client.switch_controller(Controller.planning_control, timeout_ms=2000):
                logger.error("切换 planning_control 失败")
                return False

            # 设置默认关节速度上限
            if not self._client.set_arm_speed([self.max_motor_speed] * self.arm_dof):
                logger.warning("set_arm_speed 失败（不致命，继续）")

            return True

        except Exception as e:
            logger.error(f"连接二代臂 SDK 服务失败: {e}")
            self._connected = False
            return False

    def disconnect(self) -> None:
        """断开连接并释放控制权"""
        if self._client is None:
            return

        try:
            if self._has_control:
                self._client.release_control()
                self._has_control = False
                logger.info("已释放控制权")

            self._client.close()
            logger.info("已断开二代臂 SDK 连接")
        except Exception as e:
            logger.warning(f"断开连接时出错: {e}")
        finally:
            self._client = None
            self._connected = False

    def is_connected(self) -> bool:
        """检查是否已连接"""
        return self._connected and self._client is not None

    # ==================== 诊断 ==================== #

    def _dump_failure_diagnostics(self, op: str, target: object | None = None) -> None:
        """运动接口返回 False 时，把 SDK 端可见状态尽量打印出来定位原因"""
        try:
            svc = self._client.get_service_state() if self._client else None
            logger.error(f"[{op}] 服务状态: {svc}")
        except Exception as e:
            logger.warning(f"[{op}] 读 service_state 失败: {e}")
        try:
            joint = self._client.get_arm_joint_state() if self._client else None
            if joint is not None:
                logger.error(f"[{op}] 当前关节角: {list(joint.angles)}")
        except Exception as e:
            logger.warning(f"[{op}] 读 joint_state 失败: {e}")
        try:
            motor = self._client.get_arm_motor_state() if self._client else None
            if motor is not None:
                logger.error(
                    f"[{op}] 电机错误码: {list(motor.error_ids)} | "
                    f"温度: {list(motor.motor_temperatures)}"
                )
        except Exception as e:
            logger.warning(f"[{op}] 读 motor_state 失败: {e}")
        if target is not None:
            logger.error(f"[{op}] 目标: {target}")

    # ==================== 关节控制 ==================== #

    def move_joint(
        self,
        positions: list[float],
        mode: str = "PTP",
        velocities: list[float] | None = None,
        efforts: list[float] | None = None,
        blocking: bool = False,
        velocity_scaling_factor: float = 0.08,
        acceleration_scaling_factor: float = 0.08,
    ) -> bool:
        """关节空间运动控制（统一使用 planning_control）

        Args:
            positions: 目标关节位置（弧度），长度需为 7
            mode: 规划方式 ``"PTP"`` / ``"RRT_CONNECT"``
            velocities: 兼容参数，二代臂 planning 下未使用
            efforts: 关节力阈值，长度需为 7
            blocking: 是否阻塞等待完成
            velocity_scaling_factor: P7 关节规划速度比例
            acceleration_scaling_factor: P7 关节规划加速度比例

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False

        if len(positions) != self.arm_dof:
            logger.error(f"关节目标长度 {len(positions)} 与 DOF {self.arm_dof} 不一致")
            return False

        try:
            eff = (
                list(efforts)
                if efforts and len(efforts) == self.arm_dof
                else [self.default_eff] * self.arm_dof
            )
            options = JointMoveOptions(
                eff=eff,
                motion_type="rrt_connect" if mode == "RRT_CONNECT" else "ptp",
                velocity_scaling_factor=max(0.01, min(1.0, float(velocity_scaling_factor))),
                acceleration_scaling_factor=max(0.01, min(1.0, float(acceleration_scaling_factor))),
                sampling_time=0.01,
                allow_planning_time=0.5,
                blocking=blocking,
            )
            # blocking=True 时 SDK 同步等待整段运动完成（planning + 执行）；2s 不够，拉到 30s
            ok = bool(
                self._client.move_joint(
                    list(positions), options, timeout_ms=30000 if blocking else 2000
                )
            )
            # arm_p7_sdk 在 blocking=True 时存在已知问题：服务端轨迹已执行完毕，
            # 客户端仍可能返回 False。这里在 blocking 调用后自行用关节角校验，
            # 若各关节均在容差内即视为运动成功，避免被 SDK bool 误导。
            if blocking and not ok and self._joints_reached_target(list(positions)):
                logger.warning("move_joint 返回 False 但关节已在目标容差内，按成功处理")
                self._wait_until_arm_idle(timeout_s=8.0)
                return True
            if not ok:
                self._dump_failure_diagnostics("move_joint", positions)
            if blocking and ok:
                self._wait_until_arm_idle(timeout_s=8.0)
            return ok
        except Exception as e:
            logger.error(f"关节控制失败: {e}")
            self._dump_failure_diagnostics("move_joint", positions)
            return False

    def _joints_reached_target(self, target: list[float], tolerance: float = 0.05) -> bool:
        """读取当前关节角与目标比较，所有关节在容差内则视为到位（rad）"""
        try:
            joint = self._client.get_arm_joint_state() if self._client else None
            if joint is None:
                return False
            angles = list(joint.angles)
            if len(angles) != len(target):
                return False
            return all(abs(a - t) <= tolerance for a, t in zip(angles, target))
        except Exception as e:
            logger.warning(f"读取关节角校验失败: {e}")
            return False

    def _wait_until_arm_idle(
        self,
        timeout_s: float = 8.0,
        velocity_tolerance: float = 0.01,
        stable_samples: int = 3,
    ) -> bool:
        """等待关节速度连续若干次低于阈值，用于避免轨迹尚未释放时切控制器。"""
        deadline = time.time() + timeout_s
        stable_count = 0
        while time.time() < deadline:
            try:
                joint = self._client.get_arm_joint_state() if self._client else None
                if joint is None:
                    time.sleep(0.1)
                    continue
                velocities = [abs(float(v)) for v in joint.velocities]
                if velocities and max(velocities) <= velocity_tolerance:
                    stable_count += 1
                    if stable_count >= stable_samples:
                        return True
                else:
                    stable_count = 0
            except Exception as e:
                logger.warning(f"等待机械臂静止时读取关节速度失败: {e}")
                time.sleep(0.1)
            time.sleep(0.1)
        logger.warning("等待机械臂静止超时，继续后续流程")
        return False

    def get_joint_state(self) -> SDKJointState | None:
        """读取关节状态"""
        if not self.is_connected():
            return None

        try:
            joint_state = self._client.get_arm_joint_state()
            if joint_state is None:
                return None

            motor_state = self._client.get_arm_motor_state()
            n = len(joint_state.angles)
            if motor_state is None:
                motor_temps = [0.0] * n
                mos_temps = [0.0] * n
                error_ids = [0] * n
            else:
                motor_temps = list(getattr(motor_state, "motor_temperatures", [0.0] * n))
                mos_temps = list(getattr(motor_state, "mos_temperatures", [0.0] * n))
                error_ids = list(getattr(motor_state, "error_ids", [0] * n))

            return SDKJointState(
                positions=list(joint_state.angles),
                velocities=list(joint_state.velocities),
                efforts=list(joint_state.efforts),
                motor_temperatures=motor_temps,
                mos_temperatures=mos_temps,
                error_ids=error_ids,
                is_valid=True,
            )
        except Exception as e:
            logger.error(f"获取关节状态失败: {e}")
            return None

    def get_motor_state(self) -> ArmMotorState | None:
        """读取机械臂电机状态原始对象"""
        if not self.is_connected():
            return None
        try:
            return self._client.get_arm_motor_state()
        except Exception as e:
            logger.error(f"获取电机状态失败: {e}")
            return None

    # ==================== 笛卡尔空间控制 ==================== #

    def move_end_pose(
        self,
        position: list[float],
        quaternion: list[float],
        mode: str = "PTP",
        blocking: bool = False,
    ) -> bool:
        """笛卡尔空间运动控制（planning_control）

        Args:
            position: ``[x, y, z]`` 米
            quaternion: ``[qx, qy, qz, qw]``
            mode: ``"PTP"`` / ``"RRT_CONNECT"``
            blocking: 是否阻塞
        """
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False

        try:
            pose = CartesianPose(position=tuple(position), orientation=tuple(quaternion))
            options = CartesianMoveOptions(
                eff=[self.default_eff] * self.arm_dof,
                motion_type="rrt_connect" if mode == "RRT_CONNECT" else "ptp",
                velocity_scaling_factor=0.2,
                acceleration_scaling_factor=0.3,
                sampling_time=0.01,
                allow_planning_time=0.5,
                blocking=blocking,
            )
            ok = bool(
                self._client.move_end_pose(pose, options, timeout_ms=30000 if blocking else 2000)
            )
            if blocking and not ok and self._end_pose_reached_target(position, quaternion):
                logger.warning("move_end_pose 返回 False 但末端已在目标容差内，按成功处理")
                self._wait_until_arm_idle(timeout_s=8.0)
                return True
            if blocking and ok:
                self._wait_until_arm_idle(timeout_s=8.0)
            if not ok:
                logger.error(f"[move_end_pose] 目标 position={position}, quaternion={quaternion}")
            return ok
        except Exception as e:
            logger.error(f"笛卡尔控制失败: {e}")
            return False

    def _end_pose_reached_target(
        self,
        position: list[float],
        quaternion: list[float],
        position_tolerance: float = 0.025,
        angle_tolerance: float = 0.12,
    ) -> bool:
        """读取末端位姿与目标比较；位置单位 m，角度单位 rad。"""
        current = self.get_end_pose()
        if current is None:
            return False
        cur_pos = current[0]
        cur_quat = current[1]
        pos_err = math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(cur_pos, position)))
        q1 = [float(v) for v in cur_quat]
        q2 = [float(v) for v in quaternion]
        dot = abs(sum(a * b for a, b in zip(q1, q2)))
        dot = max(-1.0, min(1.0, dot))
        angle_err = 2.0 * math.acos(dot)
        return pos_err <= position_tolerance and angle_err <= angle_tolerance

    def move_end_pose_linear(
        self,
        position: list[float],
        quaternion: list[float],
        blocking: bool = False,
    ) -> bool:
        """笛卡尔空间直线运动（planning_control）"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False

        try:
            current = self.get_end_pose()
            if current is None:
                logger.error("无法获取当前位姿")
                return False

            start_pose = CartesianPose(position=tuple(current[0]), orientation=tuple(current[1]))
            target_pose = CartesianPose(position=tuple(position), orientation=tuple(quaternion))
            options = CartesianMoveOptions(
                eff=[self.default_eff] * self.arm_dof,
                velocity_scaling_factor=0.2,
                acceleration_scaling_factor=0.2,
                blocking=blocking,
            )
            return bool(
                self._client.move_end_pose_linear(
                    start_pose,
                    target_pose,
                    options,
                    timeout_ms=30000 if blocking else 5000,
                )
            )
        except Exception as e:
            logger.error(f"直线运动失败: {e}")
            return False

    def get_end_pose(self) -> tuple[list[float], list[float]] | None:
        """读取当前末端位姿，返回 ``([x,y,z], [qx,qy,qz,qw])``"""
        if not self.is_connected():
            return None
        try:
            pose = self._client.get_end_pose()
            if pose is None:
                return None
            return (list(pose.position), list(pose.orientation))
        except Exception as e:
            logger.error(f"获取末端位姿失败: {e}")
            return None

    # ==================== 末端执行器控制 ==================== #

    def switch_eef_control_mode(self, target_mode: Any, timeout_ms: int = 1000) -> bool:
        """切换末端独立模式（二代臂特有：CSP / MIT / IDLE）"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            ok = bool(self._client.switch_eef_control_mode(target_mode, timeout_ms=timeout_ms))
            if ok:
                self._eef_mode = target_mode
            return ok
        except Exception as e:
            logger.error(f"切换末端独立模式失败: {e}")
            return False

    def move_eef(
        self,
        position: float,
        velocity: float = 1.0,
        effort: float = 5.0,
    ) -> bool:
        """末端执行器控制（CSP 模式）

        二代臂末端独立控模：先 ``switch_eef_control_mode(EEFControlMode.csp)``，
        然后通过 ``move_eef`` 下发位置目标。

        Args:
            position: 目标位置，单位米。P7 SDK 原生 ``move_eef`` 使用毫米，
                因此封装内会转换后再下发。
            velocity: 兼容参数，二代臂未使用
            effort: 力矩阈值。默认 5.0，对齐 umi_gripper_v3 固件限制。
        """
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False

        if self._eef_mode != EEFControlMode.csp:
            if not self.switch_eef_control_mode(EEFControlMode.csp, timeout_ms=1000):
                return False

        try:
            position_mm = float(position) * self._EEF_POSITION_M_TO_MM
            options = EEFMoveOptions(eff=[float(effort)], blocking=False)
            return bool(
                self._client.move_eef(
                    pos=[position_mm],
                    options=options,
                    timeout_ms=1000,
                )
            )
        except Exception as e:
            logger.error(f"末端执行器控制失败: {e}")
            self._eef_mode = None
            return False

    def get_eef_state(self) -> SDKEEFState | None:
        """读取末端执行器状态"""
        if not self.is_connected():
            return None

        try:
            joint_state = self._client.get_eef_joint_state()
            if joint_state is None:
                return None

            motor_state = self._client.get_eef_motor_state()
            if motor_state is None:
                motor_temp = 0.0
                mos_temp = 0.0
                error_id = 0
            else:
                motor_temp = float(motor_state.eef_motor_temp)
                mos_temp = float(motor_state.eef_mos_temp)
                error_id = int(motor_state.eef_error_id)

            return SDKEEFState(
                position=joint_state.eef_pos,
                velocity=joint_state.eef_vel,
                effort=joint_state.eef_eff,
                motor_temperature=motor_temp,
                mos_temperature=mos_temp,
                error_id=error_id,
                is_valid=True,
            )
        except Exception as e:
            logger.error(f"获取末端状态失败: {e}")
            return None

    # ==================== 拖动示教 ==================== #

    def enter_gravity_compensation(self) -> bool:
        """进入重力补偿模式（拖动示教）"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        deadline = time.time() + 10.0
        last_error: Exception | None = None
        attempt = 0
        while time.time() < deadline:
            attempt += 1
            self._wait_until_arm_idle(timeout_s=2.0)
            try:
                ok = bool(self._client.enter_gravity_compensation_mode(timeout_ms=2000))
                if ok:
                    logger.info("已进入重力补偿模式")
                    return True
            except Exception as e:
                last_error = e
                message = str(e)
                if "trajectory is executing" not in message:
                    logger.error(f"进入重力补偿模式失败: {e}")
                    return False
                logger.warning(f"轨迹仍在执行，暂缓进入重力补偿并重试 " f"(attempt {attempt})")
            time.sleep(0.5)
        if last_error is not None:
            logger.error(f"进入重力补偿模式失败: {last_error}")
        else:
            logger.error("进入重力补偿模式失败")
        return False

    def exit_gravity_compensation(self) -> bool:
        """退出重力补偿模式，切回 planning_control"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            ok = bool(self._client.switch_controller(Controller.planning_control, timeout_ms=2000))
            if ok:
                logger.info("已退出重力补偿模式")
            return ok
        except Exception as e:
            logger.error(f"退出重力补偿模式失败: {e}")
            return False

    # ==================== 安全控制 ==================== #

    def emergency_stop(self, mode: bool = True) -> bool:
        """急停 / 解除急停"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            ok = bool(self._client.set_arm_emergency_stop(mode))
            if ok and mode:
                logger.warning("已触发急停")
            return ok
        except Exception as e:
            logger.error(f"急停失败: {e}")
            return False

    def return_zero(self) -> bool:
        """回零位"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            ok = bool(self._client.return_zero())
            if ok:
                logger.info("回零完成")
            return ok
        except Exception as e:
            logger.error(f"回零失败: {e}")
            return False

    def clear_arm_motor_err(self) -> bool:
        """清除机械臂电机错误"""
        if not self.is_connected():
            return False
        try:
            return bool(self._client.clear_arm_motor_err())
        except Exception as e:
            logger.error(f"清除机械臂电机错误失败: {e}")
            return False

    def clear_eef_motor_err(self) -> bool:
        """清除末端电机错误"""
        if not self.is_connected():
            return False
        try:
            return bool(self._client.clear_eef_motor_err())
        except Exception as e:
            logger.error(f"清除末端电机错误失败: {e}")
            return False

    def set_motor_max_speed(self, speed: float, rate: int = 60) -> bool:
        """设置最大关节速度（二代臂无 set_eef_speed，rate 参数已忽略）"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            ok = bool(self._client.set_arm_speed([speed] * self.arm_dof))
            if ok:
                self.max_motor_speed = speed
                logger.info(f"设置最大速度: {speed} rad/s")
            return ok
        except Exception as e:
            logger.error(f"设置最大速度失败: {e}")
            return False

    def switch_controller(self, controller: Any, timeout_ms: int = 2000) -> bool:
        """切换高层控制模式"""
        if not self.is_connected():
            logger.error("SDK 未连接")
            return False
        try:
            return bool(self._client.switch_controller(controller, timeout_ms=timeout_ms))
        except Exception as e:
            logger.error(f"切换控制器失败: {e}")
            return False

    # ==================== 服务状态 ==================== #

    def get_service_state(self) -> Any | None:
        """获取服务状态"""
        if not self.is_connected():
            return None
        try:
            return self._client.get_service_state()
        except Exception as e:
            logger.error(f"获取服务状态失败: {e}")
            return None

    def is_service_running(self) -> bool:
        """检查服务是否运行"""
        if not self.is_connected():
            return False
        running = getattr(
            self._client,
            "is_service_running",
            getattr(self._client, "_is_service_running", True),
        )
        return running() if callable(running) else bool(running)
