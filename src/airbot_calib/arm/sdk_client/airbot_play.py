"""
该模块封装arm-sdk的AirbotClient，提供统一的机械臂控制接口

功能包括：
- 连接管理
- 关节控制
- 笛卡尔空间控制
- 末端执行器控制
- 拖动示教
- 录制重放
- 状态监控
"""

from __future__ import annotations

import logging
import math
import time
from typing import Optional, List, Dict, Any, Tuple
from dataclasses import dataclass
import numpy as np

logger = logging.getLogger(__name__)

try:
    from arm_sdk import AirbotClient, Controller, ArmControlOptions
    from arm_sdk import ArmMotorState, CartesianPose

    ARM_SDK_AVAILABLE = True
except ImportError:
    logger.warning("arm-sdk未安装，真机模式不可用")
    ARM_SDK_AVAILABLE = False
    # 占位符：方法体运行时才会用到这些符号，而 __init__ 已有 ARM_SDK_AVAILABLE 守卫；
    # 类型注解由 `from __future__ import annotations` 延迟到字符串求值，不会在类定义时触发。
    Controller = None
    ArmControlOptions = None


@dataclass
class SDKJointState:
    """关节状态数据类（统一接口）"""

    positions: list[float]  # 关节位置（弧度）
    velocities: list[float]  # 关节速度（弧度/秒）
    efforts: list[float]  # 关节力矩
    motor_temperatures: list[float]  # 电机温度
    mos_temperatures: list[float]  # MOS温度
    error_ids: list[int]  # 错误码
    is_valid: bool = True


@dataclass
class SDKEEFState:
    """末端执行器状态数据类（统一接口）"""

    position: float  # 末端位置
    velocity: float  # 末端速度
    effort: float  # 末端力矩
    motor_temperature: float  # 电机温度
    mos_temperature: float  # MOS温度
    error_id: int  # 错误码
    is_valid: bool = True


class ArmSDKClient:
    """统一的arm-sdk客户端封装

    提供统一的接口，封装arm-sdk的AirbotClient，适配play_ui的需求。
    """

    def __init__(self, host: str = "localhost", port: int = 50051):
        """初始化SDK客户端

        Args:
            host: SDK服务地址，默认localhost
            port: SDK服务端口，默认50051
        """
        if not ARM_SDK_AVAILABLE:
            raise ImportError("arm-sdk未安装，无法使用真机模式")

        self.host = host
        self.port = port
        self._client: AirbotClient | None = None
        self._connected = False
        self._has_control = False
        self._recorder = None  # TrajectoryRecorder，按需创建
        self._replayer = None  # TrajectoryReplayer，按需创建

        # 默认参数
        self.arm_dof = 6
        self.default_eff = 8.0
        self.max_motor_speed = 1.0 * 3.14159  # rad/s

    def connect(self, acquire_control: bool = True) -> bool:
        """连接到SDK服务并获取控制权

        Args:
            acquire_control: 是否获取控制权

        Returns:
            是否连接成功
        """
        try:
            # 创建客户端
            self._client = AirbotClient(host=self.host, port=self.port)

            # 等待服务就绪
            time.sleep(0.2)

            # 检查服务状态（新 SDK 仅内部 _is_service_running，无公开 is_service_running）
            running = getattr(
                self._client,
                "is_service_running",
                getattr(self._client, "_is_service_running", True),
            )
            if callable(running):
                running = running()
            if not running:
                logger.error("SDK服务未运行")
                return False

            self._connected = True
            logger.info(f"成功连接到SDK服务 {self.host}:{self.port}")

            # 获取控制权
            if acquire_control:
                if not self._client.acquire_control(lease_ms=15000, renew_period_s=5.0):
                    logger.error("获取控制权失败")
                    self._connected = False
                    return False
                self._has_control = True
                logger.info("成功获取控制权")

            # 切换到 planning_control 控制器（新 SDK：关节/末端位姿均用 planning_control）
            self._client.switch_controller(Controller.planning_control, timeout_ms=2000)

            # 设置默认速度（set_arm_speed 必调；set_eef_speed 仅部分 SDK 提供，缺失则跳过）
            self._client.set_arm_speed([self.max_motor_speed] * self.arm_dof)
            if hasattr(self._client, "set_eef_speed"):
                self._client.set_eef_speed(self.max_motor_speed)

            return True

        except Exception as e:
            logger.error(f"连接SDK服务失败: {e}")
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
            logger.info("已断开SDK连接")

        except Exception as e:
            logger.warning(f"断开连接时出错: {e}")
        finally:
            self._client = None
            self._connected = False

    def is_connected(self) -> bool:
        """检查是否已连接"""
        return self._connected and self._client is not None

    # ==================== 关节控制 ==================== #

    def move_joint(
        self,
        positions: list[float],
        mode: str = "PTP",
        velocities: list[float] | None = None,
        efforts: list[float] | None = None,
        blocking: bool = False,
    ) -> bool:
        """关节空间运动控制（新 SDK：统一使用 planning_control）

        Args:
            positions: 目标关节位置（弧度），长度为6
            mode: 规划方式，可选 "PTP", "RRT_CONNECT"（映射为 motion_type）
            velocities: 保留参数兼容，新 SDK planning 下未使用
            efforts: 关节力矩限制，设置 options.eff
            blocking: 是否阻塞等待完成

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            options = ArmControlOptions()
            options.blocking = blocking
            # motion_type: "ptp" | "rrt_connect"（新 SDK 无 Mode）
            if mode == "RRT_CONNECT":
                options.motion_type = "rrt_connect"
            else:
                options.motion_type = "ptp"
            options.eff = (
                efforts
                if efforts and len(efforts) == self.arm_dof
                else [self.default_eff] * self.arm_dof
            )
            # planning 相关默认值
            options.sampling_time = 0.01
            options.allow_planning_time = 0.5
            options.velocity_scaling_factor = 0.2
            options.acceleration_scaling_factor = 0.3

            # blocking=True 时 SDK 同步等待整段运动完成（planning + 执行）；2s 不够，拉到 30s
            result = self._client.move_joint(
                positions, options, timeout_ms=30000 if blocking else 2000
            )
            return result

        except Exception as e:
            logger.error(f"关节控制失败: {e}")
            return False

    def get_joint_state(self) -> SDKJointState | None:
        """获取关节状态

        Returns:
            关节状态对象，失败返回None
        """
        if not self.is_connected():
            return None

        try:
            # 获取关节状态
            joint_state = self._client.get_arm_joint_state()
            if joint_state is None:
                return None

            # 获取电机状态
            motor_state = self._client.get_arm_motor_state()
            if motor_state is None:
                motor_temps = [0.0] * len(joint_state.angles)
                mos_temps = [0.0] * len(joint_state.angles)
                error_ids = [0] * len(joint_state.angles)
            else:
                motor_temps = list(motor_state.motor_temperatures)
                mos_temps = list(motor_state.mos_temperatures)
                error_ids = list(motor_state.error_ids)

            # 转换为统一接口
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
        """获取电机状态

        Returns:
            电机状态对象，失败返回None
        """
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
        """笛卡尔空间运动控制（新 SDK：统一使用 planning_control）

        Args:
            position: 目标位置 [x, y, z]（米）
            quaternion: 目标姿态四元数 [x, y, z, w]
            mode: 规划方式，可选 "PTP", "RRT_CONNECT"（映射为 motion_type）
            blocking: 是否阻塞等待完成

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            pose = CartesianPose(position=tuple(position), orientation=tuple(quaternion))
            options = ArmControlOptions()
            options.blocking = blocking
            if mode == "RRT_CONNECT":
                options.motion_type = "rrt_connect"
            else:
                options.motion_type = "ptp"
            options.eff = [self.default_eff] * self.arm_dof
            options.sampling_time = 0.01
            options.allow_planning_time = 0.5
            options.velocity_scaling_factor = 0.2
            options.acceleration_scaling_factor = 0.3

            result = self._client.move_end_pose(
                pose, options, timeout_ms=30000 if blocking else 2000
            )
            return result

        except Exception as e:
            logger.error(f"笛卡尔控制失败: {e}")
            return False

    def move_end_pose_linear(
        self, position: list[float], quaternion: list[float], blocking: bool = False
    ) -> bool:
        """笛卡尔空间直线运动

        Args:
            position: 目标位置 [x, y, z]（米）
            quaternion: 目标姿态四元数 [x, y, z, w]
            blocking: 是否阻塞等待完成

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            # 获取当前位姿作为起点
            current_pose = self.get_end_pose()
            if current_pose is None:
                logger.error("无法获取当前位姿")
                return False

            start_pose = CartesianPose(
                position=tuple(current_pose[0]), orientation=tuple(current_pose[1])
            )

            target_pose = CartesianPose(position=tuple(position), orientation=tuple(quaternion))

            # 创建控制选项（新 SDK：move_end_pose_linear 要求当前为 planning_control，无 mode）
            options = ArmControlOptions()
            options.blocking = blocking
            options.eff = [self.default_eff] * self.arm_dof

            # 发送直线运动命令
            result = self._client.move_end_pose_linear(
                start_pose, target_pose, options, timeout_ms=30000 if blocking else 5000
            )
            return result

        except Exception as e:
            logger.error(f"直线运动失败: {e}")
            return False

    def get_end_pose(self) -> tuple[list[float], list[float]] | None:
        """获取末端位姿

        Returns:
            位姿元组 ([x, y, z], [qx, qy, qz, qw])，失败返回None
        """
        if not self.is_connected():
            return None

        try:
            pose = self._client.get_end_pose()
            if pose is None:
                return None

            # arm_sdk CartesianPose 使用 orientation，非 quaternion
            return (list(pose.position), list(pose.orientation))

        except Exception as e:
            logger.error(f"获取末端位姿失败: {e}")
            return None

    # ==================== 末端执行器控制 ==================== #

    def move_eef(self, position: float, velocity: float = 1.0, effort: float = 8.0) -> bool:
        """末端执行器控制（新 SDK：move_eef 仅支持 servo/direct/mit，临时切 servo 再切回 planning_control）

        Args:
            position: 目标位置（夹爪：0-0.07m，灵巧手：0-1000）
            velocity: 速度（SDK 内部使用）
            effort: 力矩限制，设置 options.eef_eff

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            self._client.switch_controller(Controller.direct_control, timeout_ms=2000)
        except Exception as e:
            logger.error(f"切换 direct_control 控制器失败: {e}")
            return False

        try:
            options = ArmControlOptions()
            options.blocking = True
            options.eef_eff = effort
            spd = math.pi / 3
            if hasattr(self._client, "set_eef_speed"):
                self._client.set_eef_speed(spd)

            result = self._client.move_eef(position, options, timeout_ms=1000)
            # logger.info(f"末端执行器控制成功: {result}")
            return result
        except Exception as e:
            logger.error(f"末端执行器控制失败: {e}")
            return False
        finally:
            self._client.switch_controller(Controller.planning_control, timeout_ms=2000)
            logger.info("已恢复 planning_control 控制器")

    def get_eef_state(self) -> SDKEEFState | None:
        """获取末端执行器状态

        Returns:
            末端状态对象，失败返回None
        """
        if not self.is_connected():
            return None

        try:
            # 获取关节状态
            joint_state = self._client.get_eef_joint_state()
            if joint_state is None:
                return None

            # 获取电机状态（arm_sdk EEFMotorState: eef_motor_temp, eef_mos_temp, eef_error_id）
            motor_state = self._client.get_eef_motor_state()
            if motor_state is None:
                motor_temp = 0.0
                mos_temp = 0.0
                error_id = 0
            else:
                motor_temp = float(motor_state.eef_motor_temp)
                mos_temp = float(motor_state.eef_mos_temp)
                error_id = int(motor_state.eef_error_id)

            # 转换为统一接口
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
        """进入重力补偿模式（拖动示教）

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            result = self._client.enter_gravity_compensation_mode(timeout_ms=2000)
            if result:
                logger.info("已进入重力补偿模式")
            return result

        except Exception as e:
            logger.error(f"进入重力补偿模式失败: {e}")
            return False

    def exit_gravity_compensation(self) -> bool:
        """退出重力补偿模式

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            # 切换回 planning_control 控制器（新 SDK）
            result = self._client.switch_controller(Controller.planning_control, timeout_ms=2000)
            if result:
                logger.info("已退出重力补偿模式")
            return result

        except Exception as e:
            logger.error(f"退出重力补偿模式失败: {e}")
            return False

    # ==================== 录制重放 ==================== #
    # 使用 robot/recorder.py、robot/replayer.py 辅助类，控制权由本 client 独占。

    def start_record(
        self,
        rate: int = 50,
        save_path: str | None = None,
        include_eef: bool = True,
    ) -> bool:
        """开始录制轨迹（使用 TrajectoryRecorder）。

        Args:
            rate: 采样频率（Hz）
            save_path: 保存路径（.json），为 None 时使用默认路径
            include_eef: 是否同时录制末端位姿

        Returns:
            是否成功启动
        """
        try:
            from .recorder import TrajectoryRecorder

            if self._recorder is None:
                self._recorder = TrajectoryRecorder(self)
            return self._recorder.start_record(
                rate=rate, save_path=save_path, include_eef=include_eef
            )
        except Exception as e:
            logger.error("启动录制失败: %s", e)
            return False

    def stop_record(self) -> str | None:
        """停止录制并保存轨迹文件。

        Returns:
            保存的文件路径，未在录制或失败返回 None
        """
        try:
            recorder = getattr(self, "_recorder", None)
            if recorder is None:
                return None
            path = recorder.stop_record()
            return path
        except Exception as e:
            logger.error("停止录制失败: %s", e)
            return None

    def replay_trajectory(self, trajectory_path: str) -> bool:
        """重放轨迹（使用 TrajectoryReplayer，后台线程执行）。

        Args:
            trajectory_path: 轨迹文件路径

        Returns:
            是否成功启动重放
        """
        try:
            from .replayer import TrajectoryReplayer

            if self._replayer is None:
                self._replayer = TrajectoryReplayer(self)
            return self._replayer.start_replay(trajectory_path)
        except Exception as e:
            logger.error("启动重放失败: %s", e)
            return False

    def stop_replay(self) -> None:
        """停止轨迹重放。"""
        try:
            replayer = getattr(self, "_replayer", None)
            if replayer is not None:
                replayer.stop_replay()
        except Exception as e:
            logger.warning("停止重放异常: %s", e)

    # ==================== 安全控制 ==================== #

    def emergency_stop(self) -> bool:
        """急停

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            result = self._client.set_arm_emergency_stop(timeout_ms=1000)
            if result:
                logger.warning("已触发急停")
            return result

        except Exception as e:
            logger.error(f"急停失败: {e}")
            return False

    def return_zero(self) -> bool:
        """回零

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            result = self._client.return_zero(timeout_ms=10000)
            if result:
                logger.info("回零完成")
            return result

        except Exception as e:
            logger.error(f"回零失败: {e}")
            return False

    def set_motor_max_speed(self, speed: float, rate: int = 60) -> bool:
        """设置最大电机速度（set_arm_speed(list)；set_eef_speed 若不存在则跳过，rate 已忽略）

        Args:
            speed: 最大速度（rad/s）
            rate: 保留兼容，新 SDK 无此参数，已忽略

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False

        try:
            result_arm = self._client.set_arm_speed([speed] * self.arm_dof)
            result_eef = True
            if hasattr(self._client, "set_eef_speed"):
                result_eef = self._client.set_eef_speed(speed)
            if result_arm and result_eef:
                self.max_motor_speed = speed
                logger.info(f"设置最大速度: {speed} rad/s")
            return result_arm and result_eef

        except Exception as e:
            logger.error(f"设置最大速度失败: {e}")
            return False

    def switch_controller(self, controller: Controller, timeout_ms: int = 2000) -> bool:
        """切换控制器（供 replayer 等调用，新 SDK：Controller.planning_control / servo_control 等）

        Args:
            controller: 目标控制器
            timeout_ms: 超时毫秒

        Returns:
            是否成功
        """
        if not self.is_connected():
            logger.error("SDK未连接")
            return False
        try:
            return self._client.switch_controller(controller, timeout_ms=timeout_ms)
        except Exception as e:
            logger.error(f"切换控制器失败: {e}")
            return False

    # ==================== 服务状态 ==================== #

    def get_service_state(self) -> Any | None:
        """获取服务状态

        Returns:
            服务状态对象，失败返回None
        """
        if not self.is_connected():
            return None

        try:
            return self._client.get_service_state()
        except Exception as e:
            logger.error(f"获取服务状态失败: {e}")
            return None

    def is_service_running(self) -> bool:
        """检查服务是否运行（兼容新 SDK 仅 _is_service_running 的情况）"""
        if not self.is_connected():
            return False
        running = getattr(
            self._client, "is_service_running", getattr(self._client, "_is_service_running", True)
        )
        return running() if callable(running) else running
