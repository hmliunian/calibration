import pyrealsense2 as rs
import numpy as np
import yaml
import cv2
import time
from pathlib import Path
from typing import Union, List, Optional


def _load_camera_config_section(section_name: str) -> dict:
    """读取 ``config/camera_config.yaml`` 中指定相机节。

    空文件、顶层不是 dict、缺少对应节时都按配置无效处理，由调用方回退到
    pipeline / SDK 默认内参。
    """
    with open("config/camera_config.yaml", encoding="utf-8") as file:
        config = yaml.safe_load(file) or {}
    if not isinstance(config, dict):
        raise KeyError(f"config/camera_config.yaml 顶层应为 dict，实际为 {type(config).__name__}")
    section = config.get(section_name)
    if not isinstance(section, dict):
        raise KeyError(f"缺少 {section_name} 配置节")
    return section


class RealsenseCamera:
    __unaligned_warning_printed = False

    def __init__(
        self,
        color_only: bool = False,
        resolution: Optional[str] = None,
        quiet_intrinsic: bool = False,
    ) -> None:
        """
        Args:
            color_only: 若为 True，仅开启彩色流、不开启深度，用于内参标定等场景，减小 CPU 负载、视频更流畅。
            resolution: 可选分辨率，支持 "480p"/"720p"。若提供则优先使用该值。
            quiet_intrinsic: 若为 True，静音与内参来源相关的提示
                （"正在尝试从配置文件加载相机参数..."、"无法从配置文件加载参数..."、
                "相机内参参数来自 pipeline ..."）。供调用方明确随后会用外部
                camera_params.txt 覆盖时使用，避免误导性日志。color/depth profile
                等流描述输出保持不变。
        """
        self.inited: bool = False
        self.config_from_file = False
        self.color_only = color_only
        self._quiet_intrinsic = quiet_intrinsic
        self._timeout_ms = 2000
        self._frame_retries = 3
        self.serial: Optional[str] = None

        # 尝试从 yaml 文件加载配置
        try:
            if not quiet_intrinsic:
                print("正在尝试从配置文件加载相机参数...")
            cfg = _load_camera_config_section("Realsense")

            self.resolution = cfg["resolution"]
            self.depth_factor = cfg["depth_factor"]
            if resolution is not None:
                self.resolution = resolution
            self.profile = cfg[self.resolution]["profile"]
            self.intrinsic = np.array(cfg[self.resolution]["intrinsic"])
            self.distortion = np.array(cfg[self.resolution]["distortion"])
            self.config_from_file = True
            if not quiet_intrinsic:
                print("成功从配置文件加载相机内参，参数来自 config/camera_config.yaml")
        except (FileNotFoundError, KeyError, yaml.YAMLError) as e:
            # 如果找不到 yaml 文件或配置错误，使用固定分辨率并从 pipeline 获取内参
            fallback_resolution = resolution or "720p"
            if not quiet_intrinsic:
                print(f"无法从配置文件加载参数 ({e})，使用 {fallback_resolution} 分辨率并从相机获取内参...")
            self.resolution = fallback_resolution
            self.depth_factor = 1000  # 默认值
            if self.resolution == "480p":
                self.profile = [640, 480, 30]
            else:
                self.profile = [1280, 720, 30]
            self.config_from_file = False

        self.init()

    def init(self):
        self.pipeline = rs.pipeline()
        rs_config = rs.config()
        if not self.color_only:
            rs_config.enable_stream(
                rs.stream.depth,
                self.profile[0],
                self.profile[1],
                rs.format.z16,
                self.profile[2],
            )
        rs_config.enable_stream(
            rs.stream.color,
            self.profile[0],
            self.profile[1],
            rs.format.bgr8,
            self.profile[2],
        )
        cfg = self.pipeline.start(rs_config)
        device = cfg.get_device()
        try:
            self.serial = device.get_info(rs.camera_info.serial_number)
        except RuntimeError:
            self.serial = None
        color_profile = cfg.get_stream(rs.stream.color)
        if self.color_only:
            print(f"color profile (color_only): {color_profile.as_video_stream_profile()}")
        else:
            depth_profile = cfg.get_stream(rs.stream.depth)
            print(
                f"color profile:{color_profile.as_video_stream_profile()}\ndepth profile:{depth_profile.as_video_stream_profile()}"
            )
        print(f"相机SN号: {self.serial or '未知'}")

        if not self.config_from_file:
            intr = color_profile.as_video_stream_profile().get_intrinsics()
            self.intrinsic = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])
            self.distortion = np.array(intr.coeffs)
            if not self._quiet_intrinsic:
                print("相机内参参数来自 pipeline (720p)")

        if self.color_only:
            self.aligner = None
            self.depth_hole_filling = None
            self.colorizer = None
        else:
            self.aligner = rs.align(rs.stream.color)
            self.depth_hole_filling = rs.hole_filling_filter()
            self.colorizer = rs.colorizer()

        self.inited = True

    @property
    def WIDTH(self) -> int:
        return self.profile[0]

    @property
    def HEIGHT(self) -> int:
        return self.profile[1]

    @property
    def FPS(self) -> int:
        return self.profile[2]

    @property
    def INTRINSIC(self) -> np.ndarray:
        return self.intrinsic

    @property
    def DISTORTION(self) -> np.ndarray:
        return self.distortion

    def deinit(self) -> bool:
        self.inited = False
        self.pipeline.stop()
        return True

    def get_rgb(self) -> np.ndarray:
        return self.get_frame("rgb")

    def get_bgr(self) -> np.ndarray:
        return self.get_frame("bgr")

    def get_depth(self) -> np.ndarray:
        return self.get_frame("depth")

    def get_depth_map(self) -> np.ndarray:
        return self.get_frame("depth_map")

    def _wait_for_frames(self):
        last_exc = None
        for attempt in range(self._frame_retries):
            try:
                return self.pipeline.wait_for_frames(self._timeout_ms)
            except RuntimeError as exc:
                last_exc = exc
                if attempt + 1 < self._frame_retries:
                    print(f"RealSense 取帧超时，正在重试 " f"({attempt + 1}/{self._frame_retries - 1})...")
                    time.sleep(0.2)
        raise RuntimeError(
            "RealSense 已启动但无法获取彩色帧。请检查相机是否被其它程序占用、" "USB 带宽/接口是否稳定，或尝试 --resolution 480p。"
        ) from last_exc

    def get_frame(self, frame_type: Union[str, List[str]] = ["bgr", "depth"], align: bool = True):
        frames = self._wait_for_frames()
        if self.color_only:
            color_frame = frames.get_color_frame()
            if color_frame is None:
                raise RuntimeError("RealSense 帧组缺少彩色帧")
            bgr_image = np.array(color_frame.get_data())
            rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
            frames = {
                "rgb": rgb_image,
                "bgr": bgr_image,
                "depth": np.zeros((self.profile[1], self.profile[0]), dtype=np.float32),
                "depth_map": np.zeros((self.profile[1], self.profile[0], 3), dtype=np.uint8),
            }
        else:
            if align:
                frames = self.aligner.process(frames)
            elif not self.__unaligned_warning_printed:
                print("\033[93mWarning: get unaligned frame\033[0m")
                self.__unaligned_warning_printed = True

            depth_frame = frames.get_depth_frame()
            depth_frame = self.depth_hole_filling.process(depth_frame)
            color_frame = frames.get_color_frame()

            depth_image = np.array(depth_frame.get_data()).astype(np.float32)
            bgr_image = np.array(color_frame.get_data())
            rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
            depth_map = np.array(self.colorizer.colorize(depth_frame).get_data())

            frames = {
                "rgb": rgb_image,
                "bgr": bgr_image,
                "depth": depth_image,
                "depth_map": depth_map,
            }

        if isinstance(frame_type, list):
            result = []
            for i in frame_type:
                if i not in frames.keys():
                    raise TypeError(
                        "Invalid frame_type, candidate type: ['rgb', 'bgr', 'depth', 'depth_map']"
                    )
                else:
                    result.append(frames[i])
            return result
        elif isinstance(frame_type, str):
            if frame_type not in frames.keys():
                raise TypeError(
                    "Invalid frame_type, candidate type: ['rgb', 'bgr', 'depth', 'depth_map']"
                )
            return frames[frame_type]
        else:
            raise TypeError("Param frame_type should be 'Union[str, List[str]]'")

    def create_point_cloud(self, depth: np.ndarray, organized: bool = True):
        """Generate point cloud using depth image only.

        Input:
            depth: [numpy.ndarray, (H,W), numpy.float32]
                depth image
            organized: bool
                whether to keep the cloud in image shape (H,W,3)

        Output:
            cloud: [numpy.ndarray, (H,W,3)/(H*W,3), numpy.float32]
                generated cloud, (H,W,3) for organized=True, (H*W,3) for organized=False
        """
        xmap = np.arange(depth.shape[1])
        ymap = np.arange(depth.shape[0])
        xmap, ymap = np.meshgrid(xmap, ymap)
        points_z = depth / self.depth_factor
        points_x = (xmap - self.intrinsic[0][2]) * points_z / self.intrinsic[0][0]
        points_y = (ymap - self.intrinsic[1][2]) * points_z / self.intrinsic[1][1]
        cloud = np.stack([points_x, points_y, points_z], axis=-1)
        if not organized:
            cloud = cloud.reshape([-1, 3])
        return cloud


class USBCamera:
    """USB Camera class for Airbot Calibration"""

    def __init__(
        self,
        device_id: int = 0,
        resolution: str = "720p",
        width: Optional[int] = None,
        height: Optional[int] = None,
    ):
        """Initialize USB camera with runtime resolution settings"""

        self.device_id = device_id
        self.resolution = resolution
        if width is not None and height is not None:
            self.WIDTH, self.HEIGHT = int(width), int(height)
        elif resolution == "480p":
            self.WIDTH, self.HEIGHT = 640, 480
        else:
            self.WIDTH, self.HEIGHT = 1280, 720

        # 与 RealSense 接口保持一致
        self.intrinsic = None
        self.distortion = None

        self.cap = None
        self._initialize_camera()

    def _initialize_camera(self):
        """Initialize the camera capture"""
        self.cap = cv2.VideoCapture(self.device_id)

        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open USB camera with device ID {self.device_id}")

        # Set camera resolution
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.HEIGHT)

        # Check if resolution was set correctly
        actual_width = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_height = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)

        if abs(actual_width - self.WIDTH) > 10 or abs(actual_height - self.HEIGHT) > 10:
            print(f"Warning: Requested resolution {self.WIDTH}x{self.HEIGHT} not available.")
            print(f"Using {actual_width}x{actual_height} instead.")
            self.WIDTH, self.HEIGHT = int(actual_width), int(actual_height)

    def get_frame(self, frame_type="bgr", align=False):
        """
        Capture a frame from the USB camera

        Args:
            frame_type: The color format of the returned frame, 'bgr' by default
            align: Parameter kept for compatibility with RealSense interface, not used for USB camera

        Returns:
            The captured frame image
        """
        if not self.cap or not self.cap.isOpened():
            self._initialize_camera()

        ret, frame = self.cap.read()
        if not ret:
            raise RuntimeError("Failed to capture frame from USB camera")

        # For compatibility with the existing interface, handle frame_type
        if frame_type.lower() == "bgr":
            return frame
        elif frame_type.lower() == "rgb":
            return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        else:
            return frame

    def get_bgr(self):
        return self.get_frame(frame_type="bgr")

    def get_rgb(self):
        return self.get_frame(frame_type="rgb")

    def deinit(self):
        if self.cap and self.cap.isOpened():
            self.cap.release()
        return True

    def __del__(self):
        """Clean up camera resources"""
        self.deinit()


def _orbbec_enum_values(owner, names):
    """从 SDK 枚举类型上按名字解析出可用枚举值，未定义的名字会跳过。"""
    return [getattr(owner, n) for n in names if hasattr(owner, n)]


class OrbbecCamera:
    """Orbbec RGB-D 相机封装，接口与 RealsenseCamera 对齐。

    依赖：``pyorbbecsdk2``（pip 包名），``import pyorbbecsdk``（模块名）。
    与 RealsenseCamera 一致地支持：
      - 优先读 ``config/camera_config.yaml`` 的 ``Orbbec`` 节加载 resolution / 内参 / 畸变；
        缺失时回退到 SDK pipeline 的色彩流内参与零畸变（或 SDK 的 rgb_distortion）。
      - 暴露 WIDTH / HEIGHT / FPS / INTRINSIC / DISTORTION 五个属性；
      - get_bgr / get_rgb / get_depth / get_depth_map / get_frame / deinit；
      - ``quiet_intrinsic=True`` 静音内参来源相关的提示。
    深度语义保持与 RealsenseCamera 一致：``depth`` 字段返回 float32（原始深度刻度 × 1000，
    单位毫米），调用方按 ``depth_factor=1000`` 还原成米；``depth_map`` 为 BGR uint8 着色图。
    """

    __unaligned_warning_printed = False

    def __init__(
        self,
        color_only: bool = False,
        resolution: Optional[str] = None,
        quiet_intrinsic: bool = False,
        serial: Optional[str] = None,
        align_to_color: bool = True,
        timeout_ms: int = 2000,
    ) -> None:
        self.inited: bool = False
        self.config_from_file = False
        self.color_only = color_only
        self._quiet_intrinsic = quiet_intrinsic
        self.serial = serial
        self._timeout_ms = int(timeout_ms)
        self._align_to_color = bool(align_to_color) and not color_only

        # 优先从 yaml 配置读取（节名 ``Orbbec``，与 RealSense 节并列）
        try:
            if not quiet_intrinsic:
                print("正在尝试从配置文件加载 Orbbec 相机参数...")
            cfg = _load_camera_config_section("Orbbec")
            self.resolution = cfg["resolution"]
            self.depth_factor = cfg.get("depth_factor", 1000)
            if resolution is not None:
                self.resolution = resolution
            res_cfg = cfg[self.resolution]
            self.profile = list(res_cfg["profile"])
            self.intrinsic = np.array(res_cfg["intrinsic"])
            self.distortion = np.array(res_cfg["distortion"])
            self.config_from_file = True
            if not quiet_intrinsic:
                print("成功从配置文件加载 Orbbec 内参，参数来自 config/camera_config.yaml")
        except (FileNotFoundError, KeyError, yaml.YAMLError) as e:
            fallback_resolution = resolution or "720p"
            if not quiet_intrinsic:
                print(f"无法从配置文件加载 Orbbec 参数 ({e})，使用 {fallback_resolution} " "分辨率并从相机获取内参...")
            self.resolution = fallback_resolution
            self.depth_factor = 1000
            if self.resolution == "480p":
                self.profile = [640, 480, 30]
            else:
                self.profile = [1280, 720, 30]
            self.config_from_file = False

        self._sdk = None
        self._pipeline = None
        self._color_profile = None
        self._depth_profile = None
        self._align_filter = None
        self._convert_filter = None

        self.init()

    def _load_sdk(self):
        try:
            import pyorbbecsdk as ob  # type: ignore[import-untyped]
        except ImportError as exc:
            raise RuntimeError("未找到 pyorbbecsdk 模块，请先执行 uv sync --no-dev --inexact") from exc
        return ob

    def init(self) -> None:
        ob = self._load_sdk()
        self._sdk = ob

        # pipeline：可选指定序列号
        if self.serial:
            ctx = ob.Context()
            devices = ctx.query_devices()
            try:
                device = devices.get_device_by_serial_number(self.serial)
            except Exception as exc:
                raise RuntimeError(f"未找到序列号为 {self.serial!r} 的 Orbbec 设备") from exc
            if device is None:
                raise RuntimeError(f"未找到序列号为 {self.serial!r} 的 Orbbec 设备")
            self._pipeline = ob.Pipeline(device)
        else:
            self._pipeline = ob.Pipeline()

        ob_cfg = ob.Config()
        width, height, fps = self.profile

        # color
        color_profiles = self._pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
        color_profile = self._select_video_profile(
            color_profiles,
            width,
            height,
            fps,
            _orbbec_enum_values(
                ob.OBFormat,
                ("RGB", "MJPG", "YUYV", "BGR", "NV12", "NV21", "UYVY", "I420"),
            ),
            "color",
        )
        ob_cfg.enable_stream(color_profile)
        self._color_profile = color_profile

        # depth：按 RealSense 习惯固定 640x480
        if not self.color_only:
            depth_profiles = self._pipeline.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR)
            depth_profile = self._select_video_profile(
                depth_profiles,
                640,
                480,
                fps,
                _orbbec_enum_values(ob.OBFormat, ("Y16",)),
                "depth",
            )
            ob_cfg.enable_stream(depth_profile)
            self._depth_profile = depth_profile

        agg_mode = getattr(ob, "OBFrameAggregateOutputMode", None)
        if agg_mode is not None and hasattr(ob_cfg, "set_frame_aggregate_output_mode"):
            try:
                ob_cfg.set_frame_aggregate_output_mode(agg_mode.FULL_FRAME_REQUIRE)
            except Exception:
                pass

        try:
            self._pipeline.enable_frame_sync()
        except Exception:
            pass

        try:
            self._pipeline.start(ob_cfg)
        except Exception as exc:
            raise RuntimeError("启动 Orbbec pipeline 失败") from exc

        self._convert_filter = ob.FormatConvertFilter()
        self._align_filter = (
            ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            if self._align_to_color
            else None
        )

        # 若 yaml 未提供，则从 SDK 拉一次
        if not self.config_from_file:
            try:
                intr = self._get_profile_intrinsic(color_profile)
                self.intrinsic = np.array(
                    [
                        [float(intr.fx), 0.0, float(intr.cx)],
                        [0.0, float(intr.fy), float(intr.cy)],
                        [0.0, 0.0, 1.0],
                    ]
                )
            except Exception:
                self.intrinsic = np.eye(3)
            self.distortion = self._fetch_rgb_distortion()
            if not self._quiet_intrinsic:
                print(f"Orbbec 内参参数来自 pipeline ({self.resolution})")

        self.inited = True

    def _fetch_rgb_distortion(self) -> np.ndarray:
        try:
            cam_param = self._pipeline.get_camera_param()
            d = cam_param.rgb_distortion
            return np.array(
                [
                    float(getattr(d, "k1", 0.0)),
                    float(getattr(d, "k2", 0.0)),
                    float(getattr(d, "p1", 0.0)),
                    float(getattr(d, "p2", 0.0)),
                    float(getattr(d, "k3", 0.0)),
                ]
            )
        except Exception:
            return np.zeros(5)

    @staticmethod
    def _select_video_profile(profile_list, width, height, fps, formats, stream_name):
        errors = []
        for fmt in formats:
            try:
                return profile_list.get_video_stream_profile(width, height, fmt, fps)
            except Exception as exc:
                errors.append(f"{fmt}: {exc}")
        detail = "; ".join(errors) if errors else "no candidate formats"
        raise RuntimeError(
            f"未找到可用的 Orbbec {stream_name} profile {width}x{height}@{fps}；尝试: {detail}"
        )

    @staticmethod
    def _get_profile_intrinsic(profile):
        getter = getattr(profile, "get_intrinsic", None)
        if getter is not None:
            return getter()
        as_video = getattr(profile, "as_video_stream_profile", None)
        if as_video is not None:
            video_profile = as_video()
            getter = getattr(video_profile, "get_intrinsic", None)
            if getter is not None:
                return getter()
        raise RuntimeError("无法读取 Orbbec profile 的内参")

    @property
    def WIDTH(self) -> int:
        return int(self.profile[0])

    @property
    def HEIGHT(self) -> int:
        return int(self.profile[1])

    @property
    def FPS(self) -> int:
        return int(self.profile[2])

    @property
    def INTRINSIC(self) -> np.ndarray:
        return self.intrinsic

    @property
    def DISTORTION(self) -> np.ndarray:
        return self.distortion

    def deinit(self) -> bool:
        if not self.inited:
            return False
        self.inited = False
        try:
            if self._pipeline is not None:
                self._pipeline.stop()
        finally:
            self._pipeline = None
            self._align_filter = None
            self._convert_filter = None
        return True

    def get_rgb(self) -> np.ndarray:
        return self.get_frame("rgb")

    def get_bgr(self) -> np.ndarray:
        return self.get_frame("bgr")

    def get_depth(self) -> np.ndarray:
        return self.get_frame("depth")

    def get_depth_map(self) -> np.ndarray:
        return self.get_frame("depth_map")

    def get_frame(self, frame_type: Union[str, List[str]] = ["bgr", "depth"], align: bool = True):
        if not self.inited or self._pipeline is None:
            raise RuntimeError("Orbbec 相机未初始化")

        frame_set = self._pipeline.wait_for_frames(self._timeout_ms)
        if frame_set is None:
            raise TimeoutError(f"未在 {self._timeout_ms}ms 内拿到 Orbbec 帧")

        if self._align_filter is not None and align:
            aligned = self._align_filter.process(frame_set)
            if aligned is None:
                raise RuntimeError("Orbbec 对齐失败：返回空帧组")
            if hasattr(aligned, "as_frame_set"):
                aligned = aligned.as_frame_set()
            frame_set = aligned
        elif self._align_filter is None and align and not OrbbecCamera.__unaligned_warning_printed:
            print("\033[93mWarning: Orbbec 未启用对齐，深度与彩色可能不对齐\033[0m")
            OrbbecCamera.__unaligned_warning_printed = True

        color_frame = frame_set.get_color_frame()
        if color_frame is None:
            raise RuntimeError("Orbbec 帧组缺少彩色帧")
        bgr_image = self._color_to_bgr(color_frame)
        rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)

        if self.color_only:
            depth_image = np.zeros((self.HEIGHT, self.WIDTH), dtype=np.float32)
            depth_map = np.zeros((self.HEIGHT, self.WIDTH, 3), dtype=np.uint8)
        else:
            depth_frame = frame_set.get_depth_frame()
            if depth_frame is None:
                raise RuntimeError("Orbbec 帧组缺少深度帧")
            depth_image = self._depth_to_raw_mm(depth_frame)
            depth_map = self._colorize_depth(depth_image)

        frames = {
            "rgb": rgb_image,
            "bgr": bgr_image,
            "depth": depth_image,
            "depth_map": depth_map,
        }

        if isinstance(frame_type, list):
            result = []
            for k in frame_type:
                if k not in frames:
                    raise TypeError(
                        "Invalid frame_type, candidate type: ['rgb', 'bgr', 'depth', 'depth_map']"
                    )
                result.append(frames[k])
            return result
        if isinstance(frame_type, str):
            if frame_type not in frames:
                raise TypeError(
                    "Invalid frame_type, candidate type: ['rgb', 'bgr', 'depth', 'depth_map']"
                )
            return frames[frame_type]
        raise TypeError("Param frame_type should be 'Union[str, List[str]]'")

    def create_point_cloud(self, depth: np.ndarray, organized: bool = True):
        """与 RealsenseCamera 一致：用对齐到彩色的深度（mm）+ rgb 内参生成点云。"""
        xmap = np.arange(depth.shape[1])
        ymap = np.arange(depth.shape[0])
        xmap, ymap = np.meshgrid(xmap, ymap)
        points_z = depth / self.depth_factor
        points_x = (xmap - self.intrinsic[0][2]) * points_z / self.intrinsic[0][0]
        points_y = (ymap - self.intrinsic[1][2]) * points_z / self.intrinsic[1][1]
        cloud = np.stack([points_x, points_y, points_z], axis=-1)
        if not organized:
            cloud = cloud.reshape([-1, 3])
        return cloud

    # ---- 内部转换工具 ----

    def _color_to_bgr(self, frame) -> np.ndarray:
        ob = self._sdk
        fmt = frame.get_format()
        bgr_format = getattr(ob.OBFormat, "BGR", None)
        if bgr_format is not None and fmt == bgr_format:
            return self._frame_to_hwc_uint8(frame)
        if fmt == ob.OBFormat.RGB:
            rgb = self._frame_to_hwc_uint8(frame)
            return rgb[..., ::-1].copy()

        target = self._convert_target_for(ob, fmt)
        if target is None or self._convert_filter is None:
            raise RuntimeError(f"不支持的 Orbbec 彩色格式: {fmt}")
        self._convert_filter.set_format_convert_format(target)
        rgb_frame = self._convert_filter.process(frame)
        if rgb_frame is None:
            raise RuntimeError(f"Orbbec 彩色帧格式转换失败: {fmt}")
        rgb = self._frame_to_hwc_uint8(rgb_frame)
        return rgb[..., ::-1].copy()

    @staticmethod
    def _convert_target_for(ob, fmt):
        mapping = (
            ("I420", "I420_TO_RGB888"),
            ("MJPG", "MJPG_TO_RGB888"),
            ("YUYV", "YUYV_TO_RGB888"),
            ("NV21", "NV21_TO_RGB888"),
            ("NV12", "NV12_TO_RGB888"),
            ("UYVY", "UYVY_TO_RGB888"),
        )
        for src_name, dst_name in mapping:
            src = getattr(ob.OBFormat, src_name, None)
            dst = getattr(ob.OBConvertFormat, dst_name, None)
            if src is not None and dst is not None and fmt == src:
                return dst
        return None

    @staticmethod
    def _frame_to_hwc_uint8(frame) -> np.ndarray:
        w, h = frame.get_width(), frame.get_height()
        data = np.frombuffer(frame.get_data(), dtype=np.uint8)
        try:
            return data.reshape((h, w, 3)).copy()
        except ValueError as exc:
            raise RuntimeError(f"无法把彩色帧 reshape 到 {(h, w, 3)}") from exc

    @staticmethod
    def _depth_to_raw_mm(frame) -> np.ndarray:
        """与 RealsenseCamera 一致：返回 float32 数组（毫米刻度）。"""
        w, h = frame.get_width(), frame.get_height()
        raw = np.frombuffer(frame.get_data(), dtype=np.uint16).reshape((h, w))
        scale = float(frame.get_depth_scale())  # mm per unit
        return raw.astype(np.float32) * scale

    @staticmethod
    def _colorize_depth(depth_mm: np.ndarray, max_mm: float = 2000.0) -> np.ndarray:
        valid = np.isfinite(depth_mm) & (depth_mm > 0.0)
        clipped = np.clip(depth_mm, 0.0, max_mm)
        normalized = np.zeros(depth_mm.shape, dtype=np.uint8)
        if np.any(valid):
            normalized[valid] = (clipped[valid] / max_mm * 255.0).astype(np.uint8)
        colorized = cv2.applyColorMap(normalized, cv2.COLORMAP_JET)
        colorized[~valid] = (0, 0, 0)
        return colorized


if __name__ == "__main__":
    import datetime
    import os

    # Load config file to determine camera type
    config_path = Path("config/camera_config.yaml")
    if not config_path.exists():
        raise FileNotFoundError("请先创建 config/camera_config.yaml")
    with open(config_path) as file:
        config = yaml.safe_load(file)
    camera_type = config.get("camera_type", "Realsense")

    if camera_type == "Realsense":
        camera = RealsenseCamera()
    elif camera_type == "Orbbec":
        camera = OrbbecCamera()
    elif camera_type == "UsbCam":
        camera = USBCamera()
    else:
        raise ValueError(f"Unsupported camera_type: {camera_type}")

    frame_cnt = 0
    dir_name = datetime.datetime.now().strftime("%Y%m%d%H%M%S")
    save_path = os.path.join("dataset", dir_name)
    os.makedirs(save_path, exist_ok=True)
    while True:
        color_image = camera.get_frame(frame_type="bgr")
        cv2.imshow(f"Color Image {frame_cnt}", color_image)
        key = cv2.waitKey(1)
        if key == 27:
            cv2.destroyAllWindows()
            break
        elif key == ord(" "):
            name = datetime.datetime.now().strftime("%Y%m%d%H%M%S") + ".png"
            img_path = os.path.join(save_path, name)
            cv2.imwrite(img_path, color_image)
            frame_cnt += 1
            frame_cnt = frame_cnt % 20
            cv2.destroyAllWindows()
    if hasattr(camera, "deinit"):
        camera.deinit()
