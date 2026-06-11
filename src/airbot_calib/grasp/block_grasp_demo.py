#!/usr/bin/env python3
"""Standalone ArUco block grasp demo.

1. Load robot, camera, grasp, intrinsic, and hand-eye parameters from YAML.
2. Connect to the SDK service and camera.
3. Detect the configured ArUco marker.
4. Convert marker pose from camera frame to robot base frame.
5. Execute a simple pick/place motion when the user presses ``g``.

Run from the repository root and pass a hand-eye result YAML via ``--camera-params``.
"""

from __future__ import annotations

import argparse
import logging
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

from airbot_calib.arm import PRODUCT_CHOICES, ProductName, create_arm_client
from airbot_calib.detect.aruco import AirbotAruco
from airbot_calib.detect.camera_factory import create_camera

# Project root: src/airbot_calib/grasp/block_grasp_demo.py → parents[3]
PROJECT_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CAMERA_TYPE = "REALSENSE"
DEFAULT_RGB_RESOLUTION = "1280,720,30"
DEFAULT_SDK_HOST = "192.168.25.203"
DEFAULT_SDK_PORT = 50071
DEFAULT_PRODUCT = "airbot_p7"
DEFAULT_ARUCO_DICT = "6x6_250"
PREVIEW_WINDOW_NAME = "Airbot Guided ArUco Grasp"
STANDALONE_WINDOW_NAME = "Standalone ArUco Grasp"
REFERENCE_BOXES = [
    {"index": 0, "name": "left_bottom", "anchor": (0.18, 0.78), "base_xyz": None},
    {"index": 1, "name": "left_top", "anchor": (0.18, 0.22), "base_xyz": None},
    {"index": 2, "name": "center", "anchor": (0.50, 0.50), "base_xyz": None},
    {"index": 3, "name": "right_top", "anchor": (0.82, 0.22), "base_xyz": None},
    {"index": 4, "name": "right_bottom", "anchor": (0.82, 0.78), "base_xyz": None},
]
REFERENCE_BOX_COUNT = len(REFERENCE_BOXES)
REFERENCE_STABLE_FRAMES = 8
_GRIPPER_OPEN_POSITION_BY_EEF = {
    "g2": 0.07,
    "g2_d405": 0.07,
    "e2b": 0.07,
    "umi_gripper_v3": 0.095,
}
_DEFAULT_EEF_BY_PRODUCT = {
    "airbot_play": "g2",
    "airbot_p7": "umi_gripper_v3",
}


def _configure_qt_font_dir() -> None:
    """Pick a Qt font directory the cv2 GUI can render with.

    Called from runtime entry points (``run_with_args`` / ``main``) instead of at
    import time, so importing this module doesn't mutate env state for callers
    that never open a window.
    """
    current = os.environ.get("QT_QPA_FONTDIR")
    if current and Path(current).is_dir():
        return
    for candidate in (
        "/usr/share/fonts/truetype/dejavu",
        "/usr/share/fonts/truetype/liberation2",
        "/usr/share/fonts",
    ):
        if Path(candidate).is_dir():
            os.environ["QT_QPA_FONTDIR"] = candidate
            return


LOG = logging.getLogger("standalone_grasp")


ARUCO_DICTS = {
    "4x4_50": cv2.aruco.DICT_4X4_50,
    "4x4_100": cv2.aruco.DICT_4X4_100,
    "4x4_250": cv2.aruco.DICT_4X4_250,
    "4x4_1000": cv2.aruco.DICT_4X4_1000,
    "5x5_50": cv2.aruco.DICT_5X5_50,
    "5x5_100": cv2.aruco.DICT_5X5_100,
    "5x5_250": cv2.aruco.DICT_5X5_250,
    "5x5_1000": cv2.aruco.DICT_5X5_1000,
    "6x6_50": cv2.aruco.DICT_6X6_50,
    "6x6_100": cv2.aruco.DICT_6X6_100,
    "6x6_250": cv2.aruco.DICT_6X6_250,
    "6x6_1000": cv2.aruco.DICT_6X6_1000,
    "7x7_50": cv2.aruco.DICT_7X7_50,
    "7x7_100": cv2.aruco.DICT_7X7_100,
    "7x7_250": cv2.aruco.DICT_7X7_250,
    "7x7_1000": cv2.aruco.DICT_7X7_1000,
    "original": cv2.aruco.DICT_ARUCO_ORIGINAL,
}


def resolution_name_from_profile(width: int, height: int) -> str:
    if (width, height) == (640, 480):
        return "480p"
    if (width, height) == (1280, 720):
        return "720p"
    return f"{width}x{height}"


def camera_source_from_type(camera_type: str) -> str:
    camera_source = camera_type.lower().strip()
    if camera_source == "realsense":
        return "realsense"
    if camera_source == "usb":
        return "usb"
    if camera_source == "orbbec":
        return "orbbec"
    raise ValueError(f"Unsupported camera type: {camera_type}")


def product_from_config(connection_data: dict[str, Any]) -> ProductName:
    arm_data = connection_data.get("arm")
    if isinstance(arm_data, dict):
        product = str(arm_data.get("product", DEFAULT_PRODUCT))
    else:
        arm_type = str(connection_data.get("arm_type", DEFAULT_PRODUCT))
        product = {
            "play": "airbot_play",
            "airbot_play": "airbot_play",
            "p7": "airbot_p7",
            "p7_v3": "airbot_p7",
            "airbot_p7": "airbot_p7",
        }.get(arm_type, DEFAULT_PRODUCT)

    if product not in PRODUCT_CHOICES:
        raise ValueError(f"Unsupported product: {product!r}; choices: {', '.join(PRODUCT_CHOICES)}")
    return product  # type: ignore[return-value]


def gripper_open_position_for(eef_type: str | None) -> float | None:
    if not eef_type:
        return None
    return _GRIPPER_OPEN_POSITION_BY_EEF.get(eef_type.strip().lower())


def arm_endpoint_from_config(
    connection_data: dict[str, Any], product: ProductName
) -> tuple[str, int]:
    arm_data = connection_data.get("arm")
    if isinstance(arm_data, dict):
        product_data = arm_data.get(product, {})
        if isinstance(product_data, dict):
            host = str(product_data.get("host", DEFAULT_SDK_HOST))
            port = int(product_data.get("port", DEFAULT_SDK_PORT))
            return host, port

    host = str(connection_data.get("sdk_host", connection_data.get("ip_address", DEFAULT_SDK_HOST)))
    port = int(connection_data.get("sdk_port", connection_data.get("port", DEFAULT_SDK_PORT)))
    return host, port


@dataclass
class CameraRuntimeConfig:
    enabled: bool
    camera_type: str
    rgb_resolution: str
    serial: str = ""
    usb_device_id: int = 0

    @property
    def width_height_fps(self) -> tuple[int, int, int]:
        parts = [p.strip() for p in self.rgb_resolution.split(",")]
        if len(parts) < 2:
            raise ValueError(f"Invalid rgb_resolution: {self.rgb_resolution!r}")
        width = int(parts[0])
        height = int(parts[1])
        fps = int(parts[2]) if len(parts) >= 3 else 30
        return width, height, fps


@dataclass
class GraspConfig:
    marker_size_m: float = 0.04
    gripper_close_width_m: float = 0.035
    gripper_open_width_m: float = 0.095
    end_effector_type: str | None = None
    marker_id: int = 0
    x_offset: float = 0.0
    y_offset: float = 0.0
    z_offset: float = 0.0
    place_x: float = 0.0
    place_y: float = 0.0
    observe_position: list[float] | None = None
    observe_orientation: list[float] | None = None
    observe_joint_pose: list[float] | None = None
    grasp_offset_z: float = 0.05
    approach_height: float = 0.08
    grasp_count: int = 1


class StandaloneBlockGrasper:
    def __init__(
        self,
        connection_config_path: Path,
        grasp_config_path: Path,
        camera_params_path: Path,
        camera_position: str,
        args: argparse.Namespace,
    ) -> None:
        self.connection_data = load_yaml(connection_config_path)
        self.grasp_config = load_grasp_config(grasp_config_path)
        self.camera_config = load_camera_runtime_config(self.connection_data, camera_position)
        apply_cli_overrides(self.connection_data, self.camera_config, self.grasp_config, args)
        fill_default_end_effector_type(self.connection_data, self.grasp_config)
        fill_default_observe_joint_pose(self.connection_data, self.grasp_config)
        self.no_preview = bool(args.no_preview)

        self.camera_matrix, self.dist_coeffs, self.t_cam_to_end = load_camera_params(
            camera_params_path,
            self.camera_config,
        )

        if args.aruco_dict == "auto":
            detector_items = ARUCO_DICTS.items()
        else:
            detector_items = [(args.aruco_dict, ARUCO_DICTS[args.aruco_dict])]
        self.detectors = [
            (
                name,
                AirbotAruco(
                    aruco_dict=dict_type,
                    camera_matrix=self.camera_matrix,
                    dist_coeffs=self.dist_coeffs,
                    marker_size=self.grasp_config.marker_size_m,
                ),
            )
            for name, dict_type in detector_items
        ]

        self.client = None
        self.camera = None
        self._preview_thread: threading.Thread | None = None
        self._preview_stop = threading.Event()
        self._preview_quit = threading.Event()
        self._motion_active = threading.Event()
        self._frame_lock = threading.Lock()
        self._camera_lock = threading.Lock()
        self._preview_state_lock = threading.Lock()
        self._latest_targets: list[dict[str, Any]] = []
        self._active_box_index: int | None = None
        self._found_box_indices: set[int] = set()
        self._status_text: str | None = None
        self._last_gripper_position_m: float | None = None

    def open(self) -> None:
        product = product_from_config(self.connection_data)
        sdk_host, sdk_port = arm_endpoint_from_config(self.connection_data, product)

        LOG.info("Connecting SDK: product=%s, host=%s, port=%s", product, sdk_host, sdk_port)
        self.client = create_arm_client(product=product, host=sdk_host, port=sdk_port)
        if not self.client.connect(acquire_control=True):
            raise RuntimeError("SDK connect failed")
        LOG.info("SDK connected")
        LOG.info(
            "Grasp config: marker_size=%.3fm, close=%.3fm, open=%.3fm, approach_height=%.3fm, "
            "grasp_offset_z=%.3fm, xyz_offset=(%.3f, %.3f, %.3f), place=(%.3f, %.3f)",
            self.grasp_config.marker_size_m,
            self.grasp_config.gripper_close_width_m,
            self.grasp_config.gripper_open_width_m,
            self.grasp_config.approach_height,
            self.grasp_config.grasp_offset_z,
            self.grasp_config.x_offset,
            self.grasp_config.y_offset,
            self.grasp_config.z_offset,
            self.grasp_config.place_x,
            self.grasp_config.place_y,
        )

        width, height, fps = self.camera_config.width_height_fps
        camera_source = camera_source_from_type(self.camera_config.camera_type)
        resolution = resolution_name_from_profile(width, height)
        if camera_source == "realsense" and self.camera_config.serial:
            LOG.warning(
                "airbot_calib RealsenseCamera does not support serial selection; ignoring serial=%s",
                self.camera_config.serial,
            )
        self.camera = create_camera(
            camera_source,
            resolution=resolution,
            color_only=True,
            quiet_intrinsic=True,
            usb_device_id=self.camera_config.usb_device_id,
            orbbec_serial=self.camera_config.serial or None,
        )
        LOG.info(
            "Camera opened: source=%s, resolution=%s, profile=%sx%s@%s",
            camera_source,
            resolution,
            width,
            height,
            fps,
        )
        for _ in range(10):
            frame = self.camera.get_bgr()
            if frame is not None and frame.size:
                break
            time.sleep(0.1)

    def close(self) -> None:
        self.stop_preview()
        if self.camera is not None:
            try:
                self.camera.deinit()
            finally:
                self.camera = None
        if self.client is not None:
            try:
                self.client.disconnect()
            finally:
                self.client = None
        self._destroy_preview_windows()

    def start_preview(self) -> None:
        if self._preview_thread is not None and self._preview_thread.is_alive():
            return
        self._preview_stop.clear()
        self._preview_quit.clear()
        self._preview_thread = threading.Thread(
            target=self._preview_loop,
            name="airbot-grasp-preview",
            daemon=True,
        )
        self._preview_thread.start()

    def stop_preview(self, timeout_s: float = 2.0) -> None:
        self._preview_stop.set()
        self._preview_quit.set()
        thread = self._preview_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout_s)
            if thread.is_alive():
                LOG.warning(
                    "Preview thread did not stop within %.1fs; continuing shutdown", timeout_s
                )
                return
        self._preview_thread = None
        self._destroy_preview_windows()

    def _destroy_preview_windows(self) -> None:
        if not self.no_preview:
            try:
                cv2.destroyWindow(PREVIEW_WINDOW_NAME)
            except cv2.error:
                pass
            try:
                cv2.destroyWindow(STANDALONE_WINDOW_NAME)
            except cv2.error:
                pass
            try:
                cv2.destroyAllWindows()
                cv2.waitKey(1)
            except cv2.error as exc:
                LOG.info("Ignore OpenCV window cleanup error during shutdown: %s", exc)

    @staticmethod
    def _window_visible(window_name: str) -> bool:
        try:
            return cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) >= 1
        except cv2.error:
            return False

    def _mark_preview_closed(self) -> None:
        self._preview_quit.set()
        self._preview_stop.set()

    def update_preview_state(
        self,
        active_box_index: int | None = None,
        found_box_indices: set[int] | None = None,
        status_text: str | None = None,
    ) -> None:
        with self._preview_state_lock:
            self._active_box_index = active_box_index
            self._found_box_indices = set(found_box_indices or set())
            self._status_text = status_text

    def latest_targets(self) -> list[dict[str, Any]]:
        with self._frame_lock:
            return list(self._latest_targets)

    def _preview_loop(self) -> None:
        window_created = False
        try:
            while not self._preview_stop.is_set():
                with self._preview_state_lock:
                    active_box_index = self._active_box_index
                    found_box_indices = set(self._found_box_indices)
                    status_text = self._status_text

                # Only pay the per-frame SDK get_end_pose() cost while a guide box is
                # being waited on; idle preview just renders detections.
                compute_pose = active_box_index is not None and not self._motion_active.is_set()
                try:
                    targets, vis = self.detect_targets(
                        active_box_index=active_box_index,
                        found_box_indices=found_box_indices,
                        status_text=status_text,
                        compute_pose=compute_pose,
                    )
                except Exception as exc:
                    LOG.warning("Preview detection failed: %s", exc)
                    targets, vis = [], None

                with self._frame_lock:
                    self._latest_targets = targets

                if self._preview_stop.is_set():
                    break

                if not self.no_preview and vis is not None:
                    try:
                        if not window_created:
                            cv2.namedWindow(PREVIEW_WINDOW_NAME, cv2.WINDOW_NORMAL)
                            window_created = True
                        cv2.imshow(PREVIEW_WINDOW_NAME, vis)
                        key = cv2.waitKey(30) & 0xFF
                        if not self._window_visible(PREVIEW_WINDOW_NAME):
                            LOG.info("Preview window closed by user")
                            self._mark_preview_closed()
                            break
                    except cv2.error as exc:
                        LOG.info("Preview window closed during shutdown: %s", exc)
                        self._mark_preview_closed()
                        break
                    if key == ord("q"):
                        self._mark_preview_closed()
                        break
                else:
                    time.sleep(0.03)
        finally:
            LOG.info("Preview thread exited")

    def move_to_observe_pose(self) -> bool:
        if self.client is None:
            return False
        self._motion_active.set()
        try:
            moved = False
            if self.grasp_config.observe_position and self.grasp_config.observe_orientation:
                LOG.info("Moving to observe pose: %s", fmt_xyz(self.grasp_config.observe_position))
                moved = bool(
                    self.client.move_end_pose(
                        self.grasp_config.observe_position,
                        self.grasp_config.observe_orientation,
                        blocking=True,
                    )
                )
            elif self.grasp_config.observe_joint_pose:
                LOG.info("Moving to observe joint pose")
                moved = bool(
                    self.client.move_joint(self.grasp_config.observe_joint_pose, blocking=True)
                )
            else:
                LOG.warning("observe_pose not configured; skip moving to observe pose")
                return False

            if not moved:
                return False
            return True
        finally:
            self._motion_active.clear()

    def detect_target(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        targets, vis = self.detect_targets()
        if not targets:
            return None, vis
        return targets[0]["pose"], vis

    def detect_targets(
        self,
        active_box_index: int | None = None,
        found_box_indices: set[int] | None = None,
        status_text: str | None = None,
        compute_pose: bool = True,
    ) -> tuple[list[dict[str, Any]], np.ndarray | None]:
        if self.camera is None:
            return [], None
        with self._camera_lock:
            frame = self.camera.get_bgr()
        if frame is None or frame.size == 0:
            return [], None

        detector_name = ""
        vis = frame.copy()
        rmats = []
        tvecs = []
        ids = None
        corners = []
        for name, detector in self.detectors:
            (
                candidate_vis,
                candidate_rmats,
                _rvecs,
                candidate_tvecs,
                candidate_ids,
                candidate_corners,
            ) = detector.detect(
                frame.copy(),
                putAxis=True,
            )
            if candidate_ids is not None and len(candidate_ids) > 0:
                detector_name = name
                vis = candidate_vis
                rmats = candidate_rmats
                tvecs = candidate_tvecs
                ids = candidate_ids
                corners = candidate_corners
                break
        if ids is None or len(ids) == 0:
            cv2.putText(vis, "no aruco", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            self._draw_reference_boxes(vis, active_box_index, found_box_indices, status_text)
            return [], vis

        detected_ids = [int(marker_id[0]) for marker_id in ids]
        ids_text = f"dict {detector_name} IDs: " + ", ".join(
            str(marker_id) for marker_id in detected_ids
        )
        cv2.putText(vis, ids_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        targets: list[dict[str, Any]] = []
        for idx, marker_id in enumerate(detected_ids):
            if marker_id == self.grasp_config.marker_id:
                corner = corners[idx][0]
                center = tuple(np.mean(corner, axis=0).astype(int))
                box_index = self._box_index_for_center(center, vis.shape)
                target_pose = None
                pos = None
                if compute_pose:
                    target_pose = self._target_pose_from_detection(rmats[idx], tvecs[idx])
                    pos = target_pose[:3, 3]
                cv2.putText(
                    vis,
                    f"ID:{self.grasp_config.marker_id} box:{box_index if box_index is not None else '-'}",
                    center,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 255, 0),
                    2,
                )
                targets.append(
                    {
                        "pose": target_pose,
                        "center": center,
                        "box_index": box_index,
                        "base_xyz": pos,
                    }
                )

        if not targets:
            cv2.putText(
                vis,
                f"target ID {self.grasp_config.marker_id} not found",
                (10, 65),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )
            self._draw_reference_boxes(vis, active_box_index, found_box_indices, status_text)
            return [], vis

        first_pos = targets[0].get("base_xyz")
        if first_pos is not None:
            cv2.putText(
                vis,
                f"first base xyz: {first_pos[0]:.3f}, {first_pos[1]:.3f}, {first_pos[2]:.3f}",
                (10, 65),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )
        else:
            cv2.putText(
                vis,
                "target detected",
                (10, 65),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )
        self._draw_reference_boxes(vis, active_box_index, found_box_indices, status_text)
        return targets, vis

    def _reference_box_bounds(
        self, image_shape: tuple[int, ...], box_index: int
    ) -> tuple[int, int, int, int]:
        height, width = image_shape[:2]
        box_w = max(70, int(width * 0.10))
        box_h = max(70, int(height * 0.13))
        spec = REFERENCE_BOXES[box_index]
        cx = int(width * spec["anchor"][0])
        cy = int(height * spec["anchor"][1])
        x1 = max(0, cx - box_w // 2)
        y1 = max(0, cy - box_h // 2)
        x2 = min(width - 1, cx + box_w // 2)
        y2 = min(height - 1, cy + box_h // 2)
        return x1, y1, x2, y2

    def _box_index_for_center(
        self, center: tuple[int, int], image_shape: tuple[int, ...]
    ) -> int | None:
        x, y = center
        for spec in REFERENCE_BOXES:
            x1, y1, x2, y2 = self._reference_box_bounds(image_shape, int(spec["index"]))
            if x1 <= x <= x2 and y1 <= y <= y2:
                return int(spec["index"])
        return None

    def _draw_reference_boxes(
        self,
        image: np.ndarray,
        active_box_index: int | None = None,
        found_box_indices: set[int] | None = None,
        status_text: str | None = None,
    ) -> None:
        height = image.shape[0]
        font = cv2.FONT_HERSHEY_SIMPLEX
        found_box_indices = found_box_indices or set()

        for spec in REFERENCE_BOXES:
            index = int(spec["index"])
            x1, y1, x2, y2 = self._reference_box_bounds(image.shape, index)
            color = (255, 255, 0)
            thickness = 2
            if index in found_box_indices:
                color = (0, 220, 0)
            if active_box_index == index:
                color = (0, 165, 255)
                thickness = 3

            cv2.rectangle(image, (x1, y1), (x2, y2), color, thickness)
            label = f"{index} {str(spec['name']).replace('_', ' ')}"
            cv2.putText(image, label, (x1, max(18, y1 - 8)), font, 0.55, color, 2)

            base_xyz = spec.get("base_xyz")
            if base_xyz is not None:
                text = f"base xyz {base_xyz[0]:.3f} {base_xyz[1]:.3f} {base_xyz[2]:.3f}"
                cv2.putText(
                    image, text, (x1, min(height - 8, y2 + 20)), font, 0.5, (255, 255, 0), 2
                )
        if status_text:
            cv2.putText(
                image,
                status_text,
                (10, height - 16),
                font,
                0.65,
                (0, 255, 255),
                2,
            )

    def _target_pose_from_detection(
        self, r_marker_to_cam: np.ndarray, t_marker_to_cam: np.ndarray
    ) -> np.ndarray:
        if self.client is None:
            raise RuntimeError("SDK is not connected")

        # OpenCV solvePnP returns marker -> camera: X_cam = R * X_marker + t.
        t_cam_marker = np.eye(4, dtype=np.float64)
        t_cam_marker[:3, :3] = r_marker_to_cam
        t_cam_marker[:3, 3] = np.asarray(t_marker_to_cam, dtype=np.float64).reshape(3)

        # The calibration file stores the camera -> end transform.
        t_end_marker = self.t_cam_to_end @ t_cam_marker

        end_pose = self.client.get_end_pose()
        if end_pose is None:
            raise RuntimeError("Cannot get current end pose from SDK")
        end_pos, end_quat = end_pose
        t_base_end = np.eye(4, dtype=np.float64)
        t_base_end[:3, :3] = R.from_quat(end_quat).as_matrix()
        t_base_end[:3, 3] = np.asarray(end_pos, dtype=np.float64)

        marker_offset = np.array(
            [0.0, 0.0, -self.grasp_config.grasp_offset_z, 1.0], dtype=np.float64
        )
        target_in_end = t_end_marker @ marker_offset

        t_end_target = np.eye(4, dtype=np.float64)
        t_end_target[:3, 3] = target_in_end[:3]
        t_base_target = t_base_end @ t_end_target

        t_base_target[0, 3] += self.grasp_config.x_offset
        t_base_target[1, 3] += self.grasp_config.y_offset
        t_base_target[2, 3] += self.grasp_config.z_offset
        return t_base_target

    def _make_grasp_poses(self, target_pose: np.ndarray) -> dict[str, np.ndarray]:
        if self.client is None:
            raise RuntimeError("SDK is not connected")

        orientation = self.grasp_config.observe_orientation
        if orientation is None:
            orientation = R.from_matrix(target_pose[:3, :3]).as_quat().tolist()

        # Keep the former pre-grasp position as the actual manual grasp point.
        grasp_pose = target_pose.copy()
        grasp_pose[:3, :3] = R.from_quat(orientation).as_matrix()
        grasp_pose[2, 3] += self.grasp_config.grasp_offset_z

        pre_grasp_pose = grasp_pose.copy()
        pre_grasp_pose[2, 3] += self.grasp_config.approach_height

        place_pose = grasp_pose.copy()
        place_pose[0, 3] += self.grasp_config.place_x
        place_pose[1, 3] += self.grasp_config.place_y
        pre_place_pose = place_pose.copy()
        pre_place_pose[2, 3] += self.grasp_config.approach_height

        return {
            "grasp": grasp_pose,
            "pre_grasp": pre_grasp_pose,
            "place": place_pose,
            "pre_place": pre_place_pose,
        }

    def execute_grasp(self, target_pose: np.ndarray, manual_steps: bool = True) -> bool:
        if self.client is None:
            return False
        self._motion_active.set()
        try:
            return self._execute_grasp_motion(target_pose, manual_steps=manual_steps)
        finally:
            self._motion_active.clear()

    def _execute_grasp_motion(self, target_pose: np.ndarray, manual_steps: bool = True) -> bool:
        if self.client is None:
            return False

        poses = self._make_grasp_poses(target_pose)
        grasp_pose = poses["grasp"]
        pre_grasp_pose = poses["pre_grasp"]
        place_pose = poses["place"]
        pre_place_pose = poses["pre_place"]

        LOG.info("Grasp pose: %s", fmt_xyz(grasp_pose[:3, 3]))
        LOG.info("Pre-grasp pose: %s", fmt_xyz(pre_grasp_pose[:3, 3]))
        LOG.info("Place pose: %s", fmt_xyz(place_pose[:3, 3]))
        LOG.info("Descent from pre-grasp to grasp: %.3fm", self.grasp_config.approach_height)

        steps: list[tuple[str, Any, bool]] = [
            ("move to pre-grasp", lambda: self._move_pose(pre_grasp_pose), False),
            ("move down to grasp", lambda: self._move_pose(grasp_pose), True),
            (
                "close gripper",
                self._close_gripper,
                True,
            ),
            ("lift back to pre-grasp", lambda: self._move_pose(pre_grasp_pose), True),
            ("move to pre-place", lambda: self._move_pose(pre_place_pose), True),
            ("move down to place", lambda: self._move_pose(place_pose), True),
            (
                "open gripper to release",
                self._open_gripper,
                True,
            ),
            ("lift from place", lambda: self._move_pose(pre_place_pose), True),
        ]

        for name, action, wait_before in steps:
            if manual_steps and wait_before and not self._wait_continue(name):
                LOG.info("Manual grasp aborted before step: %s", name)
                self.move_to_observe_pose()
                return False
            LOG.info("Step: %s", name)
            if not action():
                LOG.error("Step failed: %s", name)
                self.move_to_observe_pose()
                return False
            time.sleep(0.5)

        self.move_to_observe_pose()
        return True

    def run_guided_auto_grasp(self) -> tuple[int, int]:
        """Guide one image region at a time, then grasp in order 0-4."""
        LOG.info("Moving to observe pose before guided grasp")
        self.move_to_observe_pose()

        successes = 0
        attempts = 0
        for box_index in range(REFERENCE_BOX_COUNT):
            print(
                f"\n请将带 ArUco ID={self.grasp_config.marker_id} 的方块放到编号 {box_index} "
                "引导框内。画面稳定识别后，终端会提示确认抓取。"
            )
            self.move_to_observe_pose()
            target = self.wait_for_reference_target(box_index)
            if target is None:
                LOG.warning("Abort before guide box %d", box_index)
                break

            pos = target["base_xyz"]
            answer = (
                input(
                    f"已稳定识别位置 {box_index}，base xyz="
                    f"({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})，"
                    "确认开始抓取? (Y/q，默认 Y): "
                )
                .strip()
                .lower()
            )
            if answer in {"q", "quit", "n", "no"}:
                LOG.info("Guided auto grasp cancelled before guide box %d", box_index)
                break

            self.update_preview_state(
                active_box_index=box_index,
                found_box_indices=set(range(box_index)),
                status_text=f"Grasping box {box_index}",
            )
            attempts += 1
            ok = self.execute_grasp(target["pose"], manual_steps=False)
            if ok:
                successes += 1
            LOG.info(
                "Guide box %d result: %s (%d/%d success)",
                box_index,
                "success" if ok else "failed",
                successes,
                attempts,
            )

        rate = (successes / attempts * 100.0) if attempts else 0.0
        LOG.info(
            "Guided auto grasp finished: success=%d, attempts=%d, success_rate=%.1f%%",
            successes,
            attempts,
            rate,
        )
        return successes, attempts

    def wait_for_reference_target(self, box_index: int) -> dict[str, Any] | None:
        stable_count = 0
        latest_target: dict[str, Any] | None = None
        completed = set(range(box_index))
        last_log = 0.0
        self.update_preview_state(
            active_box_index=box_index,
            found_box_indices=completed,
            status_text=f"Grasp box {box_index}: waiting for target in guide box {box_index}",
        )

        while True:
            if self._preview_quit.is_set():
                return None
            if self._motion_active.is_set():
                time.sleep(0.05)
                continue
            targets = self.latest_targets()
            target = self._target_for_reference_box(targets, box_index)
            if target is not None:
                latest_target = target
                stable_count += 1
            else:
                latest_target = None
                stable_count = 0

            if latest_target is not None and stable_count >= REFERENCE_STABLE_FRAMES:
                return latest_target

            now = time.time()
            if now - last_log > 2.0:
                LOG.info("Waiting for guide box %d target", box_index)
                last_log = now
            time.sleep(0.03)

    def _target_for_reference_box(
        self, targets: list[dict[str, Any]], box_index: int
    ) -> dict[str, Any] | None:
        for target in targets:
            if target.get("box_index") == box_index and target.get("pose") is not None:
                return target
        return None

    def _show_preview(self, vis: np.ndarray | None, delay_ms: int = 1) -> int:
        if self.no_preview or vis is None:
            return -1
        cv2.imshow(PREVIEW_WINDOW_NAME, vis)
        key = cv2.waitKey(delay_ms) & 0xFF
        if not self._window_visible(PREVIEW_WINDOW_NAME):
            self._mark_preview_closed()
            return ord("q")
        return key

    def manual_move_to_pre_grasp(self, target_pose: np.ndarray) -> dict[str, np.ndarray] | None:
        base_poses = self._make_grasp_poses(target_pose)

        # Manual mode treats the automatic grasp pose as the default close point:
        # g -> close_point, optional d -> descend to grasp, c -> close here,
        # l -> lift higher, p -> return to close/place height and open.
        close_pose = base_poses["grasp"].copy()
        descend_pose = close_pose.copy()
        descend_pose[2, 3] -= self.grasp_config.approach_height
        lift_pose = close_pose.copy()
        lift_pose[2, 3] += self.grasp_config.approach_height
        place_pose = close_pose.copy()
        place_pose[0, 3] += self.grasp_config.place_x
        place_pose[1, 3] += self.grasp_config.place_y

        poses = {
            "close": close_pose,
            "descend": descend_pose,
            "lift": lift_pose,
            "place": place_pose,
        }

        LOG.info("Manual close pose (g target): %s", fmt_xyz(poses["close"][:3, 3]))
        LOG.info("Manual descend/grasp pose: %s", fmt_xyz(poses["descend"][:3, 3]))
        LOG.info("Manual lift pose: %s", fmt_xyz(poses["lift"][:3, 3]))
        LOG.info("Manual place pose: %s", fmt_xyz(poses["place"][:3, 3]))
        LOG.info(
            "g: move to close pose, d: descend to grasp, c: close here, l: lift higher, p: place"
        )
        if not self._move_pose(poses["close"]):
            LOG.error("Failed to move to manual close pose")
            return None
        return poses

    def manual_descend_to_grasp(self, poses: dict[str, np.ndarray] | None) -> bool:
        if poses is None:
            LOG.warning("Press g first to build and move to a grasp target")
            return False
        LOG.info("Descending to optional grasp pose")
        return self._move_pose(poses["descend"])

    def manual_close_at_grasp(self, poses: dict[str, np.ndarray] | None) -> bool:
        if poses is None:
            LOG.warning("Press g first to build and move to a grasp target")
            return False
        LOG.info("Closing gripper, lifting, placing, and returning to observe pose")
        if not self._close_gripper():
            return False
        if not self.manual_lift(poses):
            return False
        if not self.manual_place(poses):
            return False
        self.move_to_observe_pose()
        return True

    def manual_lift(self, poses: dict[str, np.ndarray] | None) -> bool:
        if poses is None:
            LOG.warning("Press g first to build and move to a grasp target")
            return False
        LOG.info("Lifting higher")
        return self._move_pose(poses["lift"])

    def manual_place(self, poses: dict[str, np.ndarray] | None) -> bool:
        if poses is None:
            LOG.warning("Press g first to build and move to a grasp target")
            return False
        LOG.info("Placing at %s", fmt_xyz(poses["place"][:3, 3]))
        if not self._move_pose(poses["place"]):
            return False
        if not self._open_gripper():
            return False
        return True

    def return_zero(self) -> bool:
        if self.client is None:
            return False
        LOG.info("Returning arm to joint zero slowly before exit")
        try:
            dof = int(getattr(self.client, "arm_dof", getattr(self.client, "dof", 7)))
            return bool(self.client.move_joint([0.0] * dof, blocking=True))
        except Exception as exc:
            LOG.error("Return zero failed: %s", exc)
            return False

    def _wait_continue(self, step_name: str) -> bool:
        prompt = f"Next step '{step_name}': press n/space/enter to continue, q to abort"
        LOG.info(prompt)
        if self.no_preview:
            answer = input(prompt + " > ").strip().lower()
            return answer in ("", "n", "next", "y", "yes")

        while True:
            key = cv2.waitKey(0) & 0xFF
            if key in (ord("n"), ord(" "), 13, 10):
                return True
            if key == ord("q"):
                return False

    def _move_pose(self, pose: np.ndarray) -> bool:
        if self.client is None:
            return False
        position = pose[:3, 3].tolist()
        quaternion = R.from_matrix(pose[:3, :3]).as_quat().tolist()
        return bool(self.client.move_end_pose(position, quaternion, blocking=True))

    def _move_gripper(self, position: float, action_name: str = "move") -> bool:
        if self.client is None:
            return False
        eef_type = self.grasp_config.end_effector_type
        open_limit = gripper_open_position_for(eef_type)
        if open_limit is None:
            if (eef_type or "").strip().lower() == "none":
                LOG.info("End effector is none; skip gripper command")
                return True
            open_limit = float(self.grasp_config.gripper_open_width_m)
            LOG.warning(
                "Unsupported end_effector_type=%r; using configured gripper_open_width %.3f",
                eef_type,
                open_limit,
            )
        position = max(0.0, min(open_limit, float(position)))
        if (
            self._last_gripper_position_m is not None
            and abs(self._last_gripper_position_m - position) < 1e-4
        ):
            LOG.info("Skip duplicate gripper %s command at %.3f", action_name, position)
            return True
        LOG.info("Gripper %s to %.3f", action_name, position)
        ok = bool(self.client.move_eef(position=position))
        if ok:
            self._last_gripper_position_m = position
        time.sleep(1.0)
        return ok

    def _close_gripper(self) -> bool:
        close_pos = float(self.grasp_config.gripper_close_width_m)
        return self._move_gripper(close_pos, action_name="close")

    def _open_gripper(self) -> bool:
        eef_type = self.grasp_config.end_effector_type
        open_pos = gripper_open_position_for(eef_type)
        if open_pos is None:
            if (eef_type or "").strip().lower() == "none":
                LOG.info("End effector is none; skip open gripper")
                return True
            open_pos = float(self.grasp_config.gripper_open_width_m)
            LOG.warning(
                "Unsupported end_effector_type=%r; using configured open width %.3f",
                eef_type,
                open_pos,
            )
        return self._move_gripper(open_pos, action_name="open")


def load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(path)
    with path.open(encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return data


def load_grasp_config(path: Path) -> GraspConfig:
    data = load_yaml(path)
    values = data.get("grasp_demo", {})
    if not isinstance(values, dict):
        raise ValueError(f"{path}: grasp_demo must be a mapping")

    observe_pose = values.get("observe_pose")
    observe_position = None
    observe_orientation = None
    if observe_pose and len(observe_pose) >= 2:
        observe_position = [float(v) for v in observe_pose[0]]
        observe_orientation = [float(v) for v in observe_pose[1]]
    observe_joint_pose = _joint_pose_from_raw(values.get("observe_joint_pose"), None)

    return GraspConfig(
        marker_size_m=float(values.get("aruco_marker_size", 0.04)),
        gripper_close_width_m=float(
            values.get(
                "gripper_close_width",
                values.get("gripper_close_size", 0.035),
            )
        ),
        gripper_open_width_m=float(values.get("gripper_open_width", 0.095)),
        end_effector_type=str(values.get("end_effector_type", "")).strip() or None,
        marker_id=int(values.get("aruco_marker_id", 0)),
        x_offset=float(values.get("x_offset", 0.0)),
        y_offset=float(values.get("y_offset", 0.0)),
        z_offset=float(values.get("z_offset", 0.0)),
        place_x=float(values.get("place_x", 0.0)),
        place_y=float(values.get("place_y", 0.0)),
        observe_position=observe_position,
        observe_orientation=observe_orientation,
        observe_joint_pose=observe_joint_pose,
        grasp_offset_z=float(values.get("grasp_offset_z", 0.05)),
        approach_height=float(values.get("approach_height", 0.05)),
        grasp_count=int(values.get("grasp_count", 1)),
    )


def fill_default_observe_joint_pose(
    connection_data: dict[str, Any], grasp_config: GraspConfig
) -> None:
    if grasp_config.observe_joint_pose is not None:
        return
    product = product_from_config(connection_data)
    grasp_demo = connection_data.get("grasp_demo")
    if isinstance(grasp_demo, dict):
        pose = _joint_pose_from_raw(grasp_demo.get("observe_joint_pose"), product)
        if pose is not None:
            grasp_config.observe_joint_pose = pose
            return

    hand_in_eye = (connection_data.get("extrinsic") or {}).get("hand_in_eye") or {}
    if isinstance(hand_in_eye, dict):
        pose = _joint_pose_from_raw(hand_in_eye.get("init_joint_pose"), product)
        if pose is not None:
            grasp_config.observe_joint_pose = pose


def fill_default_end_effector_type(
    connection_data: dict[str, Any], grasp_config: GraspConfig
) -> None:
    if grasp_config.end_effector_type:
        return

    grasp_demo = connection_data.get("grasp_demo")
    if isinstance(grasp_demo, dict):
        eef_type = str(grasp_demo.get("end_effector_type", "")).strip()
        if eef_type:
            grasp_config.end_effector_type = eef_type
            return

    eef_type = str(connection_data.get("end_effector_type", "")).strip()
    if eef_type:
        grasp_config.end_effector_type = eef_type
        return

    product = product_from_config(connection_data)
    grasp_config.end_effector_type = _DEFAULT_EEF_BY_PRODUCT.get(product)


def _joint_pose_from_raw(raw: Any, product: ProductName | None) -> list[float] | None:
    if raw is None:
        return None
    if isinstance(raw, dict):
        if product is None:
            return None
        raw = raw.get(product)
        if raw is None:
            return None
    if not isinstance(raw, (list, tuple)):
        return None
    return [float(v) for v in raw]


def load_camera_runtime_config(
    connection_data: dict[str, Any], camera_position: str
) -> CameraRuntimeConfig:
    cameras = connection_data.get("cameras", {})
    camera_data = cameras.get(camera_position, {})
    if not isinstance(camera_data, dict):
        camera_data = {}
    if not camera_data and isinstance(connection_data.get("camera"), dict):
        camera_data = connection_data["camera"]
    if not isinstance(camera_data, dict):
        raise ValueError(f"Invalid camera config for position {camera_position!r}")
    return CameraRuntimeConfig(
        enabled=bool(camera_data.get("enabled", False)),
        camera_type=str(
            camera_data.get("type", camera_data.get("camera_source", DEFAULT_CAMERA_TYPE))
        ).upper(),
        rgb_resolution=str(camera_data.get("rgb_resolution", DEFAULT_RGB_RESOLUTION)),
        serial=str(camera_data.get("serial", "")),
        usb_device_id=int(camera_data.get("usb_device_id", 0)),
    )


def apply_cli_overrides(
    connection_data: dict[str, Any],
    camera_config: CameraRuntimeConfig,
    grasp_config: GraspConfig,
    args: argparse.Namespace,
) -> None:
    arm_data = connection_data.setdefault("arm", {})
    if not isinstance(arm_data, dict):
        arm_data = {}
        connection_data["arm"] = arm_data

    if args.product:
        arm_data["product"] = args.product
    product = product_from_config(connection_data)
    product_data = arm_data.setdefault(product, {})
    if not isinstance(product_data, dict):
        product_data = {}
        arm_data[product] = product_data
    if args.sdk_host:
        product_data["host"] = args.sdk_host
    if args.sdk_port is not None:
        product_data["port"] = args.sdk_port

    if args.camera_type:
        camera_config.camera_type = args.camera_type
    if args.rgb_resolution:
        camera_config.rgb_resolution = args.rgb_resolution
    if args.camera_serial:
        camera_config.serial = args.camera_serial
    if args.usb_device_id is not None:
        camera_config.usb_device_id = args.usb_device_id

    if args.marker_id is not None:
        grasp_config.marker_id = args.marker_id
    if args.marker_size is not None:
        grasp_config.marker_size_m = args.marker_size
    if args.grasp_count is not None:
        grasp_config.grasp_count = args.grasp_count
    if args.gripper_close_width is not None:
        grasp_config.gripper_close_width_m = args.gripper_close_width
    if args.gripper_open_width is not None:
        grasp_config.gripper_open_width_m = args.gripper_open_width
    if args.approach_height is not None:
        grasp_config.approach_height = args.approach_height
    if args.grasp_offset_z is not None:
        grasp_config.grasp_offset_z = args.grasp_offset_z
    if args.x_offset is not None:
        grasp_config.x_offset = args.x_offset
    if args.y_offset is not None:
        grasp_config.y_offset = args.y_offset
    if args.z_offset is not None:
        grasp_config.z_offset = args.z_offset
    if args.place_x is not None:
        grasp_config.place_x = args.place_x
    if args.place_y is not None:
        grasp_config.place_y = args.place_y


def load_camera_params(
    camera_params_path: Path,
    camera_config: CameraRuntimeConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    data = load_yaml(camera_params_path)
    camera_type = camera_config.camera_type.upper()
    width, height, _fps = camera_config.width_height_fps
    resolution_key = f"{width}x{height}"

    if camera_type == "REALSENSE":
        section_name = "Realsense"
    elif camera_type == "USB":
        section_name = "UsbCam"
    elif camera_type == "ORBBEC":
        section_name = "Orbbec"
    else:
        raise ValueError(f"Unsupported camera type for camera params: {camera_config.camera_type}")

    params = None
    section = data.get(section_name)
    if isinstance(section, dict):
        params = section.get(resolution_key)
        if params is None and "profile" in section:
            params = section

    # Hand-eye calibration result files use:
    # camera: {type, resolution, profile, intrinsics, distortion, extrinsics}
    if params is None and isinstance(data.get("camera"), dict):
        params = data["camera"]

    if not isinstance(params, dict):
        raise ValueError(
            f"{camera_params_path} must contain either {section_name}/{resolution_key} "
            "or a top-level camera section"
        )

    profile = params.get("profile")
    if profile and (int(profile[0]) != width or int(profile[1]) != height):
        raise ValueError(
            f"camera params profile {profile[:2]} does not match runtime resolution {resolution_key}"
        )

    intrinsic = params.get("intrinsic", params.get("intrinsics"))
    if intrinsic is None:
        raise ValueError(f"{camera_params_path} missing intrinsic/intrinsics")
    camera_matrix = np.asarray(intrinsic, dtype=np.float64)
    distortion = params["distortion"]
    if len(distortion) == 1 and isinstance(distortion[0], list):
        distortion = distortion[0]
    dist_coeffs = np.asarray(distortion, dtype=np.float64)

    extrinsics = params["extrinsics"]
    if isinstance(extrinsics, dict):
        r_cam_to_end = np.asarray(extrinsics["R_cam2end"], dtype=np.float64)
        t_cam_to_end = np.asarray(extrinsics["t_cam2end"], dtype=np.float64).reshape(3)
        t_matrix = np.eye(4, dtype=np.float64)
        t_matrix[:3, :3] = r_cam_to_end
        t_matrix[:3, 3] = t_cam_to_end
    else:
        t_matrix = np.asarray(extrinsics, dtype=np.float64)

    if camera_matrix.shape != (3, 3):
        raise ValueError("intrinsic must be 3x3")
    if dist_coeffs.shape[0] != 5:
        raise ValueError("distortion must contain 5 values")
    if t_matrix.shape != (4, 4):
        raise ValueError("extrinsics must be 4x4")
    return camera_matrix, dist_coeffs, t_matrix


def fmt_xyz(values: Any) -> str:
    arr = np.asarray(values, dtype=float).reshape(3)
    return f"({arr[0]:.3f}, {arr[1]:.3f}, {arr[2]:.3f})"


def aruco_dict_from_name(name: str) -> str:
    key = name.strip().lower()
    if key == "auto":
        return key
    if key not in ARUCO_DICTS:
        raise argparse.ArgumentTypeError(f"Unsupported ArUco dictionary: {name}")
    return key


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Standalone Airbot ArUco block grasp demo")
    parser.add_argument(
        "--connection-config", type=Path, default=PROJECT_ROOT / "config" / "calib_config.yaml"
    )
    parser.add_argument(
        "--grasp-config", type=Path, default=PROJECT_ROOT / "config" / "calib_config.yaml"
    )
    parser.add_argument("--camera-params", type=Path, required=True)
    parser.add_argument(
        "--camera-position", choices=["hand", "head", "out_of_hand"], default="hand"
    )
    parser.add_argument("--camera-type", choices=["REALSENSE", "USB", "ORBBEC"], default=None)
    parser.add_argument(
        "--rgb-resolution", default=None, help="Override camera resolution, e.g. 1280,720,30"
    )
    parser.add_argument("--camera-serial", default=None)
    parser.add_argument("--usb-device-id", type=int, default=None)
    parser.add_argument("--sdk-host", default=None)
    parser.add_argument("--sdk-port", type=int, default=None)
    parser.add_argument("--product", choices=list(PRODUCT_CHOICES), default=None)
    parser.add_argument("--aruco-dict", type=aruco_dict_from_name, default=DEFAULT_ARUCO_DICT)
    parser.add_argument("--marker-id", type=int, default=None)
    parser.add_argument("--marker-size", type=float, default=None, help="Marker size in meters")
    parser.add_argument("--grasp-count", type=int, default=None)
    parser.add_argument(
        "--gripper-close-width", type=float, default=None, help="Gripper close width in meters"
    )
    parser.add_argument(
        "--gripper-open-width", type=float, default=None, help="Gripper open width in meters"
    )
    parser.add_argument(
        "--approach-height", type=float, default=None, help="Manual d descent distance in meters"
    )
    parser.add_argument(
        "--grasp-offset-z",
        type=float,
        default=None,
        help="Marker-frame Z offset used to build target pose",
    )
    parser.add_argument(
        "--x-offset", type=float, default=None, help="Base-frame X compensation in meters"
    )
    parser.add_argument(
        "--y-offset", type=float, default=None, help="Base-frame Y compensation in meters"
    )
    parser.add_argument(
        "--z-offset", type=float, default=None, help="Base-frame Z compensation in meters"
    )
    parser.add_argument(
        "--place-x", type=float, default=None, help="Place X offset from grasp point in meters"
    )
    parser.add_argument(
        "--place-y", type=float, default=None, help="Place Y offset from grasp point in meters"
    )
    parser.add_argument(
        "--auto-grasp", action="store_true", help="Grasp automatically once the marker is detected"
    )
    parser.add_argument(
        "--auto-steps",
        action="store_true",
        help="Run all grasp steps without per-step key confirmation",
    )
    parser.add_argument(
        "--no-preview", action="store_true", help="Do not show the OpenCV preview window"
    )
    return parser.parse_args()


def _configure_logging() -> None:
    if logging.getLogger().handlers:
        return
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s", datefmt="%H:%M:%S"
    )


def run_with_args(args: argparse.Namespace) -> int:
    _configure_logging()
    _configure_qt_font_dir()

    grasper = StandaloneBlockGrasper(
        connection_config_path=args.connection_config,
        grasp_config_path=args.grasp_config,
        camera_params_path=args.camera_params,
        camera_position=args.camera_position,
        args=args,
    )

    try:
        grasper.open()
        if args.auto_grasp:
            grasper.start_preview()
        grasper.move_to_observe_pose()
        if args.auto_grasp:
            successes, attempts = grasper.run_guided_auto_grasp()
            grasper.stop_preview()
            if attempts:
                rate = successes / attempts * 100.0
                print(f"\n抓取测试完成: 成功 {successes}/{attempts}，成功率 {rate:.1f}%")
                return 0
            return 130

        LOG.info("Ready. Press 'g' to grasp, 'q' to quit.")

        grasped = 0
        latest_target = None
        manual_poses = None
        standalone_window_created = False
        while True:
            target_pose, vis = grasper.detect_target()
            if target_pose is not None:
                latest_target = target_pose

            if not args.no_preview and vis is not None:
                if not standalone_window_created:
                    cv2.namedWindow(STANDALONE_WINDOW_NAME, cv2.WINDOW_NORMAL)
                    standalone_window_created = True
                cv2.imshow(STANDALONE_WINDOW_NAME, vis)

            key = cv2.waitKey(30 if not args.no_preview else 30) & 0xFF
            if (
                standalone_window_created
                and not args.no_preview
                and not StandaloneBlockGrasper._window_visible(STANDALONE_WINDOW_NAME)
            ):
                grasper.return_zero()
                break
            if key == ord("q"):
                grasper.return_zero()
                break

            if latest_target is not None and args.auto_grasp:
                ok = grasper.execute_grasp(latest_target, manual_steps=not args.auto_steps)
                grasped += 1 if ok else 0
                latest_target = None
                if args.auto_grasp and grasped >= grasper.grasp_config.grasp_count:
                    break
                LOG.info("Ready. Press 'g' to grasp again, 'q' to quit.")
                continue

            if key == ord("g"):
                if latest_target is None:
                    LOG.warning("No target detected; cannot move to pre-grasp")
                    continue
                manual_poses = grasper.manual_move_to_pre_grasp(latest_target)
                LOG.info(
                    "Manual keys: d optional descend, c close+lift+place, l/p debug, q zero+quit"
                )
            elif key == ord("d"):
                grasper.manual_descend_to_grasp(manual_poses)
            elif key == ord("c"):
                if grasper.manual_close_at_grasp(manual_poses):
                    manual_poses = None
                    latest_target = None
                    LOG.info("Done. Press g for next target, q to zero+quit.")
            elif key == ord("l"):
                grasper.manual_lift(manual_poses)
            elif key == ord("p"):
                if grasper.manual_place(manual_poses):
                    grasper.move_to_observe_pose()
                    manual_poses = None
                    latest_target = None
                    LOG.info("Placed. Press g for next target, q to quit.")

        return 0
    except KeyboardInterrupt:
        LOG.info("Interrupted by user")
        grasper.return_zero()
        return 130
    finally:
        grasper.close()


def main() -> int:
    args = parse_args()
    return run_with_args(args)


if __name__ == "__main__":
    raise SystemExit(main())
