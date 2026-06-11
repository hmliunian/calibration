"""
CLI 主入口

- :func:`main` —— argparse 子命令分发（``intrinsic`` / ``extrinsic`` / ``report``）
- :func:`interactive_mode` —— 无子命令时的交互菜单
"""

from __future__ import annotations

import argparse

from airbot_calib import __version__
from airbot_calib.arm import (
    PRODUCT_CHOICES,
    ProductName,
    get_current_product,
    set_current_product,
)
from airbot_calib.utils.resource_path import (
    clear_session,
    get_current_session,
)

from .config import _config_default_product, _resolve_arm_endpoint, load_config, set_config_path
from .menu import (
    _prompt_arm_endpoint_until_tested,
    _prompt_product_selection,
    print_banner,
    print_menu,
)
from .prompts import (
    _prompt_grasp_test_selection,
    _prompt_hand_in_eye_workflow_selection,
    _prompt_intrinsic_workflow_selection,
)
from .steps import (
    step1_calibrate_intrinsic,
    step2_calibrate_hand_in_eye,
    step3_calibrate_hand_out_eye,
    step4_grasp_test,
    step5_generate_report,
)


def interactive_mode() -> None:
    """交互式模式"""
    print_banner()

    # 启动时先选机械臂产品（默认从 YAML 读取）
    config = load_config()
    default_product = _config_default_product(config)

    def _select_product_with_connection(default: ProductName) -> ProductName:
        selected_product = _prompt_product_selection(default=default)
        default_host, default_port = _resolve_arm_endpoint(
            config,
            selected_product,
            prefer_context=False,
        )
        _prompt_arm_endpoint_until_tested(selected_product, default_host, default_port)
        return selected_product

    _select_product_with_connection(default_product)

    while True:
        product = get_current_product()

        current_session = get_current_session()
        if current_session:
            print(f"\n📁 当前会话: {current_session.name}")
        else:
            print("\n📁 当前会话: 未选择")

        print_menu(product)

        try:
            choice = input("请选择操作: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n\n再见！")
            break

        if choice == "0":
            print("\n再见！")
            break
        elif choice == "1":
            selected = _prompt_intrinsic_workflow_selection()
            step1_calibrate_intrinsic(
                camera_type=selected["camera_type"],
                camera_source=selected["camera_source"],
                resolution=selected["resolution"],
                capture_mode=selected["capture_mode"],
                usb_device_id=selected["usb_device_id"],
                product=product,
            )
        elif choice == "2":
            selected = _prompt_hand_in_eye_workflow_selection()
            step2_calibrate_hand_in_eye(
                camera_source=selected["camera_source"],
                resolution=selected["resolution"],
                capture_mode=selected["capture_mode"],
                usb_device_id=selected["usb_device_id"],
                usb_intrinsic_file=selected["usb_intrinsic_file"],
                realsense_intrinsic_file=selected["realsense_intrinsic_file"],
                skip_intrinsic_file_fallback=selected["skip_intrinsic_file_fallback"],
                marker_length=selected["marker_length"],
                product=product,
            )
        elif choice == "3":
            step3_calibrate_hand_out_eye(product=product)
        elif choice == "4":
            selected = _prompt_grasp_test_selection()
            step4_grasp_test(
                camera_params=selected["camera_params"],
                camera_position=selected["camera_position"],
                camera_type=selected["camera_type"],
                rgb_resolution=selected["rgb_resolution"],
                aruco_dict=selected["aruco_dict"],
                marker_id=selected["marker_id"],
                marker_size=selected["marker_size"],
                product=product,
            )
        elif choice == "5":
            step5_generate_report()
        elif choice == "6":
            # 切换产品时同时清当前会话目录，避免不同 DOF 数据混入同一 calib_*
            _select_product_with_connection(product or default_product)
            clear_session()
            print("✓ 已清除当前会话目录（切换产品后从新会话开始）")
        elif choice.lower() == "c":
            # 隐藏功能：清除当前会话
            clear_session()
            print("\n✓ 已清除当前会话")
        else:
            print("\n无效选择，请重试")

        input("\n按 Enter 继续...")


def main() -> None:
    """主入口函数"""
    parser = argparse.ArgumentParser(prog="airbot-calib", description="Airbot 相机标定工具")
    parser.add_argument("--version", "-v", action="version", version=f"%(prog)s {__version__}")
    parser.add_argument(
        "--config",
        "-c",
        default=None,
        help="配置文件路径；不指定时使用包内默认配置",
    )

    def _add_product_arg(p: argparse.ArgumentParser) -> None:
        p.add_argument(
            "--product",
            choices=list(PRODUCT_CHOICES),
            default=None,
            help="机械臂产品（默认从配置 arm.product 读取，缺失则 airbot_play）",
        )

    subparsers = parser.add_subparsers(dest="command", help="可用命令")

    intrinsic_parser = subparsers.add_parser("intrinsic", help="相机内参标定")
    _add_product_arg(intrinsic_parser)
    intrinsic_parser.add_argument(
        "--camera-type",
        choices=["hand", "out_of_hand"],
        default="hand",
        help=("内参结果分类：hand=臂载相机，out_of_hand=环境相机" "（对应 intrinsic_hand / intrinsic_out_of_hand）"),
    )
    intrinsic_parser.add_argument(
        "--camera-source",
        choices=["usb", "realsense", "orbbec"],
        default="realsense",
        help="相机来源",
    )
    intrinsic_parser.add_argument(
        "--resolution", choices=["480p", "720p"], default="720p", help="采集分辨率"
    )
    intrinsic_parser.add_argument(
        "--capture-mode", choices=["auto", "manual"], default="auto", help="图像采集模式"
    )
    intrinsic_parser.add_argument("--usb-device-id", type=int, default=0, help="USB 相机设备号")

    extrinsic_parser = subparsers.add_parser("extrinsic", help="相机外参标定（眼在手上）")
    _add_product_arg(extrinsic_parser)
    extrinsic_parser.add_argument(
        "--camera-source",
        choices=["usb", "realsense", "orbbec"],
        default="realsense",
        help="相机来源",
    )
    extrinsic_parser.add_argument(
        "--resolution", choices=["480p", "720p"], default="720p", help="采集分辨率"
    )
    extrinsic_parser.add_argument(
        "--capture-mode", choices=["auto", "manual"], default="auto", help="采样模式"
    )
    extrinsic_parser.add_argument("--usb-device-id", type=int, default=0, help="USB 相机设备号")
    extrinsic_parser.add_argument(
        "--usb-intrinsic-file", default=None, help="USB 相机内参文件路径（camera_params.txt）"
    )
    extrinsic_parser.add_argument(
        "--realsense-intrinsic-file",
        default=None,
        help=(
            "Realsense 内参文件路径（camera_params.txt）。" "未指定时自动尝试当前会话的 intrinsic_hand/camera_params.txt"
        ),
    )
    extrinsic_parser.add_argument(
        "--marker-length",
        type=float,
        default=None,
        help="ArUco 黑色 marker 边长（米），优先级高于配置；默认读取 config 中的 0.18254",
    )

    report_parser = subparsers.add_parser("report", help="生成标定报告")
    _add_product_arg(report_parser)

    args = parser.parse_args()
    set_config_path(args.config)

    cli_product = getattr(args, "product", None)
    if cli_product is not None:
        set_current_product(cli_product)

    if args.command is None:
        interactive_mode()
    elif args.command == "intrinsic":
        step1_calibrate_intrinsic(
            args,
            camera_type=args.camera_type,
            camera_source=args.camera_source,
            resolution=args.resolution,
            capture_mode=args.capture_mode,
            usb_device_id=args.usb_device_id,
            product=cli_product,
        )
    elif args.command == "extrinsic":
        step2_calibrate_hand_in_eye(
            args,
            camera_source=args.camera_source,
            resolution=args.resolution,
            capture_mode=args.capture_mode,
            usb_device_id=args.usb_device_id,
            usb_intrinsic_file=args.usb_intrinsic_file,
            realsense_intrinsic_file=args.realsense_intrinsic_file,
            marker_length=args.marker_length,
            product=cli_product,
        )
    elif args.command == "report":
        step5_generate_report(args)


if __name__ == "__main__":
    main()
