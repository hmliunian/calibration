"""
横幅 / 主菜单 / 产品选择 / 会话目录确认

只放与 CLI 顶层界面相关的展示与单选；
具体步骤的多字段问卷在 :mod:`prompts` 里。
"""

from __future__ import annotations

import importlib.metadata as importlib_metadata
import importlib.util
from pathlib import Path

from airbot_calib import __version__
from airbot_calib.arm import (
    PRODUCT_CHOICES,
    PRODUCT_LABELS,
    ProductName,
    create_arm_client,
    set_current_arm_endpoint,
    set_current_product,
)
from airbot_calib.utils.resource_path import (
    create_new_session,
    get_current_session,
)

# 内参向导里用于区分结果子目录；命名与外参「眼在手上/眼在手外」解耦，避免误导
_INTRINSIC_MOUNT_LABELS = {"hand": "臂载相机", "out_of_hand": "环境相机"}
_SDK_DISTRIBUTIONS = {
    "airbot_play": ("arm-sdk", "arm_sdk"),
    "airbot_p7": ("arm-p7-sdk", "arm_p7_sdk"),
}


def _split_ipv4_host(host: str) -> tuple[str | None, str | None]:
    """拆分 IPv4 地址，返回前三段前缀与最后一段。"""
    parts = host.strip().split(".")
    if len(parts) != 4:
        return None, None

    for part in parts:
        if not part.isdigit():
            return None, None
        octet = int(part)
        if not 0 <= octet <= 255:
            return None, None

    return ".".join(parts[:3]), parts[3]


def _format_host_prompt(default_host: str) -> str:
    """格式化 host 输入提示。"""
    prompt = f"  host/IP (默认 {default_host}"
    _, suffix = _split_ipv4_host(default_host)
    if suffix is not None:
        prompt += f"，可只输入最后三位如 {suffix}"
    return prompt + "): "


def _normalize_host_input(raw_host: str, default_host: str) -> str:
    """把用户输入的 host 规范化为可连接的完整地址。"""
    raw_host = raw_host.strip()
    if not raw_host:
        return default_host

    prefix, _ = _split_ipv4_host(default_host)
    if prefix is not None and raw_host.isdigit():
        suffix = int(raw_host)
        if 0 <= suffix <= 255:
            return f"{prefix}.{suffix}"
        raise ValueError("host/IP 最后一段必须在 0-255 之间")

    return raw_host


def print_banner() -> None:
    """打印程序横幅"""
    banner = """
╔════════════════════════════════════════════════════════════╗
║         Airbot 相机标定工具                                  ║
║                   v{version:^10s}                            ║
╚════════════════════════════════════════════════════════════╝
""".format(
        version=__version__
    )
    print(banner)


def print_menu(product: ProductName | None = None) -> None:
    """打印主菜单"""
    label = PRODUCT_LABELS[product] if product else "未选择"
    print(
        "\n╔════════════════════════════════════════════════════════════╗"
        f"\n║  当前产品: {label:<48s}║"
        "\n╠════════════════════════════════════════════════════════════╣"
        "\n║  [1] 相机内参标定                                          ║"
        "\n║  [2] 相机外参标定（眼在手上）                              ║"
        "\n║  [3] 相机外参标定（眼在手外）                              ║"
        "\n║  [4] 抓取测试                                              ║"
        "\n║  [5] 生成标定报告                                          ║"
        "\n║  [6] 切换机械臂产品                                        ║"
        "\n║  [0] 退出                                                  ║"
        "\n╚════════════════════════════════════════════════════════════╝"
    )


def _prompt_product_selection(default: ProductName = "airbot_play") -> ProductName:
    """交互式选择机械臂产品，回写到 arm_context 全局。"""
    print("\n请选择机械臂产品:")
    for idx, name in enumerate(PRODUCT_CHOICES, start=1):
        marker = " (默认)" if name == default else ""
        print(f"  [{idx}] {PRODUCT_LABELS[name]}{marker}")
    raw = input(
        f"请选择 (1-{len(PRODUCT_CHOICES)}, 默认 {PRODUCT_CHOICES.index(default) + 1}): "
    ).strip()
    if not raw:
        chosen: ProductName = default
    else:
        try:
            idx = int(raw) - 1
            chosen = PRODUCT_CHOICES[idx] if 0 <= idx < len(PRODUCT_CHOICES) else default
        except ValueError:
            chosen = default
    set_current_product(chosen)
    print(f"✓ 已选择产品: {PRODUCT_LABELS[chosen]}")
    return chosen


def _prompt_arm_endpoint(
    product: ProductName,
    default_host: str,
    default_port: int,
) -> tuple[str, int]:
    """提示用户确认或覆盖当前产品的 SDK host / port。"""
    print("\n请输入机械臂 SDK 服务连接参数（直接回车使用配置默认值）:")
    while True:
        try:
            host = _normalize_host_input(input(_format_host_prompt(default_host)), default_host)
        except ValueError as exc:
            print(f"  ✗ {exc}")
            continue
        break

    while True:
        raw_port = input(f"  port (默认 {default_port}): ").strip()
        if not raw_port:
            port = int(default_port)
            break
        try:
            port = int(raw_port)
        except ValueError:
            print("  ✗ port 必须是数字，请重新输入")
            continue
        if not (1 <= port <= 65535):
            print("  ✗ port 必须在 1-65535 之间，请重新输入")
            continue
        break

    set_current_arm_endpoint(product, host, port)
    return host, port


def _test_arm_connection(product: ProductName, host: str, port: int) -> bool:
    """创建机械臂客户端并立即测试连接，测试结束后释放连接。"""
    print(f"\n正在测试机械臂连接: {PRODUCT_LABELS[product]} @ {host}:{port}")
    dist_name, module_name = _SDK_DISTRIBUTIONS[product]
    try:
        version = importlib_metadata.version(dist_name)
        spec = importlib.util.find_spec(module_name)
        location = spec.origin if spec is not None else "未知路径"
        print(f"SDK 包: {dist_name} {version} ({location})")
    except importlib_metadata.PackageNotFoundError:
        pass

    robot = None
    try:
        robot = create_arm_client(product, host=host, port=port)
        if robot.connect(acquire_control=True):
            print("✓ 机械臂连接测试成功")
            return True
        print("✗ 机械臂连接测试失败")
        return False
    except ImportError as e:
        print(f"✗ 机械臂 SDK 不可用: {e}")
        return False
    except Exception as e:
        print(f"✗ 机械臂连接测试异常: {e}")
        return False
    finally:
        if robot is not None:
            try:
                robot.disconnect()
            except Exception:
                pass


def _prompt_arm_endpoint_until_tested(
    product: ProductName,
    default_host: str,
    default_port: int,
) -> tuple[str, int]:
    """输入机械臂连接参数并测试；失败时允许重新输入。"""
    while True:
        host, port = _prompt_arm_endpoint(product, default_host, default_port)
        if _test_arm_connection(product, host, port):
            return host, port

        choice = input("\n连接测试失败，是否重新输入 host/port? (Y/n, 默认 Y): ").strip().lower()
        if choice in {"n", "no"}:
            print("! 已保留当前连接参数；后续需要机械臂的功能会继续尝试连接。")
            return host, port


def ensure_new_session(step_name: str = "") -> Path:
    """确保有当前会话目录；没有就新建。"""
    current = get_current_session()
    if current is not None:
        print(f"\n当前会话目录: {current}")
        return current

    session_dir = create_new_session()
    print(f"\n✓ 创建新会话目录: {session_dir}")
    return session_dir
