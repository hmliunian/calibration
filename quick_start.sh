#!/usr/bin/env bash

# Airbot Calib 快速启动脚本
set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"

echo "============================================"
echo "  Airbot Play 相机标定工具 - 快速启动"
echo "============================================"
echo ""

# 检查 uv
if ! command -v uv > /dev/null 2>&1; then
    echo "错误: 未找到 uv"
    echo "请先安装 uv，然后重新运行本脚本"
    exit 1
fi

echo "✓ uv 环境检查通过: $(uv --version)"
echo ""

# 同步依赖环境
echo "正在同步 uv 环境..."
uv sync --no-dev --inexact
echo "✓ uv 环境已同步"
echo ""

# 检查配置文件
if [ ! -f "config/calib_config.yaml" ]; then
    echo "警告: 未找到配置文件 config/calib_config.yaml"
    echo "将使用默认配置"
fi

# 启动 CLI
echo "正在启动 Airbot Calib CLI..."
echo ""
echo "提示:"
echo "  - 使用交互式菜单选择功能"
echo "  - 按 Ctrl+C 可随时退出"
echo "  - 结果保存在 results/ 目录"
echo ""
echo "============================================"
echo ""

uv run --no-sync airbot-calib "$@"
