#!/usr/bin/env bash
#
# 飞控侧（ArduPilot / CYT4BB7 UluluDriveDayun）构建入口。
#
# 为什么需要这个脚本：`./waf` 在加载 Tools/AP_Periph/wscript 时硬性
# `import em`（empy）和 `import pexpect`，缺任何一个就 sys.exit(1)，
# 即使只是编 copter 也一样。而本机是 Arch，系统 Python 受 PEP 668 保护，
# `pip install --user` 会被拒绝，加 --break-system-packages 又会污染系统
# 包管理。所以依赖装在仓库内的 .venv（已被 .gitignore 忽略），由本脚本
# 负责用它来跑 waf。
#
# 用法：
#   ./build-copter.sh              # 增量构建 copter
#   ./build-copter.sh clean        # 先清干净再构建
#   ./build-copter.sh --configure  # 重新 configure（改过 hwdef.dat 后必须）
#
# 产物：build/UluluDriveDayun/bin/arducopter{,.hex}

set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR"

VENV="$DIR/.venv"
PY="$VENV/bin/python"
BOARD=UluluDriveDayun

if [ ! -x "$PY" ]; then
    echo "缺少 $VENV，正在创建（需要联网一次）..."
    python3 -m venv "$VENV"
    "$VENV/bin/pip" install -q "empy==3.3.4" pexpect
fi

if ! "$PY" -c "import em, pexpect" 2>/dev/null; then
    echo "venv 里的 empy/pexpect 缺失，重新安装..."
    "$VENV/bin/pip" install -q "empy==3.3.4" pexpect
fi

case "${1:-}" in
    clean)
        echo "清理 build/$BOARD ..."
        rm -rf "build/$BOARD"
        "$PY" ./waf configure --board "$BOARD" --disable-Werror
        "$PY" ./waf copter
        ;;
    --configure)
        echo "重新 configure（hwdef.dat 改动后必须执行）..."
        "$PY" ./waf configure --board "$BOARD" --disable-Werror
        "$PY" ./waf copter
        ;;
    *)
        "$PY" ./waf copter
        ;;
esac

echo
echo "产物："
ls -la --time-style=+%Y-%m-%d_%H:%M "build/$BOARD/bin/arducopter" \
    "build/$BOARD/bin/arducopter.hex" 2>/dev/null || true
