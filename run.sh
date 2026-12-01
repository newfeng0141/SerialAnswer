#!/usr/bin/env bash
# ============================================================
# run.sh —— 自动找到判题机的虚拟串口，再启动你的程序
#
#   用法：./run.sh                        # 默认跑 cmake-build-debug-wsl/answer
#         ./run.sh ./answer_auto          # 跑自动挡那版
#         ./run.sh ./build/answer         # 跑别处编的版本
#
# 原理：判题机的串口 = 它打开的那个 pts；而它自己的终端是 fd 0，
#       所以「除 fd0 之外的 pts」就是虚拟串口。每次重启编号会变，这里自动取。
# ============================================================
set -e

BIN="${1:-./cmake-build-debug-wsl/answer}"

pid=$(pgrep -f Starweave | head -1 || true)
if [ -z "$pid" ]; then
    echo "判题机没开：先另开一个终端跑 starweave" >&2
    exit 1
fi

console=$(readlink "/proc/$pid/fd/0" 2>/dev/null || true)
port=$(ls -l "/proc/$pid/fd" 2>/dev/null \
       | awk '/\/dev\/pts\//{print $NF}' \
       | sort -u \
       | grep -vx "$console" \
       | head -1)

if [ -z "$port" ]; then
    echo "没找到判题机的串口（pid=$pid）" >&2
    exit 1
fi

echo "判题机 PID=$pid  串口=$port"
exec "$BIN" "$port"
