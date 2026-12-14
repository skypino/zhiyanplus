#!/usr/bin/env bash
# 降噪算法主机验证台: 纯 C, 只要求 gcc
#   bash tools/ns_host/build.sh          # 默认 6 dB 输入 SNR
#   bash tools/ns_host/build.sh 0        # 0 dB (噪声与语音同功率)
#   bash tools/ns_host/build.sh 15       # 15 dB (较安静环境)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="$ROOT/build-ns-host"
mkdir -p "$OUT/out"
CC="${CC:-gcc}"
# SANITIZE=1 打开 ASan+UBSan: 抓越界/未定义行为 (开发时用, 会慢 5-10 倍)
SAN_FLAGS=""
if [ "${SANITIZE:-0}" = "1" ]; then
    SAN_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -g"
fi

"$CC" -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter $SAN_FLAGS \
    -I"$ROOT/main" \
    "$ROOT/main/mic_ns.c" \
    "$ROOT/tools/ns_host/main.c" \
    -o "$OUT/ns_host" -lm
( cd "$OUT" && ./ns_host "$@" )
