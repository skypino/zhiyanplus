#!/usr/bin/env bash
# 宿主仿真：把真实的 ota_relay.c 编进 x86 程序跑完整 OTA 会话。
# 用法: ./run.sh            # 编译 + 跑全部用例
#      ./run.sh --verbose  # 打开 ota_relay 日志
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="${OUT:-/tmp/ota_host_test}"
mkdir -p "$OUT"
cc -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter \
   -I"$HERE/stubs" \
   -I"$ROOT/firmware/components/common/include" \
   -I"$ROOT/firmware/receiver-V6.0.1/main" \
   -o "$OUT/ota_host_test" \
   "$HERE/test_main.c" \
   "$ROOT/firmware/receiver-V6.0.1/main/ota_relay.c" \
   "$ROOT/firmware/components/common/src/vk_protocol.c" \
   -lpthread
exec "$OUT/ota_host_test" "$@"
