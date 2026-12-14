#!/usr/bin/env bash
# 主机侧 UI 渲染台: 把同一份 LVGL + lv_conf.h + ui_view.c 编成 PC 程序,
# 逐模式输出 160x80 的 PPM, 再用 Python/PIL 合成 PNG。
#
#   bash tools/ui_host/build.sh
#   → build-ui-host/ui_host      (可执行)
#   → build-ui-host/*.ppm|png    (每个 UI 模式一张)
#
# 不依赖 ESP-IDF, 只要求 gcc + python3(PIL 可选, 缺省只出 PPM)。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="$ROOT/build-ui-host"
CC="${CC:-gcc}"

mkdir -p "$OUT/out"

mapfile -t LVGL_SRCS < <(find "$ROOT/components/lvgl/src" -name '*.c' | sort)

"$CC" -std=gnu11 -O1 -g -Wall -Wno-unused-parameter -Wno-sign-compare \
    -DLV_CONF_INCLUDE_SIMPLE \
    -I"$ROOT/components/lvgl" \
    -I"$ROOT/components/lvgl/src" \
    -I"$ROOT/main/frontend" \
    -I"$ROOT/../components/common/include" \
    "${LVGL_SRCS[@]}" \
    "$ROOT/main/frontend/ui_view.c" \
    "$ROOT/tools/ui_host/main.c" \
    -o "$OUT/ui_host" -lm

( cd "$OUT" && ./ui_host )

"${PYTHON:-/usr/bin/python3}" - "$OUT" <<'PY'
import glob, os, sys
out = sys.argv[1]
try:
    from PIL import Image
except ImportError:
    print("PIL 不可用, 只保留 PPM")
    raise SystemExit(0)
files = sorted(glob.glob(os.path.join(out, "out", "*.ppm")))
imgs = []
for f in files:
    im = Image.open(f)
    png = f[:-4] + ".png"
    im.save(png)
    imgs.append(im)
# 4 列拼版, 每张放大 4 倍便于肉眼检查
if imgs:
    scale = 4
    cols = 4
    rows = (len(imgs) + cols - 1) // cols
    w, h = imgs[0].size
    sheet = Image.new("RGB", (cols * (w * scale + 8), rows * (h * scale + 8)), (30, 30, 30))
    for i, im in enumerate(imgs):
        r, c = divmod(i, cols)
        sheet.paste(im.resize((w * scale, h * scale), Image.NEAREST),
                    (c * (w * scale + 8), r * (h * scale + 8)))
    sheet.save(os.path.join(out, "contact_sheet.png"))
    print("contact sheet:", os.path.join(out, "contact_sheet.png"))
PY
