#!/usr/bin/env bash
# Renders the sample screens in docs/images/screens/ on the host computer (the README set,
# plus every page in the retro and modern looks: retro-<page>.png / modern-<page>.png). It compiles the
# firmware's own src/pages.cpp and src/ui.cpp, and the real Arduino_GFX library from
# .pio/libdeps, against a few stub Arduino headers (shim/), draws each scene listed in
# render.cpp into a 960x400 buffer and saves it as a PNG.
#
# Needs: g++, python3 with Pillow, and the GFX library downloaded by one firmware build
# (`make build` or `pio pkg install`). Run from anywhere: tools/screens/render.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
SRC="$ROOT/src"
GFX="$ROOT/.pio/libdeps/e46-ashtray-p4/GFX Library for Arduino/src"
BUILD="$HERE/build"
OUT="$ROOT/docs/images/screens"

if [ ! -d "$GFX" ]; then
  echo "GFX library not found at $GFX - build the firmware once first (make build)." >&2
  exit 1
fi
mkdir -p "$BUILD/raw" "$OUT"
FLAGS=(-std=gnu++17 -O1 -w -I"$HERE/shim" -I"$GFX" -I"$SRC")
for f in "$GFX/Arduino_G.cpp" "$GFX/Arduino_GFX.cpp" "$GFX/Arduino_DataBus.cpp" \
         "$SRC/pages.cpp" "$SRC/ui.cpp" "$HERE/render.cpp"; do
  g++ "${FLAGS[@]}" -c "$f" -o "$BUILD/$(basename "${f%.cpp}").o"
done
g++ -o "$BUILD/render" "$BUILD"/*.o
rm -f "$BUILD"/raw/*
(cd "$BUILD" && ./render)

python3 - "$BUILD/raw" "$OUT" <<'PY'
import glob, os, struct, sys
from PIL import Image
raw, out = sys.argv[1], sys.argv[2]
for p in sorted(glob.glob(os.path.join(raw, '*.rgb565'))):
    d = open(p, 'rb').read()
    px = struct.unpack('<%dH' % (len(d) // 2), d)
    img = Image.new('RGB', (960, 400))
    img.putdata([(((c >> 11) & 31) * 255 // 31, ((c >> 5) & 63) * 255 // 63, (c & 31) * 255 // 31) for c in px])
    name = os.path.basename(p)[:-len('.rgb565')] + '.png'
    img.save(os.path.join(out, name), optimize=True)
    print('wrote', os.path.join('docs/images/screens', name))
PY
