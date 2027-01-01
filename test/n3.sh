#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu
cd "$(dirname "$0")/.."
T=$(cd "${TINKERGLASS:-../tinkerglass}" && pwd)/device
out=$PWD/build/n3-demo
mkdir -p "$out"
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
set --
if [ "$(uname -s)" = Darwin ]; then set -- -Dst_mtim=st_mtimespec; fi
${CC:-cc} -std=gnu11 -O2 -DTG_HOST -D_GNU_SOURCE "$@" -Iinclude -I"$T/sdk" -I"$T/lib/ui" -I"$T/runtime/common" test/n3.c avatar_menu.c "$T"/lib/ui/*.c "$T/runtime/common/tgc.c" -lm -ldl -pthread -o "$tmp/test"
export TG_UI_FONTS=$PWD/assets TG_ROOT=$tmp TG_RUN_ROOT=$tmp
cd "$tmp"
./test
python3 - "$out" <<'PY'
from pathlib import Path
from PIL import Image
import sys
for p in Path('.').glob('*.bgra'):
    Image.frombytes('RGBA',(1920,1080),p.read_bytes(),'raw','BGRA').convert('RGB').save(Path(sys.argv[1])/p.with_suffix('.png'))
PY
