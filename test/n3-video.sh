#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# macOS: no adb, no goggles, no software decoder fallback.
set -euo pipefail
cd "$(dirname "$0")/.."
T=$(cd "${TINKERGLASS:-../tinkerglass}" && pwd)/device
out=${1:-build/n3-playback}
mkdir -p "$out"
out=$(cd "$out" && pwd)
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
export TG_ROOT=$tmp TG_RUN_ROOT=$tmp TG_UI_FONTS=$PWD/assets
cc -O2 -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-misleading-indentation \
   -D_GNU_SOURCE -DTG_HOST -DAVATAR_N3_PLAYER -Dst_mtim=st_mtimespec \
   -Iinclude -In3 -I"$T/sdk" -I"$T/lib/ui" -I"$T/runtime/common" \
   test/n3_video.c n3/player.c n3/mac_vt.c avatar_menu.c "$T"/lib/ui/*.c "$T/runtime/common/tgc.c" \
   -framework VideoToolbox -framework CoreVideo -framework CoreMedia -framework CoreFoundation -o "$tmp/test"
(cd "$tmp"; ./test)
python3 n3/vectors.py "$out/vectors"
# Thermal pressure is NOT a temperature. Never use a 0°C SMC reading as a measurement.
clang -x objective-c -framework Foundation -o "$tmp/thermal" - <<'OBJC'
#import <Foundation/Foundation.h>
int main(void) { @autoreleasepool {
    printf("macOS thermal state: %ld (0 nominal, 1 fair, 2 serious, 3 critical)\n",
           (long)[NSProcessInfo processInfo].thermalState);
} }
OBJC
"$tmp/thermal"
python3 test/n3_video.py "$tmp/test" "$out"
"$tmp/thermal"
