#!/bin/sh
# The checks that need neither goggles nor recordings.   TINKERGLASS=DIR sh test/run.sh [OUT_DIR]
# TINKERGLASS: a checkout of https://github.com/tinkerglass-org/tinkerglass; default: two folders up, as when this mod lies in its mods-external/.
# CC: the C compiler (cc). RUN: put before each program, for a compiler that builds for another system (on Windows with the NDK's clang: RUN=wsl).
# SPDX-License-Identifier: AGPL-3.0-or-later
cd "$(dirname "$0")/.." || exit 2
T=${TINKERGLASS:-../..}; O=${1:-build/test}; CC=${CC:-cc}; bad=0; mkdir -p "$O/screens"
UI="-D_GNU_SOURCE -I$T/device/sdk -I$T/device/lib/ui -I$T/device/runtime/common"
one() { n=$1; shift; echo "== $n"; $CC -std=gnu11 -O2 -Wall -Wextra -Iinclude "$@" -lm -o "$O/$n" && return; echo "$n: does not build"; bad=1; return 1; }
for n in ml_ctl_test ml_width_test ml_channel_test ml_rate_test margin_test ml_follow_test ml_link_test ml_ear_test ml_heat_test ml_rec_test ml_hear_test ml_doubt_test ml_four_test ml_joint_test; do
  one $n test/$n.c && { $RUN "$O/$n" > "$O/$n.txt" 2>&1 || bad=1; tail -n 1 "$O/$n.txt"; grep -i wrong "$O/$n.txt" | grep -v ' 0 wrong' | head -n 5; }
done
# the beacon built on the goggles against the one built here from the protocol (docs/protocol.md)
if ${PYTHON:-python3} dsp/moonlight/ml_burst_ref.py "$O/burst_ref.bin"; then one ml_burst_test test/ml_burst_test.c && { $RUN "$O/ml_burst_test" assets/ml_tables.bin "$O/burst_ref.bin" || bad=1; }
else echo "ml_burst_test: left out (needs python3 with numpy and scipy)"; fi
# the menu: every screen drawn, the keys' course checked with a pretended receiver
if [ -f "$T/device/lib/ui/ui.c" ]; then
  : > "$O/log.txt"
  one menu_render -Wno-unused-parameter -Wno-misleading-indentation $UI test/menu_render.c avatar_menu.c "$T"/device/lib/ui/*.c "$T/device/runtime/common/tgc.c" -ldl &&
    { $RUN env TG_ROOT="$O" TG_RUN_ROOT="$O" AV_LOG="$O/log.txt" AV_ASSETS=assets TG_UI_FONTS=assets "$O/menu_render" "$O/screens" > "$O/menu.txt" 2>&1 || bad=1; tail -n 1 "$O/menu.txt"; }
  one examples -Wno-unused-parameter -Wno-misleading-indentation $UI test/examples.c avatar_menu.c "$T"/device/lib/ui/*.c "$T/device/runtime/common/tgc.c" -ldl && { mkdir -p "$O/example_screens"; $RUN env TG_ROOT="$O" TG_RUN_ROOT="$O" AV_ASSETS=assets TG_UI_FONTS=assets "$O/examples" "$O/example_screens" || bad=1; }
  for n in aircraft_test radio_test; do one $n $UI -Igen test/$n.c -ldl && { $RUN "$O/$n" > "$O/$n.txt" 2>&1 || bad=1; tail -n 1 "$O/$n.txt"; grep WRONG "$O/$n.txt"; }; done
else echo "menu_render: left out (no tinkerglass in $T; set TINKERGLASS)"; fi
[ $bad = 0 ] && echo "all right" || echo "NOT all right"; exit $bad
