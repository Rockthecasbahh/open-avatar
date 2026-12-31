#!/bin/bash
# Builds the real session for the PC and drives it: test/session_sim.c is the receiver, DJI's UI, the buttons and the user. Ten parts, each in a chroot of its own, at the same time.
#   sudo TINKERGLASS=DIR bash test/session_sim.sh     Linux with /dev/uinput (modprobe uinput), as root: it mounts and makes devices, all in a folder of its own under /tmp
# TINKERGLASS and CC as in test/run.sh. The programs must be static: CC="cc -static" by default.   SPDX-License-Identifier: AGPL-3.0-or-later
set -e
cd "$(dirname "$0")/.."; T=${TINKERGLASS:-../..}; O=build/sim; mkdir -p $O; CC=${CC:-cc -static}; ON=${ON:-bash}
C="$CC -O2 -Wall -Wextra -Wno-unused-parameter -D_GNU_SOURCE -Iinclude -I$T/device/sdk -I$T/device/lib/ui -I$T/device/runtime/common"
cat > $O/slow.c <<'W'
/* the flash is busy with something else: /sim/slow_flash holds how many ms storing takes then */
#include <stdio.h>
#include <unistd.h>
int __real_fsync(int fd);
int __wrap_fsync(int fd) { int ms = 0; FILE *f = fopen("/sim/slow_flash", "re"); if (f) { if (fscanf(f, "%d", &ms) != 1) ms = 0; fclose(f); } if (ms) usleep((unsigned)ms * 1000u); return __real_fsync(fd); }
W
$C -Wl,--wrap=fsync $O/slow.c avatar_session.c avatar_menu.c $T/device/lib/ui/*.c $T/device/runtime/common/tgc.c -lm -ldl -pthread -o $O/avatar_session
$C test/session_sim.c -o $O/sim
${PYTHON:-python3} - mod.json <<'P' | tr -d '\r' > $O/settings
import json,sys
for k,f in json.load(open(sys.argv[1],encoding='utf-8'))['config'].items():
    d=f['default']; d={True:'1',False:'0'}.get(d,d) if isinstance(d,bool) else d
    print('\t'.join([f['type'],'avatar',k,str(d),f['label'],'|'.join(f.get('options',[]))]))
    if f.get('live'): print('live\tavatar\t'+k)
P
rm -rf $O/ui $O/assets; cp -r $T/device/lib/ui/font $O/ui; mkdir -p $O/assets; cp assets/*.tgf assets/logo_*.rgba $O/assets/
cat > $O/run.sh <<'R'
cd "$1"; base=$(mktemp -d /tmp/avsim.XXXXXX); mount -t tmpfs -o dev,exec,size=600m tmpfs $base; pids=""
for n in 1 2 3 4 5 6 7 8 9 10; do
  r=$base/$n; c=$r/vendor/tinkerglass/current
  mkdir -p $r/sim $r/dev/input $r/sys $r/proc $r/tmp $c/mods/avatar/bin $c/lib $r/data/tinkerglass/run/display $r/data/tinkerglass/config $r/data/tinkerglass/data
  cp -r ui $c/lib/ui; cp settings $c/; cp avatar_session $c/mods/avatar/bin/; cp sim $c/mods/avatar/bin/fpvos_view; cp -r assets $c/mods/avatar/assets; cp sim $r/sim/sim; chmod -R 755 $c $r/sim
  mknod $r/dev/uinput c 10 223; mknod $r/dev/null c 1 3; mount --bind /sys $r/sys; mount -t proc proc $r/proc
  ( cd /; timeout 75 chroot $r /sim/sim $n > $r/out.txt 2>&1 ) & pids="$pids $!"
done
wait $pids
for n in 1 2 3 4 5 6 7 8 9 10; do r=$base/$n; cat $r/out.txt; grep -q ' 0 wrong' $r/out.txt || { echo "--- session $n"; tail -25 $r/sim/session.out; echo "--- receiver $n"; cat $r/sim/receiver.log; }; umount $r/sys $r/proc; done
grep -h 'menu: drawn' $base/*/sim/session.out | tail -3
mkdir -p logs; for n in 1 2 3 4 5 6 7 8 9 10; do cp $base/$n/sim/session.out logs/$n.txt; done
cd /; umount $base && rmdir $base
R
$ON $O/run.sh $O
