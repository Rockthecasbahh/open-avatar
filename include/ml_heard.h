/* ml_heard.h - is a linked VTX still there? A count that goes up with every cycle in which it is not heard; at `lose` (210, 1.5 s) the link counts as lost.
 * At 40 MHz noise alone looks like the VTX in 4 to 17 of 100 cycles (after it was unplugged, live 2026-12-29), and until 0.6.1 a single one set the count back to nothing: the link
 * was never lost and the VTX, plugged in again, not called. Now only a bank read right does; a cycle that merely looks like the VTX takes back two. With noise in 17 of 100 the
 * count is full after 3 s; heard in a third of the cycles or more it never fills. Test: test/ml_width_test.c. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_HEARD_H
#define ML_HEARD_H
static int mlh_gone(int gone, int heard, int sure) { return sure ? 0 : !heard ? gone + 1 : gone > 2 ? gone - 2 : 0; }
/* The VTX goes on for 1.95 s after the last call that it heard (live 2026-12-29), then drops the link by itself and waits to be called. So we go on calling it as linked for as long: what was in the way
 * for less than that costs nothing more. After it, it has dropped the link as we do, and can be called anew at once. (Until 0.8.2 we gave up after 1.5 s and then kept silent for 2.5 s: 1.6 s behind a wall
 * cost 5 s of picture.) `quiet`: us since the last bank read right; after so long without one half the count will
 * do, which noise in 17 of 100 cycles puts off to 1.4 s, not 3 */
#define MLH_HOLD 2000000u
static int mlh_lost(int gone, int lose, unsigned long long quiet) { return quiet >= MLH_HOLD && gone >= lose / 2; }
#endif
