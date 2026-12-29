/* ml_heard.h - is a linked VTX still there? A count that goes up with every cycle in which it is not heard; at `lose` (210, 1.5 s) the link counts as lost.
 * At 40 MHz noise alone looks like the VTX in 4 to 17 of 100 cycles (after it was unplugged, live 2026-12-29), and until 0.6.1 a single one set the count back to nothing: the link
 * was never lost and the VTX, plugged in again, not called. Now only a bank read right does; a cycle that merely looks like the VTX takes back two. With noise in 17 of 100 the
 * count is full after 3 s; heard in a third of the cycles or more it never fills. Test: test/ml_width_test.c. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_HEARD_H
#define ML_HEARD_H
static int mlh_gone(int gone, int heard, int sure) { return sure ? 0 : !heard ? gone + 1 : gone > 2 ? gone - 2 : 0; }
#endif
