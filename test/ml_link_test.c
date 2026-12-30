/* ml_link.h: the count that orders a change, and what is left of it after a loss. SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include "ml_link.h"
static int bad, n;
#define IS(x, ...) do { n++; if (!(x)) { bad++; printf("WRONG: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
int main(void) {
    static const uint8_t own[7] = { 0x80, 6, 2, 0x19, 2, 0xab, 0xcd }, set[3] = { 0xd2, 0x0f, 0xd1 }, q[2] = { 1, 2 }, vtx[4] = { 0x19, 2, 0x12, 0x34 };
    mll_vrx v; uint8_t m[36], was[36];
    mll_init(&v, own, set, q); mll_heard(&v, vtx);
    for (int i = 0; i < 120; i++) (void)mll_next(&v, 0, was);
    IS(was[7] == 4, "linked: %02x", was[7]);
    v.count = MLL_COUNT;
    for (int i = 6; i >= 1; i--) {
        IS(mll_next(&v, 0, m) == 1, "layout"); IS(m[7] == (4 | i << 3), "count %d: %02x", i, m[7]);
        for (int k = 0; k < 36; k++) if (k != 4 && k != 7) IS(m[k] == was[k], "byte %d is another one: %02x, %02x", k, m[k], was[k]);       /* (4: the counter) */
    }
    (void)mll_next(&v, 0, m); IS(m[7] == 4, "after it: %02x", m[7]);
    v.count = MLL_COUNT; mll_lost(&v); (void)mll_next(&v, 0, m); IS(m[7] == 7 && !v.count, "waiting: %02x", m[7]);
    mll_heard(&v, vtx); (void)mll_next(&v, 0, m); IS(m[7] == 7, "named: %02x", m[7]);
    printf("%d of %d right\n", n - bad, n);
    return bad != 0;
}
