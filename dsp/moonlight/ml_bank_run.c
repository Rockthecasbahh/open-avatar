/* mb_run: plays the bridge for ml_bank. With a burst the float receiver found (where row 0 begins, its carrier), it makes each row's
 * window and turn table from int16 samples and has the DSP model do the rest. For ml_decode and ml_snap --model.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_bank_run.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { WEIGHT = 23170 };    /* each antenna's weight's size, Q15: 1 / sqrt(2), so that two summed do not overflow */

int mb_run(const ml_cf *const *raw, int ants, int n, double scale, double hz, const ml_burst *b, int passes, mb_result *res) {
    static mb_ci16 x16[2][ML_ROWS * ML_SYM + 4 * ML_SYM];
    static mb_state st;
    memset(res, 0, sizeof *res);
    if (ants > 2) ants = 2;
    const int from = b->at + b->row_first * ML_SYM, last = b->at + ML_ROWS * ML_SYM;
    const int lo = from < 0 ? 0 : from, hi = last > n ? n : last;
    if (hi - lo < 2 * ML_SYM) return -1;
    /* int16, as the radio gives them; the shift up that brings them near 2^11; each antenna's DC; the second antenna's turn against
     * the first, over the whole burst (the bridge has it from the header) */
    double rms = 0, dre[2] = { 0, 0 }, dim[2] = { 0, 0 }, cre = 0, cim = 0;
    for (int a = 0; a < ants; a++) for (int i = lo; i < hi; i++) {
        const double re = raw[a][i].re * scale, im = raw[a][i].im * scale;
        const int16_t ri = (int16_t)lrint(re > 32767 ? 32767 : re < -32768 ? -32768 : re), qi = (int16_t)lrint(im > 32767 ? 32767 : im < -32768 ? -32768 : im);
        x16[a][i - lo] = (mb_ci16){ ri, qi };
        rms += (double)ri * ri + (double)qi * qi; dre[a] += ri; dim[a] += qi;
    }
    rms = sqrt(rms / ants / (hi - lo) / 2);
    int times = 0;
    while (times < 6 && rms * (1 << (times + 1)) <= 2048) times++;
    if (ants == 2) for (int i = 0; i < hi - lo; i++) {
        const mb_ci16 p = x16[0][i], q = x16[1][i];
        cre += (double)p.i * q.i + (double)p.q * q.q; cim += (double)p.i * q.q - (double)p.q * q.i; /* conj(p) q */
    }
    const double turn1 = -atan2(cim, cre);
    mb_ci16 dc[2];
    for (int a = 0; a < ants; a++) dc[a] = (mb_ci16){ (int16_t)lrint(dre[a] / (hi - lo) * (1 << times)), (int16_t)lrint(dim[a] / (hi - lo) * (1 << times)) };

    mb_begin(&st);
    uint32_t turns[MB_TURN_WORDS] = { 0 };
    turns[MB_TURN_TIMES] = (uint32_t)times;
    const double step = -2 * M_PI * hz / 22.4e6;
    for (int k = 0; k < 64; k++) {
        const int16_t c = (int16_t)lrint(32767 * cos(step * k)), s = (int16_t)lrint(32767 * sin(step * k));
        turns[MB_TURN_FINE + k] = (uint16_t)c | (uint32_t)(uint16_t)s << 16;
    }
    for (int r = b->row_first; r < ML_ROWS; r++) {
        const int start = b->at + r * ML_SYM + ML_CP - MB_WINDOW_BACK;
        if (start < lo || start + ML_FFT > hi) { if (start + ML_FFT > hi) break; continue; }
        for (int a = 0; a < ants; a++) for (int c = 0; c < 32; c++) {
            const double ang = step * (start + 64.0 * c) + (a ? turn1 : 0);
            const int16_t re = (int16_t)lrint(WEIGHT * cos(ang)), im = (int16_t)lrint(WEIGHT * sin(ang));
            turns[MB_TURN_COARSE + 32 * a + c] = (uint16_t)re | (uint32_t)(uint16_t)im << 16;
        }
        const mb_ci16 *xp[2] = { &x16[0][start - lo], &x16[1][start - lo] };
        static mb_ci16 row[ML_TONES];
        mb_row(turns, dc, xp, ants, 1, row);
        if (getenv("MB_DUMP_WIN")) { /* for the DSP's row job: the window as the bridge's ring has it (both antennas a sample), its tables, the row */
            static int bursts, last = -1;
            if (r <= last) bursts++;
            last = r;
            FILE *f = bursts < atoi(getenv("MB_DUMP_WIN_N") ? getenv("MB_DUMP_WIN_N") : "2") ? fopen(getenv("MB_DUMP_WIN"), r == b->row_first && !bursts ? "wb" : "ab") : NULL;
            if (f) {
                const int32_t head[4] = { r, bursts, ants, b->row_first };
                static mb_ci16 win[2 * ML_FFT];
                for (int k = 0; k < ML_FFT; k++) for (int a = 0; a < 2; a++) win[2 * k + a] = a < ants ? xp[a][k] : (mb_ci16){ 0, 0 };
                const mb_ci16 dcw[2] = { dc[0], ants > 1 ? dc[1] : (mb_ci16){ 0, 0 } };
                fwrite(head, 4, 4, f); fwrite(turns, 4, MB_TURN_WORDS, f); fwrite(dcw, 4, 2, f); fwrite(win, 4, 2 * ML_FFT, f); fwrite(row, 4, ML_TONES, f);
                fclose(f);
            }
        }
        const int bank = mb_symbol(&st, r, row);
        if (bank >= 0 && st.rows_in[bank] == ML_BANK_ROWS) {
            res->have[bank] = 1;
            res->bad[bank] = mb_decode(&st, bank, passes, res->bytes[bank], &res->passes[bank]);
#ifdef ML_40MHZ
            FILE *f = getenv("MB_DUMP_PACKED") ? fopen(getenv("MB_DUMP_PACKED"), "ab") : NULL;  /* for tests of service/ml_wide_host.c: the soft values as the DSP sends them, and the bytes */
            if (f) {
                const int32_t head[4] = { 0x574c4d42, bank, res->bad[bank], res->passes[bank] };
                fwrite(head, 4, 4, f); fwrite(mb_packed(&st, 2 + ML_BANK_ROWS * bank), 4, ML_BANK_ROWS * ML_TONES, f); fwrite(res->bytes[bank], 1, ML_BANK_BYTES, f);
                fclose(f);
            }
#endif
        }
    }
    res->evm = st.points > 0 ? sqrt(st.err / st.points) : 0;
    res->up = st.up; res->zshift = st.kq; res->times = times;
    return 0;
}
