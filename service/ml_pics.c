/* See ml_pics.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_pics.h"
#include <stdlib.h>
#include <string.h>

static int put(mlp_buf *b, const uint8_t *d, size_t n) {
    if (b->n + n > b->cap) {
        size_t c = b->cap ? b->cap : 1024;
        while (c < b->n + n) c *= 2;
        uint8_t *p = realloc(b->p, c);
        if (!p) return -1;
        b->p = p; b->cap = c;
    }
    if (n) memcpy(b->p + b->n, d, n);
    b->n += n;
    return 0;
}
static int set(mlp_buf *b, const uint8_t *d, size_t n) { b->n = 0; return put(b, d, n); }

/* ---- bits */
typedef struct { const uint8_t *p; size_t n, i; int bad; } rd;
static uint32_t u(rd *r, int k) { uint32_t v = 0; while (k-- > 0) { if (r->i >= 8 * r->n) { r->bad = 1; return 0; } v = v << 1 | (r->p[r->i >> 3] >> (7 - (r->i & 7)) & 1u); r->i++; } return v; }
static uint32_t ue(rd *r) { int z = 0; while (!r->bad && !u(r, 1)) if (++z > 31) r->bad = 1; return r->bad ? 0 : (uint32_t)((1ull << z) - 1 + u(r, z)); }
static int32_t se(rd *r) { const uint32_t v = ue(r); return v & 1 ? (int32_t)(v / 2 + 1) : -(int32_t)(v / 2); }

typedef struct { uint8_t p[4096]; size_t n; } wr;      /* n: bits */
static void w(wr *o, uint32_t v, int k) {
    while (k-- > 0) {
        if (o->n >= 8 * sizeof o->p) return;
        if (!(o->n & 7)) o->p[o->n >> 3] = 0;
        o->p[o->n >> 3] |= (uint8_t)((v >> k & 1u) << (7 - (o->n & 7)));
        o->n++;
    }
}
static void wue(wr *o, uint32_t v) { int l = 0; v++; while (v >> (l + 1)) l++; w(o, 0, l); w(o, v, l + 1); }
static void wse(wr *o, int32_t v) { wue(o, v > 0 ? (uint32_t)(2 * v - 1) : (uint32_t)(-2 * v)); }

/* Emulation prevention off (the unit without its two header bytes) and on */
static size_t bare(const uint8_t *s, size_t n, uint8_t *o) {
    size_t k = 0; int z = 0;
    for (size_t i = 0; i < n; i++) { if (z >= 2 && s[i] == 3) { z = 0; continue; } o[k++] = s[i]; z = s[i] ? 0 : z + 1; }
    return k;
}
static void unit(mlp_buf *b, int type, const uint8_t *a, size_t na, const uint8_t *c, size_t nc) {
    const uint8_t h[2] = { (uint8_t)(type << 1), 1 };
    uint8_t t[512]; size_t k = 0; int z = 0;
    b->n = 0;
    put(b, h, 2);
    for (int part = 0; part < 2; part++) {
        const uint8_t *s = part ? c : a; const size_t n = part ? nc : na;
        for (size_t i = 0; i < n; i++) {
            if (k > sizeof t - 2) { put(b, t, k); k = 0; }
            if (z >= 2 && s[i] <= 3) { t[k++] = 3; z = 0; }
            t[k++] = s[i]; z = s[i] ? 0 : z + 1;
        }
    }
    put(b, t, k);
}

/* ---- the sequence's numbers. Anything this VTX does not use: not ok, and then only whole pictures go through */
static int bits_for(uint32_t n) { int b = 0; while ((1u << b) < n) b++; return b; }

static int sps_read(ml_pics *m) {
    uint8_t t[256]; const size_t n = m->sps.n > 258 ? 256 : m->sps.n - 2;
    rd r = { t, bare(m->sps.p + 2, n, t), 0, 0 };
    u(&r, 4); if (u(&r, 3)) return 0; u(&r, 1);
    for (int i = 0; i < 12; i++) u(&r, 8);
    ue(&r); if (ue(&r) != 1) return 0;
    m->w = (int)ue(&r); m->h = (int)ue(&r);
    if (u(&r, 1)) for (int i = 0; i < 4; i++) ue(&r);
    ue(&r); ue(&r); m->poc_bits = (int)ue(&r) + 4;
    u(&r, 1); ue(&r); ue(&r); ue(&r);
    m->min_cb = (int)ue(&r) + 3; m->ctb = m->min_cb + (int)ue(&r); ue(&r); ue(&r); ue(&r); ue(&r);
    if (u(&r, 1)) return 0;                                  /* scaling lists */
    m->amp = (int)u(&r, 1); m->sao = (int)u(&r, 1); if (u(&r, 1)) return 0; /* pcm */
    m->sets = (int)ue(&r); if (m->sets < 1 || m->sets > 64) return 0;
    for (int i = 0; i < m->sets; i++) {
        if (i && u(&r, 1)) return 0;
        const uint32_t neg = ue(&r), pos = ue(&r);
        if (neg != 1 || pos) return 0;
        const uint32_t d = ue(&r), used = u(&r, 1);
        if (!i && (d || !used) && !m->film) return 0;                   /* set 0: the picture before, used: what our rows need */
    }
    if (u(&r, 1)) return 0;                                  /* long-term references */
    m->tmvp = (int)u(&r, 1);
    if (r.bad || m->ctb < 4 || m->ctb > 6 || m->w < 64 || m->h < 64) return 0;
    const int s = 1 << m->ctb;
    m->cols = (m->w + s - 1) >> m->ctb; m->rows = (m->h + s - 1) >> m->ctb;
    m->addr_bits = bits_for((uint32_t)(m->cols * m->rows)); m->set_bits = bits_for((uint32_t)m->sets);
    return m->rows <= MLP_ROWS && m->cols <= 128;
}
static int pps_read(ml_pics *m) {
    uint8_t t[64]; const size_t n = m->pps.n > 66 ? 64 : m->pps.n - 2;
    rd r = { t, bare(m->pps.p + 2, n, t), 0, 0 };
    if (ue(&r) || ue(&r)) return 0;
    m->dep = (int)u(&r, 1); if (u(&r, 1)) return 0; m->extra = (int)u(&r, 3); u(&r, 1);
    if (u(&r, 1) && !m->film) return 0;                      /* cabac_init_present */
    if (ue(&r)) return 0; ue(&r); if (se(&r)) return 0;       /* one reference; QP 26 */
    u(&r, 2); if (u(&r, 1)) ue(&r); se(&r); se(&r);
    if (u(&r, 1) || u(&r, 1)) return 0; u(&r, 1);
    if (u(&r, 1) || u(&r, 1) || u(&r, 1)) return 0;           /* bypass, tiles, wavefronts */
    m->across = (int)u(&r, 1);
    if (u(&r, 1) && !m->film) return 0;                      /* deblocking control */
    return !r.bad;
}
static void params(ml_pics *m) { m->ok = m->vps.n > 2 && m->sps.n > 2 && m->pps.n > 2 && sps_read(m) && pps_read(m); }

/* ---- a slice's header */
typedef struct { int first, addr, type, poc, set, tmvp; size_t poc_at, body; uint8_t sao[2]; int32_t qp; int across; } head;

/* key slices in full (body: where the data begins, in bytes); others to their reference set */
static int head_read(const ml_pics *m, const uint8_t *s, size_t n, int key, head *h) {
    rd r = { s, n, 0, 0 };
    memset(h, 0, sizeof *h);
    h->first = (int)u(&r, 1); if (key) u(&r, 1);
    if (ue(&r)) return -1;
    if (!h->first) { if (m->dep && u(&r, 1)) return -1; h->addr = (int)u(&r, m->addr_bits); }
    u(&r, m->extra);
    h->type = (int)ue(&r);
    if (h->addr % m->cols || h->addr / m->cols >= m->rows || h->type > 2) return -1;
    if (key) {
        if (h->type != 2) return -1;
        if (m->sao) { h->sao[0] = (uint8_t)u(&r, 1); h->sao[1] = (uint8_t)u(&r, 1); }
        h->qp = se(&r);
        if (m->across) h->across = (int)u(&r, 1);            /* (the deblocking filter is on: always there) */
        if (u(&r, 1) != 1) return -1;
        h->body = (r.i + 7) / 8;
    } else {
        h->poc_at = r.i; h->poc = (int)u(&r, m->poc_bits);
        if (!u(&r, 1)) return m->film ? 0 : -1;
        h->set = (int)u(&r, m->set_bits);
        if (m->tmvp) h->tmvp = (int)u(&r, 1);
    }
    return r.bad ? -1 : 0;
}

/* Its QP, for the log only */
static void fine(ml_pics *m, const uint8_t *s, size_t n, int key, const head *h) {
    int32_t qp = 26 + h->qp;
    if (!key) {
        rd r = { s, n, 0, 0 };
        r.i = h->poc_at; u(&r, m->poc_bits); u(&r, 1); u(&r, m->set_bits);
        if (m->tmvp) u(&r, 1);
        if (m->sao) u(&r, 2);
        if (h->type != 1) return;
        if (u(&r, 1) && ue(&r)) return;                      /* one reference */
        ue(&r); qp = 26 + se(&r);
        if (r.bad) return;
    }
    if (qp < 0 || qp > 51) return;
    const int k = !key;
    if (!m->fine[k].n || (uint32_t)qp < m->fine[k].least) m->fine[k].least = (uint32_t)qp;
    if (!m->fine[k].n || (uint32_t)qp > m->fine[k].most) m->fine[k].most = (uint32_t)qp;
    m->fine[k].n++; m->fine[k].sum += (uint32_t)qp;
}

/* ---- the arithmetic coder (9.3.4), for three kinds of bins */
typedef struct { uint32_t low, range; int out, first; wr *o; } cabac;
typedef struct { uint8_t s, m; } ctx;
static const uint8_t k_lps[64][4] = {
    {128,176,208,240},{128,167,197,227},{128,158,187,216},{123,150,178,205},{116,142,169,195},{111,135,160,185},{105,128,152,175},{100,122,144,166},
    {95,116,137,158},{90,110,130,150},{85,104,123,142},{81,99,117,135},{77,94,111,128},{73,89,105,122},{69,85,100,116},{66,80,95,110},
    {62,76,90,104},{59,72,86,99},{56,69,81,94},{53,65,77,89},{51,62,73,85},{48,59,69,80},{46,56,66,76},{43,53,63,72},
    {41,50,59,69},{39,48,56,65},{37,45,54,62},{35,43,51,59},{33,41,48,56},{32,39,46,53},{30,37,43,50},{29,35,41,48},
    {27,33,39,45},{26,31,37,43},{24,30,35,41},{23,28,33,39},{22,27,32,37},{21,26,30,35},{20,24,29,33},{19,23,27,31},
    {18,22,26,30},{17,21,25,28},{16,20,23,27},{15,19,22,25},{14,18,21,24},{14,17,20,23},{13,16,19,22},{12,15,18,21},
    {12,14,17,20},{11,14,16,19},{11,13,15,18},{10,12,15,17},{10,12,14,16},{9,11,13,15},{9,11,12,14},{8,10,12,14},
    {8,9,11,13},{7,9,11,12},{7,9,10,12},{7,8,10,11},{6,8,9,11},{6,7,9,10},{6,7,8,9},{2,2,2,2} };
static const uint8_t k_next_lps[64] = { 0,0,1,2,2,4,4,5,6,7,8,9,9,11,11,12,13,13,15,15,16,16,18,18,19,19,21,21,22,22,23,24,
    24,25,26,26,27,27,28,29,29,30,30,30,31,32,32,33,33,33,34,34,35,35,35,36,36,36,37,37,37,38,38,63 };

static void bit(cabac *c, int b) { if (c->first) c->first = 0; else w(c->o, (uint32_t)b, 1); while (c->out) { w(c->o, (uint32_t)!b, 1); c->out--; } }
static void renorm(cabac *c) {
    while (c->range < 256) {
        if (c->low < 256) bit(c, 0);
        else if (c->low >= 512) { c->low -= 512; bit(c, 1); }
        else { c->low -= 256; c->out++; }
        c->range <<= 1; c->low <<= 1;
    }
}
static ctx ctx_init(int v) {                                 /* at QP 26 */
    int p = (((v >> 4) * 5 - 45) * 26 >> 4) + ((v & 15) << 3) - 16;
    p = p < 1 ? 1 : p > 126 ? 126 : p;
    return p > 63 ? (ctx){ (uint8_t)(p - 64), 1 } : (ctx){ (uint8_t)(63 - p), 0 };
}
static void bin(cabac *c, ctx *x, int b) {
    const uint32_t l = k_lps[x->s][c->range >> 6 & 3];
    c->range -= l;
    if (b != x->m) { c->low += c->range; c->range = l; if (!x->s) x->m ^= 1; x->s = k_next_lps[x->s]; }
    else if (x->s < 62) x->s++;
    renorm(c);
}
static void even_bin(cabac *c, int b) {                     /* a bin without a context */
    c->low <<= 1;
    if (b) c->low += c->range;
    if (c->low >= 1024) { bit(c, 1); c->low -= 1024; }
    else if (c->low < 512) bit(c, 0);
    else { c->low -= 512; c->out++; }
}
static void end_bin(cabac *c, int b) {
    c->range -= 2;
    if (b) { c->low += c->range; c->range = 2; renorm(c); bit(c, (int)(c->low >> 9 & 1)); w(c->o, (c->low >> 7 & 3) | 1, 2); }
    else renorm(c);
}

/* A row that goes on from the picture before: a P slice without anything left over, every block moved as the same place moved from the picture before that one to it (the
 * standard's temporal merge candidate; the VTX has it switched on in the sequence and in every slice). So in a turn of the camera such a row lies where its neighbours do: with no
 * motion, as until 0.9.3, it stood beside them, seen as a tear until the next key picture. Where the place had no motion (behind a key picture) it repeats it.
 * Two candidates: the first is the block to the left if there is one in the slice, the next the temporal one. A block of 64 x 64 in two halves side by side, so that the motion is
 * taken every 32 samples: for the right half the left one does not count, its first is the temporal one. Without the sequence's switch: one candidate, no motion */
typedef struct { const ml_pics *m; cabac c; ctx split[3], skip[3], part, mpm, chroma, cbf_c, cbf_y[2], inter, parts[2], merge, which, rest; int y0, grey, moves; uint8_t depth[8][1024], halves[8][1024]; } filler;
static void halves(filler *f, int x) {                      /* not skipped, inter, N x 2N, both halves merged, nothing left over */
    bin(&f->c, &f->inter, 0);
    bin(&f->c, &f->parts[0], 0); bin(&f->c, &f->parts[1], 0);
    for (int k = 0; k < 2; k++) { bin(&f->c, &f->merge, 1); bin(&f->c, &f->which, !k && x > 0); }
    bin(&f->c, &f->rest, 0);
}
static void tree(filler *f, int x, int y, int lg, int d) {   /* depth[][]: of the blocks done in this slice, 8 x 8 a cell, 0 none, else depth + 1 */
    const ml_pics *m = f->m; const int s = 1 << lg, cx = x >> 3, cy = (y - f->y0) >> 3;
    if (x >= m->w || y >= m->h) return;
    const int l = cx ? f->depth[cy][cx - 1] : 0, a = cy ? f->depth[cy - 1][cx] : 0;
    int cut = lg > m->min_cb;
    if (x + s <= m->w && y + s <= m->h) {
        cut = 0;
        if (lg > m->min_cb) bin(&f->c, &f->split[(l > d + 1) + (a > d + 1)], 0);
    }
    if (cut) { for (int i = 0; i < 4; i++) tree(f, x + (i & 1) * s / 2, y + (i >> 1) * s / 2, lg - 1, d + 1); return; }
    if (f->grey) {                                           /* an intra block by the mean of its neighbours (there are none: grey), nothing left over */
        if (lg == m->min_cb) bin(&f->c, &f->part, 1);
        bin(&f->c, &f->mpm, 1); even_bin(&f->c, 1); even_bin(&f->c, 0);
        bin(&f->c, &f->chroma, 0);
        bin(&f->c, &f->cbf_c, 0); bin(&f->c, &f->cbf_c, 0);
        if (lg > 5) for (int i = 0; i < 4; i++) bin(&f->c, &f->cbf_y[0], 0);   /* (transforms are 32 x 32 at most) */
        else bin(&f->c, &f->cbf_y[1], 0);
    } else {
        const int two = f->moves && lg == 6 && lg > m->min_cb && !m->amp, side = (l && !f->halves[cy][cx - 1]) + (a && !f->halves[cy - 1][cx]);
        bin(&f->c, &f->skip[side], !two);
        if (two) halves(f, x);
        else if (f->moves) bin(&f->c, &f->which, l != 0);
        for (int i = 0; i < s >> 3; i++) memset(&f->halves[cy + i][cx], two, (size_t)(s >> 3));
    }
    for (int i = 0; i < s >> 3; i++) for (int k = 0; k < s >> 3; k++) f->depth[cy + i][cx + k] = (uint8_t)(d + 1);
}
static void fill_row(const ml_pics *m, int row, int poc, int grey, mlp_buf *to) {   /* grey: for a key picture, plain grey instead */
    static wr o; static filler f;
    o.n = 0;
    w(&o, row == 0, 1); wue(&o, 0);
    if (grey) { o.n = 0; w(&o, row == 0, 1); w(&o, 0, 1); wue(&o, 0); }
    if (row) { if (m->dep) w(&o, 0, 1); w(&o, (uint32_t)(row * m->cols), m->addr_bits); }
    memset(&f, 0, sizeof f);
    f.m = m; f.y0 = row << m->ctb; f.grey = grey; f.moves = m->moves && !m->still;
    if (grey) {
        w(&o, 0, m->extra); wue(&o, 2);
        if (m->sao) w(&o, 0, 2);
        wse(&o, 0);
        if (m->across) w(&o, 0, 1);
        w(&o, 1, 1); while (o.n & 7) w(&o, 0, 1);
        f.c = (cabac){ 0, 510, 0, 1, &o };
        f.split[0] = ctx_init(139); f.split[1] = ctx_init(141); f.split[2] = ctx_init(157);
        f.part = ctx_init(184); f.mpm = ctx_init(184); f.chroma = ctx_init(63); f.cbf_c = ctx_init(94); f.cbf_y[0] = ctx_init(111); f.cbf_y[1] = ctx_init(141);
        for (int x = 0; x < m->cols; x++) { tree(&f, x << m->ctb, f.y0, m->ctb, 0); end_bin(&f.c, x == m->cols - 1); }
        while (o.n & 7) w(&o, 0, 1);
        unit(to, 19, o.p, o.n / 8, NULL, 0);
        return;
    }
    w(&o, 0, m->extra); wue(&o, 1);                          /* P */
    w(&o, (uint32_t)poc, m->poc_bits); w(&o, 1, 1); w(&o, 0, m->set_bits);
    if (m->tmvp) w(&o, (uint32_t)f.moves, 1);
    if (m->sao) w(&o, 0, 2);
    w(&o, 0, 1); wue(&o, f.moves ? 3 : 4); wse(&o, 0);       /* one reference, two merge candidates or one, QP 26 */
    if (m->across) w(&o, 0, 1);
    w(&o, 1, 1); while (o.n & 7) w(&o, 0, 1);
    f.c = (cabac){ 0, 510, 0, 1, &o };
    f.split[0] = ctx_init(107); f.split[1] = ctx_init(139); f.split[2] = ctx_init(126);
    f.skip[0] = ctx_init(197); f.skip[1] = ctx_init(185); f.skip[2] = ctx_init(201);
    f.inter = ctx_init(149); f.parts[0] = ctx_init(154); f.parts[1] = ctx_init(139); f.merge = ctx_init(110); f.which = ctx_init(122); f.rest = ctx_init(79);
    for (int x = 0; x < m->cols; x++) { tree(&f, x << m->ctb, f.y0, m->ctb, 0); end_bin(&f.c, x == m->cols - 1); }
    while (o.n & 7) w(&o, 0, 1);                              /* (the stop bit is the coder's last) */
    unit(to, 1, o.p, o.n / 8, NULL, 0);
}

/* ---- pictures */
static void add(mlp_buf *au, const mlp_buf *n) { static const uint8_t k[4] = { 0, 0, 0, 1 }; put(au, k, 4); put(au, n->p, n->n); }

/* The rows as they came -> with our numbers (and a key picture's as an ordinary one's when it is not whole) */
static void finish(ml_pics *m) {
    static uint8_t t[1 << 20]; static mlp_buf x;
    if (!m->open) return;
    m->open = 0;
    int have = 0;
    for (int r = 0; r < m->rows; r++) have += m->got[r];
    const int whole = have == m->rows;
    /* A start needs a whole key picture; after MLP_WAIT pictures without one, the most of one there is (its holes are mended by the next) */
    if (!m->started && !(m->key && (whole || m->waiting >= MLP_WAIT))) { m->waiting++; goto over; }
    const int as_key = m->key && (whole || !m->started);
    m->poc = as_key ? 0 : (m->poc + 1) & ((1 << m->poc_bits) - 1);
    /* The temporal candidate is switched on or off in every slice, and the standard wants it alike in all of a picture. The goggles' decoder takes that at its word: with a filled row switched on in a picture whose
     * own rows are off, the rows below it came out torn (ffmpeg takes each slice for itself). So ours are as the picture's own; the VTX has it on in all (10,557 of 10,557 recorded) */
    m->moves = m->tmvp;
    for (int r = 0; r < m->rows && !m->key; r++) if (m->got[r] && m->row[r].n <= sizeof t) {
        head h; const size_t n = bare(m->row[r].p + 2, m->row[r].n - 2, t);
        if (head_read(m, t, n, 0, &h) == 0) { m->moves = m->tmvp && h.tmvp; break; }
    }
    m->au.n = 0;
    if (as_key) { add(&m->au, &m->vps); add(&m->au, &m->sps); add(&m->au, &m->pps); }
    for (int r = 0; r < m->rows; r++) {
        if (!m->got[r]) { fill_row(m, r, m->poc, as_key, &x); add(&m->au, &x); m->rows_filled++; continue; }
        if (as_key) { add(&m->au, &m->row[r]); continue; }
        if (m->row[r].n > sizeof t) continue;
        size_t n = bare(m->row[r].p + 2, m->row[r].n - 2, t);
        head h;
        if (head_read(m, t, n, m->key, &h) != 0) continue;
        if (m->key) {
            static wr o;
            o.n = 0;
            w(&o, (uint32_t)h.first, 1); wue(&o, 0);
            if (!h.first) { if (m->dep) w(&o, 0, 1); w(&o, (uint32_t)h.addr, m->addr_bits); }
            w(&o, 0, m->extra); wue(&o, 2);
            w(&o, (uint32_t)m->poc, m->poc_bits); w(&o, 1, 1); w(&o, 0, m->set_bits);
            if (m->tmvp) w(&o, (uint32_t)(m->moves && !m->still), 1);
            if (m->sao) { w(&o, h.sao[0], 1); w(&o, h.sao[1], 1); }
            wse(&o, h.qp);
            if (m->across) w(&o, (uint32_t)h.across, 1);
            w(&o, 1, 1); while (o.n & 7) w(&o, 0, 1);
            unit(&x, 1, o.p, o.n / 8, t + h.body, n - h.body);
        } else {
            for (int i = 0; i < m->poc_bits; i++) {
                const size_t at = h.poc_at + (size_t)i; const uint8_t b = (uint8_t)(0x80 >> (at & 7));
                if (m->poc >> (m->poc_bits - 1 - i) & 1) t[at >> 3] |= b; else t[at >> 3] &= (uint8_t)~b;
            }
            unit(&x, 1, t, n, NULL, 0);
        }
        add(&m->au, &x);
    }
    m->started = 1;
    m->waiting = 0;
    m->pictures++;
    if (m->key) { m->keys++; m->keys_mended += !whole; }
    m->out(m->au.p, m->au.n, as_key, m->ctx);
over:
    m->stamped = 0;
    memset(m->got, 0, sizeof m->got);
}

static void nal(ml_pics *m, const uint8_t *p, size_t n) {
    while (n && !p[n - 1]) n--;
    if (n < 4 || (p[0] & 0x81) || p[1] != 1) { m->odd++; return; }
    const int t = p[0] >> 1;
    if (t == 32 || t == 33 || t == 34) {
        mlp_buf *b = t == 32 ? &m->vps : t == 33 ? &m->sps : &m->pps;
        finish(m);
        if (b->n != n || memcmp(b->p, p, n)) { set(b, p, n); params(m); if (t != 32) m->started = 0; }
        return;
    }
    if (t == 40 || t == 39 || t == 35) {                      /* the VTX's notes before a picture's first slice (39) and behind its last (40) */
        uint8_t b[40]; const size_t k = bare(p + 2, n - 2 > 36 ? 36 : n - 2, b);
        if (t == 39) finish(m);
        const uint8_t *q = t == 39 ? b + 19 : b + 11;         /* type 5, size, 16 bytes of a name (the last three: 2a and the picture's number), 04, the time; behind it the time is in the name */
        if (t != 35 && k >= (t == 39 ? 23u : 19u) && b[0] == 5 && b[2] == 0xff && b[3] == 0xff && (t == 39 ? b[1] == 0x19 && b[18] == 4 : b[1] == 0x11) && (t == 39 || m->open)) {
            m->capture = (uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24;
            m->stamped = 1;
        }
        if (t != 39) finish(m);
        return;
    }
    if ((t != 1 && t != 19 && t != 20) || !m->ok) { m->odd++; return; }
    uint8_t s[24]; head h; const int key = t != 1; const size_t k = bare(p + 2, n - 2 > 24 ? 24 : n - 2, s);
    if (head_read(m, s, k, key, &h) != 0) { m->odd++; return; }
    fine(m, s, k, key, &h);
    const int row = h.addr / m->cols;
    if (m->open && (key != m->key || h.poc != m->src_poc || row <= m->last_row)) finish(m);
    if (!m->open) { m->open = 1; m->key = key; m->src_poc = h.poc; }
    m->last_row = row;
    if (set(&m->row[row], p, n) == 0) m->got[row] = 1;
}

/* A block's bytes, next to the ones before (or behind a hole) */
static size_t start(const uint8_t *p, size_t n, size_t i) { for (; i + 3 <= n; i++) if (!p[i] && !p[i + 1] && p[i + 2] == 1) return i; return (size_t)-1; }
static void give(ml_pics *m, const uint8_t *d, size_t n) {
    if (m->in.n > 1u << 20) { m->in.n = 0; m->synced = 0; }
    put(&m->in, d, n);
    size_t a = start(m->in.p, m->in.n, 0), b;
    if (a == (size_t)-1) { if (!m->synced && m->in.n > 2) { memmove(m->in.p, m->in.p + m->in.n - 2, 2); m->in.n = 2; } return; }
    m->synced = 1;
    while ((b = start(m->in.p, m->in.n, a + 3)) != (size_t)-1) { nal(m, m->in.p + a + 3, b - a - 3); a = b; }
    /* its note behind a picture is always 22 bytes: with all of them here the picture is done, no wait for the next block */
    const uint8_t *q = m->in.p + a + 3; const size_t left = m->in.n - a - 3;
    if (left >= 22 && q[0] == 0x50 && q[1] == 1 && q[2] == 5 && q[3] == 0x11) { finish(m); a += 25; m->synced = 0; }
    memmove(m->in.p, m->in.p + a, m->in.n - a);
    m->in.n -= a;
}
static void hole(ml_pics *m) { m->in.n = 0; m->synced = 0; }

void mlp_gap(ml_pics *m) {
    for (int i = 0; i < 256; i++) m->wait[i].have = 0;
    memset(m->gone, 0, sizeof m->gone);
    m->next = m->top = -1; m->far = 0;
    hole(m);
}
void mlp_part(ml_pics *m, int seq, const uint8_t *d, size_t n, const uint16_t (*run)[2], int runs) {
    if (n > MLP_BLOCK || runs < 0 || runs > MLP_RUNS) return;
    for (int r = 0; r < runs; r++) if (run[r][0] > run[r][1] || run[r][1] > n || (r && run[r][0] < run[r - 1][1])) return;     /* (found by a fuzz test) */
    int64_t at = m->top < 0 ? seq : m->top + (int8_t)(uint8_t)(seq - (int)(m->top & 255));
    if (at >= m->next || m->top - at <= MLP_FAR) m->far = 0;
    else if (++m->far == 3) { mlp_gap(m); at = seq; }
    if (m->next < 0) m->next = at;
    if (at < m->next || (m->wait[at & 255].have && (runs || !m->wait[at & 255].runs))) {
        m->doubles++;
        if (at < m->next && m->gone[at & 255]) { const int64_t by = m->top - at; m->late++; m->behind[by < 16 ? by : 16]++; }
        m->gone[at & 255] = 0; return;
    }
    if (at > m->top) m->top = at; else { m->mended++; m->behind[m->top - at < 16 ? m->top - at : 16]++; }
    m->blocks++;
    m->wait[at & 255].have = 1; m->wait[at & 255].n = (uint16_t)n; m->wait[at & 255].runs = (uint8_t)runs;
    if (runs) memcpy(m->wait[at & 255].run, run, (size_t)runs * sizeof *run);
    memcpy(m->wait[at & 255].d, d, n);
    while (m->next <= m->top) {
        const int have = m->wait[m->next & 255].have, parts = m->wait[m->next & 255].runs;
        if (!have || parts) {
            if (m->top - m->next < m->depth) return;
            m->lost += !have; m->parts += have; m->gone[m->next & 255] = 1;
            if (!have || m->wait[m->next & 255].run[0][0]) hole(m);
            for (int r = 0; have && r < parts; r++) {
                const uint16_t *x = m->wait[m->next & 255].run[r];
                give(m, m->wait[m->next & 255].d + x[0], (size_t)(x[1] - x[0]));
                if (x[1] < m->wait[m->next & 255].n) hole(m);
            }
            m->wait[m->next & 255].have = 0;
        } else {
            m->wait[m->next & 255].have = 0; m->gone[m->next & 255] = 0;
            give(m, m->wait[m->next & 255].d, m->wait[m->next & 255].n);
        }
        m->next++;
    }
}

void mlp_block(ml_pics *m, int seq, const uint8_t *d, size_t n) { mlp_part(m, seq, d, n, NULL, 0); }

void mlp_reset(ml_pics *m) {
    for (int i = 0; i < 256; i++) m->wait[i].have = 0;
    m->next = m->top = -1;
    hole(m);
    m->open = m->started = 0;
    memset(m->got, 0, sizeof m->got);
}
int mlp_init(ml_pics *m, mlp_out out, void *ctx) { memset(m, 0, sizeof *m); m->out = out; m->ctx = ctx; m->next = m->top = -1; m->depth = MLP_DEPTH; return 0; }
void mlp_free(ml_pics *m) {
    mlp_buf *b[] = { &m->in, &m->vps, &m->sps, &m->pps, &m->au };
    for (size_t i = 0; i < sizeof b / sizeof *b; i++) { free(b[i]->p); b[i]->p = NULL; b[i]->n = b[i]->cap = 0; }
    for (int i = 0; i < MLP_ROWS; i++) { free(m->row[i].p); m->row[i].p = NULL; m->row[i].n = m->row[i].cap = 0; }
}
