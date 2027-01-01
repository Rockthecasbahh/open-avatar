/*
 * fpvos_cmd_mllink.c — `fpvos_view ml-link`: the goggles take the Walksnail Moonlight VRX's part in linking (test B2).
 * The VRX is the timing master: it beacons every 7,163.05 us on its own clock and the VTX locks onto it. So we beacon from our own
 * schedule, build each message live (ml_link.h: waiting with our clock, then naming the VTX, states 02, 03, 04) and each burst live
 * (ml_burst.h, from dsp/moonlight/ml_tables.py), and listen for the VTX where it puts its burst after ours.
 *
 *   fpvos_view ml-link --tables=FILE [--seconds=N] [--period-us=7163.05] [--delay-us=5874.14] [--win-us=150] [--hear=5]
 *                      [--lose=210] [--vtx=1902abcd] [--own=8006021902 1234] [--settings=abbf41] [--quality=a069]
 *                      [--carrier-hz=-997500] [--mhz=5842] [--ant=1] [--rms=500] [--live-tx [--tx-gain=0x00]]
 *                      [--dump=FILE [--dump-at=SECONDS]] [--wide-out=FILE --wide-at=SECONDS [--wide-n=6] [--wide-rate=44]]
 *                      [--view | --view-now] [--view-dsp=0|1] [--row0-us=1142.40] [--view-out=FILE] [--ctl] [--no-lease]
 * --ctl (the session's menu and feed row, avatar_session.c): orders come on stdin, a line each, "NUMBER cam COMMAND VALUE | size W H FPS | power V |
 * standby 0|1 | bind | cancel", and a line "ml-status key=value ..." goes out four times a second. --no-lease: the session holds the GUI's lease.
 * --scan=5738,5773,...: first, with the transmitter off, how busy the air is there (a line "ml-scan mhz=.. db=.. busy=.." each), then on as usual.
 * --view (ml-view, C2 step 5): once the VTX is linked (--view-now: at once, for the bench) the bridge goes over to Moonlight mode: its
 * 22.4 MS/s ring follows the VTX's 50 rows after each of our beacons (row 0 --row0-us after it), the DSP's burst program measures each
 * row (--view-dsp=0: the bridge looks at a few samples itself) and a slot per cycle comes back; HEVC 1920x1080 decoder and panel open.
 * Stage A: no decoding on the DSP yet, so the panel stays dark. The VTX counts as heard when 40 of its 50 rows are 4x two quiet windows after them
 * (stray 5.8 GHz traffic: at most 30 rows of a cycle in 6,851 bench cycles, the VTX's burst fills all). --view-out: the cycles' numbers to FILE (ML_VIEW_WORDS words each).
 * --dump saves 1.1 s of the stream (24.6 MB): 0.25 s before and 0.85 s after the first long (VTX-like) burst at any phase, or --dump-at.
 *
 * --delay-us: from the VTX's burst start (our mark) to our next burst, as measured with the VRX; so the VTX is looked for
 * period - delay after each of our bursts. Without --live-tx nothing is transmitted (a program that leaves the transmitter
 * off). With it: chain 0, gain within AR8030_S2_TX_GAIN_SAFE_MIN..MAX; the L1C stops 200 ms after our last heartbeat.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sched.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_stream.h"
#include "ml_pics.h"
#include "ml_rate.h"
#include "ml_margin.h"
#include "ml_channel.h"
#include "ml_width.h"
#include "ml_heard.h"
#include "ml_follow.h"
#include "ml_ear.h"
#include "ml_hear.h"
#include "ml_doubt.h"
#include "ml_level.h"
#include "fpvos_burst.h"
#include "fpvos_osd_link.h"
#include "ml_osd.h"
#include "ar8030_tx.h"
#include "fpvos_session.h"
#include "fpvos_tx_sched.h"
#include "fpvos_view_internal.h"
#include "ml_bank_host.h"
#include "ml_wide_host.h"
#include "ml_burst.h"
#include "ml_ctl.h"
#include "ml_heat.h"
#include "ml_link.h"
#include "ml_mark.h"
#include "ml_read.h"
#include "s2_loader.h"
#include "video_out.h"

#define MLK_START_US    300000u     /* Moonlight mode has not begun so long after it was asked for: it will not */
#define MLK_N          11264u                 /* samples a burst slot, 11.2 MS/s (the burst is MLB_LEN) */
#define MLK_TX_HZ      11.2e6
#define MLK_TPS        (122880.0 / 5600.0)    /* ticks a sample at 5.6 MS/s */
#define MLK_WRAP       ((int64_t)AR8030_BB28_PERIOD_TICKS)
#define MLK_LEAD_US    30000.0
#define MLK_BODY       4.0                    /* a VTX burst's body over the gap after it */
#define MLK_T20        7163.05                /* us, the cycle at 20 MHz */
#define MLK_T40        6968.8                 /* and at 40 ("short frame", byte 10 bit 7): 69,688.2 us over ten cycles of the VRX, 62,719.0 over nine of the VTX (2026-12-28) */
#define MLK_PRE        250                    /* --dump: slots kept from before the trigger (1 ms each) */
#define MLK_POST       850                    /* and after it: 1,100 slots, 24.6 MB, within the goggles' 32 MB /tmp; held in memory, written at the end */
#define MLK_PEND       64
#define GAPS           12                     /* --view-away */
#define MLK_WIDE_PARTS 6u
#define MLK_WIDE_BYTES 358400u                 /* 89,600 samples, 4 ms at 22.4 MS/s, int16 I and Q */
#define MLK_WIDE_HEAD  64u                     /* the first part's slot header, as the bridge wrote it */
#define MLK_RUN_US     5.0                    /* a run of VTX marks agrees within this */
#define MLK_KEEP_US    10.0                   /* once heard, a mark counts only this near the VTX's offset */
#define S2_DUPLEX_OP_ML 11u                   /* the bridge's Moonlight mode (ap_fpvos.c): a0 = 1 on, | 2 the DSP measures; a1 = row 0, ticks / 256 */
#define ML_VIEW_MARK   0x4d000000u
#define ML_VIEW_ROWS   50
#define ML_VIEW_HEAD   32
#define ML_VIEW_WORDS  (ML_VIEW_HEAD + 4 * ML_VIEW_ROWS)
#define ML_VIEW_KEEP   8192                    /* cycles --view-out keeps: 58 s, 7 MB */
#define MLX_MARK       0x4d57u                 /* 40 MHz: a slot of soft values, or a cycle's numbers (ap_fpvos.c mlx_*) */
#define MLX_RING       0x732f0000u             /* the bench's still ring: the bridge's IQ ring */
#define MLK_PTS_AT     0x2C000u                /* --view-points: the DSP's planes (checked in main: PTS_PLANES), five rows of six: the value I of ten symbols */
#define MLK_PTS_LEN    (5u * 6912u)
#define ML_DEC_AT      0x1000u                 /* --view-decode: the bridge's decoding words in the slot, then the banks (ap_fpvos.c ml_fill()) */
#define ML_DEC_MARK    0x4d4c4442u
#define ML_BANK_STEP   0x2100u
#define ML_RAW_HEAD_AT 0x9fc0u                  /* --view-raw: the raw window's numbers (16 words), then its samples */
#define ML_RAW_AT      0xa000u
#define ML_RAW_BYTES   (8u * 2560u)
#define ML_RAW_MARK    0x4d4c5257u
#define ML_RAW_LONG_HEAD 0x0f80u                /* --view-raw-long: antenna 0, 14,336 samples at slot + 0x1000 */
#define ML_RAW_LONG_AT 0x1000u
#define ML_RAW_LONG_BYTES (4u * 14336u)
_Static_assert(ML_DEC_AT + 64u + 4u * ML_BANK_STEP <= S2_FIQ_SLOT_BYTES, "the banks in a slot");
_Static_assert(MLK_N * 4u / 4u <= S2_DUPLEX_MAX_CHUNK, "one write too long");
_Static_assert(MLB_LEN <= MLK_N, "burst longer than its slot");

typedef struct {
    mlb_tables   tb;
    mll_vrx      vrx;
    ar8030_ci16  iq[3][MLK_N];               /* by the burst's number: two may still be on their way when the third is made */
    uint32_t     made_seq; int made, late_make;   /* the next burst is made already (--view-late-make: only once its slot is free, as before) */
    int          bench, bench_sent, make_next;
    ar8030_ci16  iq_unused[1][4];               /* the burst staged in each slot */
    float        co[MLB_LEN], si[MLB_LEN];   /* carrier */
    double       rms;
    ml_mark      mark;
    int          have_slot;
    int64_t      tick, idx, idx_tick0;
    uint64_t     ml_us; int64_t ml_tick;       /* the first slot of Moonlight mode: the CPU's time and the radio's */
    int          else_on; double else_r;       /* the VTX seen elsewhere than kept: how often in a row, where */
    double       period;                     /* ticks */
    double       vtx_off;                    /* ticks from our burst's start to the VTX's */
    int          win;                        /* samples */
    int64_t      anchor;                     /* unwrapped on-air tick of seq 0 */
    int64_t      chk;                        /* the next cycle to look for the VTX in */
    int          hear, lose, run_on, run_off;/* cycles in a row with / without the VTX */
    double       run_r, vtx_r;               /* offset (us) of the run's last mark; of the VTX once heard */
    uint8_t      vtx[4];
    uint32_t     slot_addr[2], period_q8;
    uint32_t     next_seq;
    int          stage_part, last_state, last_linked;
    uint32_t     stage_seq;
    s2_sched_tlm tlm;
    int          tlm_ok, started;
    mlh_heat     heat; int heat_add; uint64_t heat_log;    /* how hot the goggles' radio is; --heat-add, bench: so much more is said */
    uint64_t     last_hb, t0_us, end_us, next_print, dump_from;
    uint32_t     staged, slots_seen, slots_missed, slots_stale;
    uint32_t     seen_s, looked_s, seen, looked;  /* VTX found / looked for, since the last status line and in all */
    double       res_s, res2_s;              /* its offset from where we expect it, us */
    int16_t     (*ring)[2 * AR8030_SLOT_OUT];   /* --dump: [0, MLK_PRE) the last slots before the trigger, round; then MLK_POST after */
    uint32_t    (*ringh)[4];
    uint32_t     ring_n, post_n;
    int          trig;
    /* --wide-at: 4 ms snapshots of one antenna at 22.4 MS/s (the bridge's bench capture), for the VTX's whole signal */
    uint64_t     wide_from;
    int          wide_want, wide_asked, wide_back;   /* snapshots wanted; 1: asked for; 1: asked to stop */
    int          wide_loud, wide_lpf, wide_got, wide_part, wide_44, wide_q;   /* wide_44: 2 ms at 44.8 MS/s instead, for a signal of 40 MHz */
    uint8_t     *wide;                           /* [wide_want][MLK_WIDE_HEAD + MLK_WIDE_BYTES] */
    const char  *wide_out;
    uint64_t     wide_every;                     /* --wide-every: us between rounds; 0: one round */
    int          wide_round;
    /* --widen=S[,S2]: S seconds after the link stands the VTX is asked for 40 MHz, as its VRX does in High on CH1, CH2 and CH3 (ml_link.h: mll_change()), S2 seconds later for 16-QAM there. At the end, or if the link is lost: 20 MHz again. */
    int          dump_only_at, widen_dry;
    double       widen_s, widen16_s, widen_rec, swap; int wide_on, widen; uint64_t swap_t0, swap_end, swap_df, swap_wf; uint64_t widen_us;
    double       pend[MLK_PEND];             /* long bursts anywhere, waiting for their gap to be in */
    int          n_pend;
    uint32_t     any_s, any;                 /* long (VTX-like) bursts at any phase */
    double       any_ph;                     /* phase of the last, us after our burst's start */
    FILE        *dump;
    /* --view: Moonlight mode */
    int          view, view_dsp, view_asked, view_on;   /* 1: once linked, 2: at once; the DSP measures; asked for; its slots come */
    uint32_t     view_q8;                    /* row 0 after our beacon, ticks / 256 */
    uint32_t     v_why, v_rearm;
    uint64_t     asked_us;                       /* Moonlight mode asked for; so often in a row nothing came */
    int          no_start;
    uint32_t     v_cycles, v_last, v_gaps, v_dsp, v_late0, v_skip0, v_snap0;
    uint32_t     v_cycles_s, v_late_s, v_worst_s, v_took_s, v_mean_s, v_hung, v_skipped, v_resnaps, v_late, v_fires, v_misses, v_mlate;
    int32_t      v_dmin, v_dmax;
    double       v_pw_s[4], v_quiet_s, v_heard_s;
    int          four, noalign, four_sent;       /* all four antennas (OP_ML 0x8F) */
    uint64_t     ok_us;                              /* when the last good bank was seen (ctl_status(), four times a second) */
    double       v4_s[4], v4_q_s[4]; uint32_t v4_n, v4_off, v4_offw; int v4_ants, v4_ants_said, v4_ant, v4_place, v4_err; uint32_t v4_w[4];
    fpvos_video_out *vout;
    uint32_t    *v_keep;                     /* [ML_VIEW_KEEP][ML_VIEW_WORDS] */
    /* --view-decode: the DSP decodes the VTX's banks (ml_burst4.bin); their video to the panel */
    uint64_t     silent_us;                  /* no beacons until then: mlk_silence() */
    int          hurt;                    /* bench, --view-leave-hurt=N: the next N captures do not start */
    uint64_t     leave_us, leave_at;      /* bench, --view-leave=MS: Moonlight mode left so long after it came on, entered again 0.3 s later, over and over */
    int          carrier_s; double lost_at;  /* seconds in a row of bursts, but none where the VTX would be; bench: the link given up at (s) */
    int          view_dec, step_sent, view_back, view_rounds, raw_sweeps, raw_sent, raw_long;
    FILE        *raw, *cap, *rb, *dm;        /* --view-raw; --view-bank-capture; --view-readback; --view-dmem */
    int          dm_sent; uint32_t dm_got; uint64_t dm_at;
    FILE        *pts; uint32_t pts_got, pts_seq;    /* --view-points: a bank's soft values as the DSP left them, each cycle, with the cycle's numbers */
    FILE        *save;                       /* --view-save: every picture sent to the panel (Annex B), for the PC; into a pipe without an end */
    int          save_pipe;
    uint32_t     saved;
    int          rb_n, rb_row, rb_sent, rb_pair;
    uint32_t     rb_got;
    int          cap_n, cap_bank, cap_ant, cap_sent, ml_ant, ant_sent, margin, margin_sent;
    int          sweep[8], sweep_n, sweep_i; uint64_t sweep_at;
    int          shift[8], shift_n, shift_i; uint64_t shift_at;
    int          mod, mod_sent;                /* bits of a tone asked for: 2, 4, 6; its number of pairs is sent before Moonlight mode */
    uint32_t     looks;
    ml_doubt     dt;                         /* which rate comes, if the VTX may not have heard the order */
    int          mk_mod, mk_next, mk_in, mk_old;     /* the rate the pretended VTX sends at; the one it heard of, in so many calls */
    float        rx_db, up_db; int up_n;                          /* how well we hear it; how much better it hears us */
    uint32_t     ear_seq; int ear_late, mk_miss, mk_rn, mk_err; double mk_db;
    int          mod_dsp, mod_mark; uint32_t mod_seq, mod_lost;   /* the one the bridge decodes; the next beacon is the first to ask for the new one; which that was */
    ml_rate      rate; int rate_on, mod_bench; uint64_t mod_bench_us;
    uint32_t     busy_us;                    /* --bench-busy: a cycle's banks take the CPU at least so long */
    uint64_t     work_s, make_s; uint32_t work_n, work_most, make_n, make_most;   /* the CPU's time for a cycle's banks, and for a beacon */
    uint64_t     d_pass_s; uint32_t d_pass_n;  /* passes of the error correction, banks counted */
    int          skip, skip_sent, pool, pool_sent;   /* (--view-pool=N: passes a bank job) */   /* --view-skip-banks=MASK: banks (bit k) the DSP does not decode */   /* --view-shift-sweep: the row windows moved by N samples, each for 6 s */   /* --view-gain-sweep: antenna 0's gain steps, each for SWEEP_US */
    uint32_t     cap_got;
    uint32_t     raw_n, raw_late;
    uint64_t     s04_us, view_delay_us;       /* when state 04 began (0: not in it); --view-delay */
    int32_t      ml_step;                    /* the VTX's carrier, 1/2^32 of a turn a sample at 22.4 MS/s */
    ml_pics      pics;                       /* the blocks in order, their lost strips filled */
    uint64_t     block_us;                   /* when the last one came */
    int          agc, agc_step[4], agc_due;  /* each antenna's gain by its rows' level; 2: only up again, the radio core's own control goes on */
    uint32_t     agc_was;                    /* the gains a second ago */
    ml_margin    mar; int rule; uint32_t mar_none;       /* the bitrate by how hard the decoding is (ml_margin.h); 0: only by the banks lost, as until 0.8.7 (--view-rule=0) */
    /* tests (--view-plan=FILE): lines "SECONDS STEPS DSP RULE RATE", from the first picture on: the antennas' gains so many steps of 2 dB below what they were (-1: by themselves), so that the
     * signal gets weaker while nothing moves; DSP 1: weak pairs believed less than they should be, as until 0.8.7; RULE as above; RATE 2, 4, 6 held, 0: the rule's.
     * A sixth word 0..3: one antenna alone, STEPS is its gain step itself (45 - 2 STEPS dB), the others stay as they were */
    struct { double at; int steps, dsp, rule, rate, ant; } plan[400]; int plan_ant, plan_n, plan_i, plan_due, plan_steps, plan_dsp, plan_rate; uint32_t plan_base; uint64_t plan_t0;
    double       snr_s; uint32_t snr_n;      /* a second's signal over the quiet rows, without the antennas' own offsets */
    uint32_t     still_n, still_old, still_many; double still_all, still_most;   /* banks since the last picture, those with old blocks; how often no new picture came for over 60 ms, how long in all */
    FILE        *joint;                      /* --view-joint=FILE: 42 words a cycle: its number, the time in ms, gains, place's antenna, weights, then the radio core's v[160..193] */
    FILE        *trace;                      /* --view-trace=FILE: 64 bytes a cycle (48 before) */
    uint32_t     lost_n, lost_run, lost_runs[6], lost_shown;   /* cycles with nothing readable, and how many in a row */
    int          cap_lost, weigh, fine, part; FILE *cyc;     /* --view-weigh; --view-cycles */
    uint32_t     d_kok_s[4], d_kpass[4], d_kpass_n;
    double       d_lag[52]; uint32_t d_lag_n;   /* each row's lag when taken, summed this second (samples) */   /* passes given, by bank (summed over cycles) */   /* corrected this second, by bank of the cycle */
    uint32_t     d_kin[4], d_kseen[4], d_kok[4], d_kbad[4];   /* by bank 0..3 of the cycle: sent, unpacked, corrected, words failing */
    uint32_t     d_go_s, d_rows_s, d_rtook_s, d_btook_s, d_banks_s, d_ok_s, d_bad_s, d_recbad_s, d_video_s, d_pics_s, d_keys_s;
    uint32_t     d_banks, d_ok, d_pics, d_gaps, d_video;
    /* the panel's own thread: a queue of pictures */
    pthread_t       q_th;
    pthread_mutex_t q_mu;
    pthread_cond_t  q_cv;
    uint8_t        *q_buf[8];
    uint64_t        q_cap_us[8];             /* when the camera took it, its clock, 0: not known */
    uint64_t        q_taken[8];              /* the same on our monotonic clock */
    uint64_t        cap_us;                  /* the last picture's; and how far apart they are: counts of 1/60 and others */
    uint32_t        cap_last, cap_n60, cap_odd; int cap_have, follow, locked60;
    size_t          q_len[8], q_cap[8];
    int             q_key[8], q_head, q_n, q_stop, q_on, q_wait_key;
    uint32_t        q_dropped, q_dropped_s, q_slow;
    int          d_seq;
    int32_t      d_turned, d_cfo;
    uint32_t     v_gain;                      /* the receiver's gain steps (ant 0 | ant 1 << 8) */             /* the bridge's carrier (turn steps) and its last measured correction */
    double       d_p0_s;
    /* --ctl */
    int          ctl, lease;
    char         ctl_buf[512]; size_t ctl_n; uint64_t ctl_at, st_at;
    mlc_cmd      cmd; int cmd_id, cmd_state; uint16_t cmd_seq;   /* the order under way, or the last one: its number, how it stands (MLC_*, CTL_REFUSED) */
    char         ctl_wait[8][64]; int ctl_waits;                 /* orders that came meanwhile */
    uint32_t     size_no; int size_due, size_sent;               /* the VTX's picture has a new size: it waits for this number; we asked for one */
    uint64_t     size_us, size_said_us, pic_us;                  /* its last message, our last confirmation, the last picture */
    mlc_report   air; uint64_t air_us;                           /* the VTX's last report */
    int          card_rec, card_room, card_n;                    /* its recording and its card as logged last */
    struct { uint32_t sum, kind; } odd[32]; int odd_n;           /* messages that are not read and were logged */
    uint8_t      air_vtx[4], air_gog[4]; int air_named, pic_w, pic_h, pic_fps;
    double       clk_off; int64_t clk_tick; uint64_t clk_us; int clk_have;   /* our clock (the radio's ticks) against CLOCK_MONOTONIC, us; the least delay of the slots */
    pthread_mutex_t lat_mu; struct { uint64_t pts, taken; } lat[64]; uint32_t lat_n;   /* pictures at the decoder: when the VTX took them, on our monotonic clock */
    double       lat_ms; uint64_t lat_us;
    struct { uint32_t n, known; double way, dec, pan, all, dec_most, all_most; uint64_t at; } lp;   /* the delay's parts since the last log line, ms */
    double       dist_t, dist_ref, dist_m; int dist_n; uint64_t dist_on_us;   /* the rows' place, samples: now, where it linked first; metres from there */
    uint32_t     h_ok[5], h_video[5], h_pics[5]; uint64_t h_us[5]; int h_n;   /* quarter seconds back: banks, bytes, pictures */
    double       level;                                          /* the best antenna, dB, without its gain */
    int          dec_w, dec_h; pthread_mutex_t vo_mu; int vo_mu_on;
    uint64_t     resized_us; int resized_rec;                    /* when the VTX announced the size or rate it was told; 1: it was the one it records at */
    /* --hunt: the VTX called on one channel after the other until it answers */
    uint32_t     hunt[8]; int hunt_n, hunt_i, hunt_left, hunting, hop, hunt_view, hunt_hushed; uint64_t hunt_until, hunt_most; double hunt_each;
    int          q_big[8];                                       /* the picture's height */
    /* pairing (ml_ctl.h): snapshots at 22.4 MS/s while the VTX answers, read by a thread of their own */
    mlc_pair     pair; int pair_shown;
    int          who_none;                   /* told that a VTX is heard while none was ever bound */
    mlc_who      who;                        /* which VTX answers: read before it is named, by the same thread */
    int          rd_want, rd_on; uint32_t rd_part; int16_t *rd_iq[2]; int rd_fill;
    pthread_t    rd_th; int rd_th_on; pthread_mutex_t rd_mu; pthread_cond_t rd_cv; int rd_full, rd_stop;
    struct { uint8_t g[4], v[4]; } rd_id[8]; int rd_ids; uint32_t rd_done, rd_right, rd_came, rd_most, rd_heard, rd_kept; const char *rd_keep; uint64_t rd_us; double rd_db, rd_cfo;
    int16_t      *rd_play; int rd_play_n;    /* --view-bind=FILE, bench */
    double       late; int late_n, taken;    /* --view-bind-late=S,N, bench: a VTX that knows us, its button pressed S s after BIND; until then FILE's first N pieces, then the others */
    uint32_t     v_kept;
    const char  *view_out;
    /* 40 MHz, 50 Mbit/s: the DSP does the rows, the correction is here, on threads of its own (ml_wide_host.h) */
    int          xw, xw_sent, x_on, x_threads;             /* this stream's Moonlight mode is the 40 MHz one; the bridge told; its slots come */
    /* the channel: which are allowed, what is known of them, and a move under way: 1 the count runs, 2 the stream starts again there, 3 the picture is waited for */
    int          fcc, auto_ch; mlc_seen ch[MLC_CHANNELS]; mlc_watch watch;
    struct { int step, from, to, keep, soon; uint64_t at; int32_t since; int64_t anchor, tick; uint64_t tick_us; double seq;
             uint32_t after; int due; uint64_t asked, there, right;       /* after: the first beacon that belongs there; there: we are on the new channel since; right: the first bank read that was sent there */
             int hop, autom, flip, turns, look, seen; uint64_t first; int home; uint64_t unsure; } mv;   /* within the stream; by itself; to be turned round; how often it has been; cycles since we came, with the VTX; when we first came */
    int          again;                      /* linking anew at 40 MHz after a loss: Moonlight mode at once */
    int          slow_first;                 /* linked anew after a loss: QPSK at once, as soon as its rows are there (mar_cycle()) */
    float        sig_db; int sig_low;        /* row 0 over the quiet row, followed over some cycles; too low for the rate that runs (ml_margin.h) */
    double       lev_sig, lev_noi; int lev_have, lev_fade, lev_noisy;     /* the signal and the noise before the gain, dB, over the good cycles; now far below / above that */
    uint8_t      trail[32]; uint32_t trail_n, trail_at;                   /* the banks right of the last cycles; the cycle of a change, whose neighbours are printed */
    int          stay, mock_ch, rf_ch;                                    /* bench: so many changes the pretended VTX does not follow; where it is and where we are, + 1 */
    uint32_t     hop_said; int hop_known, move_slow;   /* the radio's last word on a change within the stream; bench: always with a new stream */
    mlwh_pool    xp;
    int          dsp20;                                    /* --view-dsp20: 20 MHz corrected on the DSP, as until 0.9.3 */
    uint8_t     *x_ring; size_t x_ring_n, x_ring_at;       /* --view-wide-ring: a recorded bank for the bridge's ring, for the bench */
    uint8_t     *x_rings[2];                               /* and one for 20 MHz, --view-wide-ring20 (as long); [1] at 40 MHz */
    FILE        *x_save; int x_saved, x_save_n;            /* --view-wide-save: banks as they were read */
    FILE        *x_raw; int x_raw_n;                       /* --view-wide-raw: two bursts' slots as they came, from the 200th cycle on */
    /* --wide: Standard at 50 Mbit/s. The width by itself (ml_width.h), the rate at 40 MHz by cycles (the correction ends in its own time) */
    int          mock, mock_n;                /* --view-mock */
    /* --view-away=FROM,FOR[,FROM,FOR...]: in that time something is in the way. With the pretended VTX: it is not there; at 40 MHz noise looks like it in 17 of 100 cycles, as it did live. With a real one we
     * send nothing and take nothing for read, which is the same for both sides */
    double       away_from[GAPS], away_for[GAPS]; int away_n, gap_i, gap_drop, gap_said; uint64_t gap_end;
    uint64_t     called_us;                   /* lost, and called anew at once, since; 0: a silence came first */
    int          quick_ok; uint32_t losses;   /* --view-quick */
    int          here40; uint32_t here_n;     /* lost at 40 MHz: called again in the running stream; so many calls since */
    ml_ear       ear; int ear_ok, ear_lead, ear_seen; mle_try ear_try; char ear_as[GAPS + 1], kind; uint32_t ears; float co2[MLB_LEN], si2[MLB_LEN]; int co2_hz;      /* does the VTX hear us, and what each call tries if not (ear()); --view-ear */
    int          x_cycle, x_from;            /* the last cycle that ended; banks up to that one belong to an old link */
    struct { double at, hz, w, f; } mk[GAPS]; int mk_n; double mk_at, mk_hz, mk_w, mk_f; uint64_t mk_heard, mk_word; int mk_due, mk_gap, mk_sum;      /* --view-deaf: the pretended VTX after each --view-away */
    char         airs[700]; int airs_n;       /* this second's reports of the VTX on how it hears us */
    ml_hear      hr; int hear_n;              /* on which carrier a deaf one hears us (ml_hear.h); cycles since the search began */
    int          mk_same, mk_lock, mk_new; uint32_t mk_pipe; double mk_prev;    /* the pretended VTX: the same call so often; locked on; new blocks now; those to come */
    mlf_search   seek; double fo_home; int fo_known; double mk_row;      /* the same while a deaf one is being looked for; its place while it heard us; bench: where the pretended VTX's rows are */
    ml_follow    fo; int fo_ask, fo_off, drift, mock_moved; double drifted; uint64_t fo_us; uint32_t x_tx;       /* where the VTX is against our calls (ml_follow.h); samples our calls are to be moved by; --view-follow=0; --view-drift: the pretended VTX's */
    int          wide_ok; ml_width w; uint64_t x_on_us, x_right_us, w_change; double dist_base;     /* w_change: the width is being changed because it was asked for, since */
    struct { uint32_t cycle; int used, banks, right, said, go, mod, over; float passes, best; int put, put_n, blank, rmod, mixed; uint32_t s[4], q[4], gain, p0, quiet; uint8_t seq[4], seqs, news; int turned, cfo; } x_cyc[16];      /* go: 1 read, row 0 not standing out; 3 it did */
    uint32_t     x_tried_s, pull_most, bank_most, miss_seen, miss_said; uint64_t pull_us;     /* the longest time between two looks at what is to be sent; beacons left out until now */
    char         when[640]; int when_n;       /* this second's banks that could not be read: when their last piece came (0.1 ms), which of the four, words wrong */
    uint8_t     *x_play; int x_play_n, x_play_at, x_spoil[4], x_spoil_on, x_spoil_ch;          /* bench, --view-wide-play: banks received live (--view-wide-save) in place of what comes out, so that the video path is as busy as with a VTX */
    uint32_t     x_row0_q8, x_edge[2]; int x_read, x_ever;             /* row 0 at 40 MHz; the guard's edges, cycles summed up; a burst has been read, since the mode is on; ever */
    uint32_t     x_dead, x_like;            /* cycles since the last bank read right, and in how many of them the rows stood out (mlc_nobody()) */
    int          x_none, x_seek; uint32_t x_ok, x_cycles, x_seen_ok;   /* bursts in a row nothing of which could be read: the rows' place is looked for */
    uint64_t     v20_us, v20_right_us;                      /* Moonlight mode on at 20 MHz since; the last bank read there */
    uint64_t     x_wait_s, x_cpu, x_cpu_all; uint32_t x_wait_most, x_gone_s, x_lost, x_worst, x_rtook, x_took_s, x_jobs_s, x_late, x_pairs_s, x_used_s, x_put_s, x_putn_s, x_blank_s, x_less_s, x_hit_s, x_part_s, x_part, d_held_s;
    double       x_lag[100];
    /* the flight controller's OSD (ml_osd.h), for DJI's own overlay (preload/osd_feed.c) */
    pthread_mutex_t osd_mu;
    mlo_parser   osd;
    fpvos_osd_link osd_link;
    uint32_t     osd_rows, osd_said;          /* the rows that may be shown: the menu covers some; messages at the last look */
    int          osd_off, osd_on, osd_open;   /* not wanted; it is being shown; the link to the overlay is there */
    uint64_t     osd_us, osd_tick;            /* the flight controller's last message; the last word to the overlay */
    uint64_t     osd_top[4], osd_low[4];      /* columns used in the first and in the last row, second by second: what blinks counts as used */
} mlk_ctx;

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* This stream's blocks come as soft values and are weighed and corrected here (ml_wide_host.h): at 40 MHz always, since 0.9.4 at 20 as well */
static int soft(const mlk_ctx *c) { return c->xw || !c->dsp20; }
static double rate_hz(const mlk_ctx *c) { return c->xw ? 44.8e6 : 22.4e6; }
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int hex_arg(const char *s, uint8_t *out, int n) {
    for (int i = 0; i < n; i++) {
        while (*s == ':' || *s == ' ') s++;
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) return -1;
        out[i] = (uint8_t)v;
        s += 2;
    }
    while (*s == ':' || *s == ' ') s++;
    return *s ? -1 : 0;
}

static double mlk_secs(const mlk_ctx *c) { return (double)(now_us() - c->t0_us) / 1e6; }

/* ---- --ctl: orders, the VTX's settings and reports, pairing ---- */
/* Told a size or rate, the VTX sets its camera up anew and leaves the next such order alone for 20 s (live, 2026-12-28: one 5.9 s after was carried
 * out 20.3 s after, one 20.2 s after was answered at once). So it waits here, and the status says how long. */
#define SIZE_HOLD_US 20500000u
enum { CTL_REFUSED = 8 };                      /* beside MLC_*: a value or a moment it cannot be done at */
#define ML_AIR_HZ (-3497000.0)                 /* the VTX's centre in the 22.4 MS/s snapshots (C2) */

static int mlk_linked(const mlk_ctx *c) { return c->vrx.since >= MLL_TO_04 + 8; }

/* order: 1 the picture's size, 2 the size it records at. The stock VRX sends those 3 to 4 s apart (heard 2026-12-30) */
static uint64_t size_hold(const mlk_ctx *c, uint64_t now, int order) {
    const uint64_t t = order == 2 && c->resized_rec ? 4000000u : SIZE_HOLD_US;
    return c->resized_us && now - c->resized_us < t ? t - (now - c->resized_us) : 0;
}
/* ---- the flight controller's OSD ---- */
#define OSD_OLD_US 1500000u                 /* so long without a word from it: what it said is not shown any more */
static void osd_show(mlk_ctx *c) {          /* (osd_mu held) */
    if (!c->osd_open || c->osd_off || !c->osd.shown.count) return;
    ar8030_osd_screen s = c->osd.shown;
    for (int r = 0; r < AR8030_OSD_ROWS; r++) if (!(c->osd_rows & MLO_BIT(r))) memset(s.cell[r], 0, sizeof s.cell[r]);
    fpvos_osd_link_screen(&c->osd_link, &s);
    c->osd_on = 1;
}
static void osd_bytes(mlk_ctx *c, const uint8_t *p, int n) {
    pthread_mutex_lock(&c->osd_mu);
    const uint32_t said = c->osd.said;
    if (mlo_push(&c->osd, p, n) > 0) {
        if (c->osd.shown.count == 1) printf("ml-osd: %6.2f s  the flight controller's first screen\n", mlk_secs(c));
        c->osd_top[0] |= mlo_used(&c->osd.shown, 0);
        c->osd_low[0] |= mlo_used(&c->osd.shown, AR8030_OSD_ROWS - 1);
        osd_show(c);
    }
    if (c->osd.said != said) c->osd_us = now_us();
    pthread_mutex_unlock(&c->osd_mu);
}
/* "osd off", or the rows that may be shown, in hex */
static void osd_order(mlk_ctx *c, const char *what) {
    unsigned rows = 0;
    pthread_mutex_lock(&c->osd_mu);
    c->osd_off = !strcmp(what, "off");
    if (!c->osd_off && sscanf(what, "%x", &rows) == 1) c->osd_rows = rows & MLO_ALL;
    if (c->osd_on) osd_show(c);
    pthread_mutex_unlock(&c->osd_mu);
}
/* four times a second, inside the status line */
static void osd_status(mlk_ctx *c, uint64_t now) {
    pthread_mutex_lock(&c->osd_mu);
    if (c->osd_on && (c->osd_off || now - c->osd_us > OSD_OLD_US)) {
        fpvos_osd_link_end(&c->osd_link);
        c->osd_on = 0;
        memset(c->osd_top, 0, sizeof c->osd_top); memset(c->osd_low, 0, sizeof c->osd_low);
    }
    if (c->osd_on && now - c->osd_tick >= 1000000u) {
        c->osd_tick = now;
        if (!fpvos_osd_link_tick(&c->osd_link, -1, 0)) osd_show(c);         /* DJI's UI has started again */
        memmove(c->osd_top + 1, c->osd_top, 3 * sizeof c->osd_top[0]); memmove(c->osd_low + 1, c->osd_low, 3 * sizeof c->osd_low[0]);
        c->osd_top[0] = mlo_used(&c->osd.shown, 0); c->osd_low[0] = mlo_used(&c->osd.shown, AR8030_OSD_ROWS - 1);
    }
    if (c->osd_on) printf(" osd=1 top=%llx low=%llx", (unsigned long long)(c->osd_top[0] | c->osd_top[1] | c->osd_top[2] | c->osd_top[3]),
                          (unsigned long long)(c->osd_low[0] | c->osd_low[1] | c->osd_low[2] | c->osd_low[3]));
    pthread_mutex_unlock(&c->osd_mu);
}

/* 1 the picture's size, 2 the size the VTX records at (its picture starts again as well); 0 neither */
static int size_order(const char *line) { int id, at = 0; return sscanf(line, "%d %n", &id, &at) != 1 || !at ? 0 : !strncmp(line + at, "size ", 5) ? 1 : !strncmp(line + at, "recsize ", 8) ? 2 : 0; }
static void ctl_state(mlk_ctx *c, int id, int state, const char *what) {
    static const char *const say[] = { "-", "sending", "answered", "no answer" };
    c->cmd_id = id; c->cmd_state = state;
    printf("ml-ctl: %6.2f s  order %d (%s): %s", mlk_secs(c), id, what, state == CTL_REFUSED ? "refused" : say[state & 3]);
    if (state == MLC_DONE && c->cmd.tries) printf(" after %d round%s", c->cmd.tries, c->cmd.tries == 1 ? "" : "s");
    if (c->save) printf(" (picture %u)", c->saved);
    printf("\n");
}
/* Another modulation while the link goes on: the beacon asks for it, the VTX follows 7 cycles later (docs/protocol.md), and the bridge with it (mlk_stage()) */
static int ear_unsure(const mlk_ctx *c, uint64_t now);
static void mod_to(mlk_ctx *c, int mod, const char *why) {
    static const char *const nm[] = { "QPSK", "16-QAM", "64-QAM" };
    if (mod == c->mod) return;
    printf("ml-rate: %6.2f s  %s -> %s (%s)\n", mlk_secs(c), nm[c->mod / 2 - 1], nm[mod / 2 - 1], why);
    c->mod = mod;
    c->vrx.top = mod / 2 + 1;
    c->mod_mark = 1;
    mdt_asked(&c->dt, c->xw && ear_unsure(c, now_us()));
    if (!c->view_asked) c->mod_sent = 0;
}
static int move_start(mlk_ctx *c, int to, const char *why, int autom);
static void ctl_do(mlk_ctx *c, const char *line) {
    int id = 0, a = 0, b = 0, d = 0, at = 0;
    if (sscanf(line, "%d %n", &id, &at) != 1 || !at) return;
    const char *o = line + at;
    int r = -1;
    if (!strcmp(o, "bind")) {
        if (mlc_pair_runs(&c->pair) || !c->rd_th_on) { ctl_state(c, id, CTL_REFUSED, o); return; }
        if (c->view_on || c->view_asked) c->view_back = 1;
        if (mlk_linked(c)) c->silent_us = now_us() + 1500000u;    /* the VTX we have goes back to waiting */
        mll_lost(&c->vrx);
        c->run_on = 0; c->rd_ids = 0; c->rd_done = c->rd_right = c->rd_came = c->rd_heard = 0; c->pair_shown = 0;
        mlc_pair_start(&c->pair, c->vrx.own + 3, now_us());
        c->vrx.pair = c->vrx.plain = 1;
        ctl_state(c, id, MLC_DONE, o);
        return;
    }
    if (sscanf(o, "rate %d", &a) == 1) {       /* the most that is asked for */
        if (a != 2 && a != 4 && a != 6 && a != 8) return;
        mlw_want(&c->w, a == 8 && c->wide_ok);  /* 8: 64-QAM in the 40 MHz channel */
        a = a == 8 ? 6 : a;
        mlr_want(&c->rate, a, now_us());
        mod_to(c, a, "chosen");
        return;                                 /* (no answer: another order may be waiting for its own) */
    }
    if (sscanf(o, "auto %d", &a) == 1) { c->auto_ch = a != 0; return; }
    if (!strncmp(o, "osd ", 4)) { osd_order(c, o + 4); return; }
    if (sscanf(o, "channel %d", &a) == 1) {
        if (!move_start(c, mlc_at(a), "chosen", 0)) { printf("ml-channel mhz=%d refused=1\n", a); fflush(stdout); }
        return;
    }
    if (!strcmp(o, "cancel")) {
        if (mlc_pair_runs(&c->pair)) mlc_pair_fail(&c->pair, "cancelled");
        ctl_state(c, id, MLC_DONE, o);
        return;
    }
    if (!mlk_linked(c) || mlc_pair_runs(&c->pair)) { ctl_state(c, id, CTL_REFUSED, o); return; }
    if (++c->cmd_seq > 60000u) c->cmd_seq = 1u;
    if (sscanf(o, "cam %d %d", &a, &b) == 2) r = mlc_camera(&c->cmd, a, b, c->cmd_seq);
    else if (sscanf(o, "size %d %d %d", &a, &b, &d) == 3) r = mlc_size(&c->cmd, a, b, d, c->cmd_seq);
    else if (sscanf(o, "recsize %d %d", &a, &b) == 2) r = mlc_rec_size(&c->cmd, a, b, c->cmd_seq);
    else if (sscanf(o, "power %d", &a) == 1) r = mlc_power_ok(a, c->fcc) ? mlc_power(&c->cmd, a) : -1;
    else if (sscanf(o, "standby %d", &a) == 1) r = mlc_standby(&c->cmd, a);
    if (r != 0) memset(&c->cmd, 0, sizeof c->cmd);
    ctl_state(c, id, r == 0 ? MLC_SENDING : CTL_REFUSED, o);
}
static void ctl_read(mlk_ctx *c, uint64_t now) {
    if (!c->ctl || now - c->ctl_at < 20000u) return;
    c->ctl_at = now;
    const ssize_t n = read(0, c->ctl_buf + c->ctl_n, sizeof c->ctl_buf - 1 - c->ctl_n);
    if (n > 0) {
        c->ctl_n += (size_t)n;
        c->ctl_buf[c->ctl_n] = 0;
        char *s = c->ctl_buf, *nl;
        while ((nl = strchr(s, '\n'))) {
            *nl = 0;
            if (size_order(s)) for (int i = c->ctl_waits - 1; i >= 0; i--) if (size_order(c->ctl_wait[i]) == size_order(s)) {      /* the later one counts */
                memmove(c->ctl_wait[i], c->ctl_wait[i + 1 < 8 ? i + 1 : i], sizeof c->ctl_wait[0] * (size_t)(c->ctl_waits - 1 - i));
                c->ctl_waits--;
            }
            if (strstr(s, " osd ")) ctl_do(c, s);                         /* (nothing for the VTX: it does not wait for its answers) */
            else if (c->ctl_waits < 8) {
                snprintf(c->ctl_wait[c->ctl_waits++], sizeof c->ctl_wait[0], "%.63s", s);
                if (size_order(s) && size_hold(c, now, size_order(s))) printf("ml-ctl: %6.2f s  order %.40s: waits %.1f s for the VTX\n", mlk_secs(c), s, (double)size_hold(c, now, size_order(s)) / 1e6);
            }
            s = nl + 1;
        }
        c->ctl_n = strlen(s);
        memmove(c->ctl_buf, s, c->ctl_n + 1);
        if (c->ctl_n > sizeof c->ctl_buf / 2) c->ctl_n = 0;
    }
    /* one after the other: an order that waits for its answer is in the way of the next, but not of these two */
    for (;;) {
        int i = 0;
        while (i < c->ctl_waits && !(strstr(c->ctl_wait[i], "bind") || strstr(c->ctl_wait[i], "cancel") || strstr(c->ctl_wait[i], "rate ") || (c->cmd.state != MLC_SENDING && !(size_order(c->ctl_wait[i]) && size_hold(c, now, size_order(c->ctl_wait[i])))))) i++;
        if (i >= c->ctl_waits) break;
        char line[64];
        memcpy(line, c->ctl_wait[i], sizeof line);
        memmove(c->ctl_wait[i], c->ctl_wait[i + 1 < 8 ? i + 1 : i], sizeof c->ctl_wait[0] * (size_t)(c->ctl_waits - 1 - i));
        c->ctl_waits--;
        ctl_do(c, line);
    }
}
/* the element for the beacon that is made now */
static void ctl_element(mlk_ctx *c) {
    c->vrx.element_n = 0;
    if (c->vrx.since < MLL_TO_04) return;
    /* A size of its own: confirmed after we asked for one, or if no pictures come (AVATAR-OPENRF confirms each; the VRX was not seen to, and at linking
     * the video came without, live 2026-12-28: nothing is changed there) */
    const uint64_t now = now_us();
    if (c->size_due && c->cmd.state != MLC_SENDING && now - c->size_said_us > 700000u && (c->size_sent || (now - c->pic_us > 2000000u && now - c->size_us < 5000000u))) {
        printf("ml-ctl: %6.2f s  size %dx%d at %d: confirming number %u\n", mlk_secs(c), c->pic_w, c->pic_h, c->pic_fps, c->size_no);
        (void)mlc_confirm(&c->cmd, c->size_no);
        c->size_due = 0; c->size_said_us = now;
        if (c->size_sent) c->size_sent--;
    }
    const int was = c->cmd.state;
    c->vrx.element_n = mlc_next(&c->cmd, c->vrx.n, &c->vrx.element);
    if (was == MLC_SENDING && c->cmd.state == MLC_NO_ANSWER) ctl_state(c, c->cmd_id, MLC_NO_ANSWER, "no answer from the VTX");
}
/* How the VTX hears us. In its link record (every ~107 ms) bytes 13 and 14 are the same measure as the ratio in its report, 64 times it (both of the VRX's recordings: 20.9 to 22.2 dB against 21.1 to 21.7);
 * byte 21, 28 to 48 there, is not known. At a time when it seems not to hear us this tells whether its radio still measures our calls */
static int chan_at(const mlk_ctx *c);
static int ear_told(mlk_ctx *c, int report, double db, int missed);
static double air_db(uint32_t r) { return r ? 10 * log10(r / 64.0) : 0; }
static void air_say(mlk_ctx *c, char kind, double db, int more) {
    if (c->airs_n < (int)sizeof c->airs - 32) c->airs_n += snprintf(c->airs + c->airs_n, sizeof c->airs - (size_t)c->airs_n, " %s%.2f:%.1f/%d", kind == 's' ? "S" : "", fmod(mlk_secs(c), 100.0), db, more);
}
/* what it says about our calls: a report or a link record. (The pretended VTX that turns deaf has its own: mock_hears()) */
static void ear_word(mlk_ctx *c, int report, double db, int missed) {
    if (c->mk_n && c->mock) return;
    const int at = chan_at(c), sure = !mle_unsure(&c->ear, now_us());
    if (ear_told(c, report, db, missed) && sure && at >= 0 && db > 0 && !c->mv.step && now_us() - c->mv.there > 1000000u) mlc_ear(&c->ch[at], db);
}
/* What it says that is not read yet, each once and at most four of a kind: other VTXs can only be told apart by it (nobody knows yet where a VTX tells its kind) */
static void ctl_unknown(mlk_ctx *c, const char *what, const uint8_t *p, int n) {
    uint32_t sum = 2166136261u, kind = n > 5 ? (uint32_t)(p[0] << 16 | p[1] << 8 | (p[2] == 0xff ? p[5] : 0)) : p[0];
    int k = 0;
    for (int i = 0; i < n; i++) sum = (sum ^ p[i]) * 16777619u;
    for (int i = 0; i < c->odd_n; i++) { if (c->odd[i].sum == sum) return; k += c->odd[i].kind == kind; }
    if (k >= 4 || c->odd_n == (int)(sizeof c->odd / sizeof *c->odd)) return;
    c->odd[c->odd_n].sum = sum; c->odd[c->odd_n++].kind = kind;
    char s[3 * 80 + 1] = ""; int at = 0;
    for (int i = 0; i < n && i < 80; i++) at += snprintf(s + at, sizeof s - (size_t)at, "%02x ", p[i]);
    printf("ml-ctl: %6.2f s  %s, %d bytes: %s\n", mlk_secs(c), what, n, s);
}
/* a message of the VTX, in front of a bank's video */
static void ctl_message(void *ctx, const uint8_t *p, int n) {
    mlk_ctx *c = ctx;
    uint8_t g[4], v[4];
    int w, h, f; uint32_t no;
    if (mlc_answer(&c->cmd, p, n)) { if (n > c->cmd.want_n) ctl_unknown(c, "the answer says more", p, n); ctl_state(c, c->cmd_id, MLC_DONE, "the VTX"); if (c->cmd.want[1] == MLC_CAMERA && (c->cmd.want[5] == 8 || c->cmd.want[5] == 21)) {      /* (21, the stabilization: its picture starts again as well) */
            c->size_sent = 3; c->resized_us = now_us(); c->resized_rec = c->cmd.rec;
        }
        return; }
    if (n > 2 && p[0] == 0x20 && p[1] == 0x42) { osd_bytes(c, p + 2, n - 2); return; }
    if (mlc_status(p, n, &c->air)) {
        c->air_us = now_us(); ear_word(c, 1, c->air.snr_db, c->air.errors); air_say(c, 's', c->air.snr_db, c->air.errors); return; }
    if (mlc_card(p, n, &c->air)) {
        if ((!c->card_n || c->air.rec != c->card_rec || abs(c->air.room - c->card_room) >= 10) && c->card_n < 200) {      /* (each change, and every GB) */
            static const char *const is[3] = { "idle", "records", "no card" };
            c->card_n++; c->card_rec = c->air.rec; c->card_room = c->air.room;
            printf("ml-ctl: %6.2f s  the VTX's recorder: %s (%d), %d.%d GB free\n", mlk_secs(c), is[c->air.rec], p[16], c->air.room / 10, c->air.room % 10);
        }
        return;
    }
    if (mlc_link(p, n, g, v)) {
        if (n > 21) ear_word(c, 0, air_db((uint32_t)p[13] | (uint32_t)p[14] << 8), 0);
        if (n > 21) air_say(c, 'l', air_db((uint32_t)p[13] | (uint32_t)p[14] << 8), p[21]);
        if (!c->air_named || memcmp(c->air_vtx, v, 4))
            printf("ml-ctl: %6.2f s  picture from VTX %02x%02x%02x%02x, its goggles %02x%02x%02x%02x\n", mlk_secs(c), v[0], v[1], v[2], v[3], g[0], g[1], g[2], g[3]);
        if (c->air_named && memcmp(c->air_vtx, v, 4)) c->air.rec_have = 0;      /* another one: its card is not this one's */
        memcpy(c->air_vtx, v, 4); memcpy(c->air_gog, g, 4); c->air_named = 1;
        return;
    }
    if (mlc_new_size(p, n, &w, &h, &f, &no)) {
        if (c->size_sent && no != c->size_no) c->resized_us = now_us();
        if (no != c->size_no || w != c->pic_w || h != c->pic_h || f != c->pic_fps) printf("ml-ctl: %6.2f s  the VTX announces %dx%d at %d (number %u)\n", mlk_secs(c), w, h, f, no);
        c->pic_w = w; c->pic_h = h; c->pic_fps = f; c->size_no = no; c->size_due = 1; c->size_us = now_us();
        return;
    }
    ctl_unknown(c, "not read", p, n);
}

/* The radio's clock against ours: every slot has the radio's time in it and comes a little later; the least delay counts */
static void clk_slot(mlk_ctx *c, uint32_t bb28, uint64_t now) {
    const int64_t t = c->clk_have ? ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->clk_tick, (int64_t)((double)(now - c->clk_us) * AR8030_S2_TICKS_PER_US)) : 0;
    if (!c->clk_have) return;
    const double off = (double)now - (double)t / AR8030_S2_TICKS_PER_US;
    if (c->clk_have == 1 || off < c->clk_off || off > c->clk_off + 500000.0) c->clk_off = off;
    else c->clk_off += 0.5;                    /* the two clocks drift by some us a second */
    c->clk_have = 2;
    c->clk_tick = t; c->clk_us = now;
}
/* When the VTX took a picture (its stamp runs on our beacon's clock), on our monotonic clock; 0: not to be trusted */
static uint64_t clk_taken(const mlk_ctx *c, uint32_t stamp, uint64_t now) {
    if (c->clk_have != 2) return 0;
    const int32_t age = (int32_t)((uint32_t)(int64_t)((double)now - c->clk_off) - stamp);
    return age > 0 && age < 1000000 ? now - (uint64_t)age : 0;
}

static int ctl_bars(const mlk_ctx *c, double share) {
    const double l = c->level;
    const int a = l >= 32 ? 4 : l >= 25 ? 3 : l >= 18 ? 2 : l >= 12 ? 1 : 0, b = share >= 0.97 ? 4 : share >= 0.90 ? 3 : share >= 0.70 ? 2 : share >= 0.25 ? 1 : 0;
    return a < b ? a : b;
}
static void ctl_status(mlk_ctx *c, uint64_t now) {
    if (!c->ctl || now - c->st_at < 250000u) return;
    c->st_at = now;
    memmove(c->h_ok + 1, c->h_ok, 4 * sizeof c->h_ok[0]); memmove(c->h_video + 1, c->h_video, 4 * sizeof c->h_video[0]);
    memmove(c->h_pics + 1, c->h_pics, 4 * sizeof c->h_pics[0]); memmove(c->h_us + 1, c->h_us, 4 * sizeof c->h_us[0]);
    c->h_ok[0] = c->d_ok; c->h_video[0] = c->d_video; c->h_pics[0] = c->d_pics; c->h_us[0] = now;
    if (c->h_n < 5) c->h_n++;
    const int k = c->h_n - 1;
    const double sec = k ? (double)(now - c->h_us[k]) / 1e6 : 1.0;
    const double ok = k ? (c->h_ok[0] - c->h_ok[k]) / sec : 0, share = ok / (4e6 * AR8030_S2_TICKS_PER_US / c->period);
    if (pthread_mutex_trylock(&c->vo_mu) == 0) {                   /* (held only while the decoder is opened anew) */
        uint64_t pts; uint32_t dec, pan;
        while (c->vout && fpvos_video_timing(c->vout, &pts, &dec, &pan)) {
            uint64_t taken = 0;
            pthread_mutex_lock(&c->lat_mu);
            for (int i = 0; i < 64; i++) if (c->lat[i].pts == pts) taken = c->lat[i].taken;
            pthread_mutex_unlock(&c->lat_mu);
            const double ms = taken ? (double)((int64_t)(pts + dec + pan) - (int64_t)taken) / 1e3 : 0;
            c->lp.n++; c->lp.dec += dec / 1e3; c->lp.pan += pan / 1e3;
            if (dec / 1e3 > c->lp.dec_most) c->lp.dec_most = dec / 1e3;
            if (ms > 1 && ms < 1000) { c->lp.known++; c->lp.way += (double)((int64_t)pts - (int64_t)taken) / 1e3; c->lp.all += ms; if (ms > c->lp.all_most) c->lp.all_most = ms; }
            if (ms > 1 && ms < 1000) { c->lat_ms = now - c->lat_us > 1000000u ? ms : c->lat_ms + 0.05 * (ms - c->lat_ms); c->lat_us = now; }
        }
        pthread_mutex_unlock(&c->vo_mu);
    }
    const char *link = c->pair.step >= MLP_A && c->pair.step <= MLP_D ? "pair" : c->view_on && share > 0.02 ? "video" : c->silent_us ? "silent" : c->vrx.since == -2 ? "wait" : "link";
    if (c->h_ok[0] != c->h_ok[1] || !c->ok_us) c->ok_us = now;
    printf("ml-status gap=%d link=%s ok=%d kbps=%d fps=%d ms=%d dist=%d bars=%d level=%d", c->d_ok ? (int)((now - c->ok_us) / 1000u) : -1, link, (int)lround(100 * (share > 1 ? 1 : share)), k ? (int)((c->h_video[0] - c->h_video[k]) * 8e-3 / sec) : 0,
           k ? (int)lround((c->h_pics[0] - c->h_pics[k]) / sec) : 0, now - c->lat_us < 1000000u ? (int)lround(c->lat_ms) : -1, c->dist_n && share > 0.3 ? (int)lround(c->dist_m) : -1, c->view_on ? ctl_bars(c, share) : 0, (int)lround(c->level));
    if (c->air_us && now - c->air_us < 5000000u) printf(" mv=%d temp=%d snr=%d standby=%d armed=%d rec=%d room=%d", (int)lround(c->air.volt * 1000), (int)lround(c->air.temp_c), (int)lround(c->air.snr_db), c->air.standby, c->air.armed, c->air.rec_have ? c->air.rec : -1, c->air.rec_have ? c->air.room : 0);
    if (c->air_named) printf(" vtx=%02x%02x%02x%02x", c->air_vtx[0], c->air_vtx[1], c->air_vtx[2], c->air_vtx[3]);
    if (c->who.two && c->vrx.since != -2) printf(" two=1");
    int amp, chip;
    if (mlh_now(&c->heat, now, &amp, &chip)) printf(" amp=%d chip=%d", amp == MLH_NONE ? amp : amp + c->heat_add, chip == MLH_NONE ? chip : chip + c->heat_add);
    if (c->pics.ok && c->pics.h) printf(" size=%d", c->pics.h >= 1000 ? 1080 : c->pics.h);
    if (c->cap_have) printf(" cam=%d", c->cap_n60 > 30u ? 60 : c->cap_odd || c->d_pics ? 100 : 0);
    if (c->cmd_id) printf(" cmd=%d:%d", c->cmd_id, c->cmd_state);
    if (size_hold(c, now, 1)) printf(" hold=%d", (int)(size_hold(c, now, 1) / 1000000u) + 1);
    printf(" mod=%d wide=%d", c->mod, c->w_change && now - c->w_change < 9000000u ? 3 : c->xw && c->w.step == MLW_AT40 ? 1 : c->w.want && c->w.hold ? 2 : 0);     /* 2: chosen, but it did not work; 3: on the way */
    if (c->pair.step) printf(" bind=%d", c->pair.step);
    if (c->pair.step == MLP_PAIRED || (c->pair.step == MLP_E && c->pair.video)) printf(" new=%02x%02x%02x%02x", c->pair.id[0], c->pair.id[1], c->pair.id[2], c->pair.id[3]);
    osd_status(c, now);
    printf("\n");
    fflush(stdout);
}

/* Once a second, for the log: the delay's parts (from the camera to our decoder, in the decoder, until the panel shows it), how finely the VTX codes, how it is */
static void heat_log(mlk_ctx *c, uint64_t now) {     /* every 10 s, with or without a VTX: DJI's own log says nothing about it during a session */
    if (!c->ctl || now - c->heat_log < 10000000u) return;
    int amp, chip;
    const int known = mlh_now(&c->heat, now, &amp, &chip);
    if (!known && !c->heat_log) { if (now - c->t0_us < 5000000u) return; }      /* (the first look takes a moment) */
    c->heat_log = now;
    if (!known) { printf("ml-heat: %3.0f s  the radio's temperature is not known\n", mlk_secs(c)); return; }
    printf("ml-heat: %3.0f s  the goggles' radio: amplifiers %d and %d C, chip %d C%s\n", mlk_secs(c), mlh_mid(&c->heat, 0), mlh_mid(&c->heat, 1), chip, c->heat_add ? " (more is shown: a test)" : "");
}
static void ctl_log(mlk_ctx *c, uint64_t now) {
    heat_log(c, now);
    if (!c->ctl || now - c->lp.at < 1000000u) return;
    const double n = c->lp.n ? c->lp.n : 1, kn = c->lp.known ? c->lp.known : 1;
    if (c->lp.n || c->pics.fine[1].n) {
        printf("ml-delay: %3.0f s  %u pictures: from the camera to the decoder %.1f, in it %.1f (up to %.1f), to the panel %.1f, all %.1f ms (up to %.1f); held %d us", mlk_secs(c), c->lp.n, c->lp.way / kn, c->lp.dec / n, c->lp.dec_most, c->lp.pan / n,
               c->lp.all / kn, c->lp.all_most, c->vout ? fpvos_video_paced(c->vout) : 0);
        for (int k = 0; k < 2; k++) if (c->pics.fine[k].n) printf(" | QP %s %u..%u, %.1f", k ? "others" : "key", c->pics.fine[k].least, c->pics.fine[k].most, c->pics.fine[k].sum / (double)c->pics.fine[k].n);
        if (c->air_us && now - c->air_us < 5000000u) printf(" | VTX %.0f C, %.2f V, standby %d, armed %d", c->air.temp_c, c->air.volt, c->air.standby, c->air.armed);
        printf("\n");
    }
    memset(c->pics.fine, 0, sizeof c->pics.fine);
    memset(&c->lp, 0, sizeof c->lp); c->lp.at = now;
}

/* ---- pairing ---- */
static void mlk_silence(mlk_ctx *c, const char *why);
static int mock_away(mlk_ctx *c);
static int ear_unsure(const mlk_ctx *c, uint64_t now);
static int gap_on(mlk_ctx *c);
static void gap_right(mlk_ctx *c, uint64_t now);
static void call_steps(mlk_ctx *c);
static int mock_pressed(const mlk_ctx *c);
static void rd_message(void *ctx, const uint8_t *p, int n) {
    mlk_ctx *c = ctx;
    uint8_t g[4], v[4];
    if (!mlc_link(p, n, g, v)) return;
    printf("%s: %6.2f s  read: VTX %02x%02x%02x%02x, naming %02x%02x%02x%02x\n", c->who.on ? "ml-link" : "ml-bind", mlk_secs(c), v[0], v[1], v[2], v[3], g[0], g[1], g[2], g[3]);
    pthread_mutex_lock(&c->rd_mu);
    if (c->rd_ids < 8) { memcpy(c->rd_id[c->rd_ids].g, g, 4); memcpy(c->rd_id[c->rd_ids].v, v, 4); c->rd_ids++; }
    pthread_mutex_unlock(&c->rd_mu);
}
static void *rd_run(void *arg) {
    mlk_ctx *c = arg;
    mlr_cf *x = malloc(sizeof *x * MLR_MOST);
    struct sched_param usual = { 0 };
    (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &usual);
    pthread_mutex_lock(&c->rd_mu);
    while (x) {
        while (!c->rd_full && !c->rd_stop) pthread_cond_wait(&c->rd_cv, &c->rd_mu);
        if (c->rd_stop) break;
        const int16_t *in = c->rd_iq[!c->rd_fill];
        pthread_mutex_unlock(&c->rd_mu);
        uint32_t at1; memcpy(&at1, (const uint8_t *)in + 60, 4);    /* where the ring's writer stood: the samples before it are of the next round */
        const int fresh = (int)(at1 / 8u) + 64;
        const int16_t *s = in + MLK_WIDE_HEAD / 2;
        for (int i = 0; i < MLR_MOST; i++) x[i] = i < fresh ? (mlr_cf){ 0, 0 } : (mlr_cf){ s[2 * i], s[2 * i + 1] };
        double level = 0; for (int i = fresh; i < MLR_MOST; i += 16) level += x[i].re * x[i].re + x[i].im * x[i].im;
        c->rd_db = 10 * log10(level / (MLR_MOST / 16.0) + 1e-9);
        if (c->rd_play) {                      /* bench: a VTX in pairing mode as recorded (pair1), over what the radio gives */
            const uint32_t from = c->late > 0 && mock_pressed(c) ? (uint32_t)c->late_n : 0, of = c->late > 0 ? (from ? (uint32_t)(c->rd_play_n - c->late_n) : (uint32_t)c->late_n) : (uint32_t)c->rd_play_n;
            const int16_t *r = c->rd_play + (size_t)(from + c->rd_done % of) * 2u * MLR_MOST;
            for (int i = 0; i < MLR_MOST; i++) { x[i].re += r[2 * i]; x[i].im += r[2 * i + 1]; }
        }
        const uint64_t t = now_us();
        mlr_info how;
        const int right = mlr_read(x, MLR_MOST, ML_AIR_HZ, rd_message, c, &how);
        const uint32_t took = (uint32_t)(now_us() - t);
        if (c->rd_keep && !right && how.fit > 0.4 && how.banks && c->rd_kept < 12) {      /* --bind-keep=FILE, test: a burst that should have been read, as it came */
            FILE *f = fopen(c->rd_keep, c->rd_kept ? "ab" : "wb");
            if (f) { (void)fwrite(in, 1, MLK_WIDE_HEAD + MLK_WIDE_BYTES, f); fclose(f); }
            c->rd_kept++;
        }
        if (how.fit > 0.4) { c->rd_heard++; c->rd_cfo = how.cfo_hz; }
        pthread_mutex_lock(&c->rd_mu);
        c->rd_done++; c->rd_right += right > 0; c->rd_us += took; if (took > c->rd_most) c->rd_most = took;
        c->rd_full = 0;
    }
    pthread_mutex_unlock(&c->rd_mu);
    free(x);
    return NULL;
}
/* a part of a snapshot, in place of the narrow stream */
static void rd_slot(mlk_ctx *c, const uint8_t *slot, uint32_t part, uint32_t pay) {
    uint8_t *w = (uint8_t *)c->rd_iq[c->rd_fill];
    if (part == 0u) { memcpy(w, slot, MLK_WIDE_HEAD); c->rd_part = 0u; }
    if (part != c->rd_part || part >= MLK_WIDE_PARTS || pay > 61440u) { c->rd_part = 99u; return; }
    memcpy(w + MLK_WIDE_HEAD + part * 61440u, slot + 64u, pay);
    if (++c->rd_part != MLK_WIDE_PARTS) return;
    c->rd_part = 99u; c->rd_came++;
    if (pthread_mutex_trylock(&c->rd_mu) != 0) return;
    if (!c->rd_full) { c->rd_fill = !c->rd_fill; c->rd_full = 1; pthread_cond_signal(&c->rd_cv); }   /* else the reader is busy: this one is left out */
    pthread_mutex_unlock(&c->rd_mu);
}
/* the VTX was heard in its place: named by its number. Which one it is has to be read first, unless that is certain (ml_ctl.h: mlc_who) */
static void mlk_name(mlk_ctx *c, const char *how) {
    if (memcmp(c->air_vtx, c->vtx, 4)) c->air_named = 0;      /* (the one before) */
    c->mv.unsure = 0u;                                        /* of the link before */
    call_steps(c);
    mll_heard(&c->vrx, c->vtx);
    printf("ml-link: %6.2f s  %s at offset %+.2f us: naming it (VTX %02x%02x%02x%02x)\n", mlk_secs(c), how, c->vtx_r, c->vtx[0], c->vtx[1], c->vtx[2], c->vtx[3]);
}
static int who_first(mlk_ctx *c) {
    if (mlc_pair_runs(&c->pair) || !c->rd_th_on || c->xw || (c->mock && !c->rd_play) || !mlc_who_need(&c->who, now_us())) return 0;
    mlc_who_start(&c->who, now_us());
    pthread_mutex_lock(&c->rd_mu); c->rd_ids = 0; pthread_mutex_unlock(&c->rd_mu);
    c->rd_done = c->rd_right = c->rd_came = c->rd_heard = 0; c->rd_want = 1;
    printf("ml-link: %6.2f s  a VTX is heard at offset %+.2f us: reading its number\n", mlk_secs(c), c->vtx_r);
    return 1;
}
static void who_step(mlk_ctx *c, uint64_t now) {
    if (!c->who.on) return;
    if (mlc_pair_runs(&c->pair) || c->vrx.since != -2 || c->xw) { c->who.on = 0; if (!mlc_pair_runs(&c->pair)) c->rd_want = 0; return; }
    if (pthread_mutex_trylock(&c->rd_mu) == 0) {
        for (int i = 0; i < c->rd_ids; i++) mlc_who_id(&c->who, c->vrx.own + 3, c->rd_id[i].g, c->rd_id[i].v);
        c->rd_ids = 0;
        pthread_mutex_unlock(&c->rd_mu);
    }
    static const uint8_t none[4] = { 0xff, 0xff, 0xff, 0xff };
    uint8_t id[4]; const uint64_t at = c->who.at;
    const int r = mlc_who_tick(&c->who, c->vtx, now, id);
    if (!r) return;
    if (r == 2 && !memcmp(id, none, 4)) {                   /* none was ever bound here, so there is no last one to call: go on listening */
        if (!c->who_none++) printf("ml-link: %6.2f s  a VTX is heard that is not bound to these goggles: BIND first\n", mlk_secs(c));
        c->who.sure = 0; c->rd_want = 0; c->run_on = c->run_off = 0;
        return;
    }
    const int other = memcmp(id, c->vtx, 4) != 0;
    memcpy(c->vtx, id, 4);
    c->rd_want = 0; c->run_on = c->run_off = 0;
    printf("ml-link: %6.2f s  %s; %u snapshots came, %u looked at, %u read, %.0f ms\n", mlk_secs(c), r == 2 ? "its number could not be read: taken for the last one" : c->who.two ? "TWO VTXs answer, one has to be switched off"
           : other ? "it is another one than the last" : "it is the last one", c->rd_came, c->rd_done, c->rd_right, now > at ? (double)(now - at) / 1e3 : 0.0);
    mlk_name(c, "VTX known");
}
static void pair_step(mlk_ctx *c, uint64_t now) {
    if (!c->pair.step) return;
    static const char *const say[] = { "", "waiting for a VTX in pairing mode", "a VTX answers: reading its number", "naming it", "it starts again: waiting for it", "it is back: linking", "paired", "failed" };
    if (c->pair.step == MLP_B && pthread_mutex_trylock(&c->rd_mu) == 0) {
        for (int i = 0; i < c->rd_ids; i++) mlc_pair_id(&c->pair, c->rd_id[i].g, c->rd_id[i].v);
        c->rd_ids = 0;
        pthread_mutex_unlock(&c->rd_mu);
    }
    if (c->mock && c->pair.step == MLP_E && mlk_linked(c) && !mock_away(c)) mlc_pair_video(&c->pair, now);     /* bench: as if its pictures came */
    mlc_pair_tick(&c->pair, now);
    if (c->pair.step == c->pair_shown) return;
    printf("ml-bind: %6.2f s  %s", mlk_secs(c), c->pair.step == MLP_A && c->pair.again ? "it fell silent, so its button was pressed: waiting for it in pairing mode"
           : c->pair.step == MLP_C && c->pair.known ? "naming it: it knows these goggles and is not in pairing mode" : c->pair.step == MLP_D && c->pair.stayed ? "it did not start again, it knows these goggles: calling it" : say[c->pair.step]);
    if (c->pair.step >= MLP_C && c->pair.step <= MLP_PAIRED) printf(" (VTX %02x%02x%02x%02x)", c->pair.id[0], c->pair.id[1], c->pair.id[2], c->pair.id[3]);
    if ((c->pair.step == MLP_A || c->pair.step == MLP_C || c->pair.step == MLP_FAILED) && c->rd_done)
        printf("; %u snapshots came, %u looked at, %u with a VTX (carrier %+.0f Hz), %u read, %.0f ms each, up to %.0f, the last at %.0f dB", c->rd_came, c->rd_done, c->rd_heard, c->rd_cfo, c->rd_right, (double)c->rd_us / 1e3 / c->rd_done, c->rd_most / 1e3, c->rd_db);
    if (c->pair.step == MLP_FAILED) printf(": %s", c->pair.why);
    printf("\n");
    c->pair_shown = c->pair.step;
    c->rd_want = c->pair.step == MLP_B;
    c->run_on = c->run_off = 0;
    switch (c->pair.step) {
    case MLP_A: mll_lost(&c->vrx); c->vrx.pair = 1; break;
    case MLP_C: mll_lost(&c->vrx); mll_heard(&c->vrx, c->pair.id); break;
    case MLP_D: mll_lost(&c->vrx); c->vrx.pair = 0; memcpy(c->vtx, c->pair.id, 4); mlc_who_sure(&c->who, now); if (memcmp(c->air_vtx, c->vtx, 4)) c->air_named = 0; if (c->pair.stayed) mlk_silence(c, "it did not start again"); break;
    case MLP_PAIRED: memcpy(c->vtx, c->pair.id, 4); break;
    case MLP_FAILED: c->vrx.pair = c->vrx.plain = 0; if (!c->view_on) mll_lost(&c->vrx); break;
    default: break;
    }
}

/* Steps of --widen (bench): 0 not yet, 1 the count runs, 2 linking anew, 3 linked at 40 MHz, 4 the same at 16-QAM, 5 the count back to 20 runs, 6 over */
/* The VTX has another cycle at 40 MHz. The schedule on the radio takes no such step (0.1 % at most), so the stream ends and starts again with the new one */
static void mlk_swap(mlk_ctx *c, int mhz) {
    c->swap = mhz == 40 ? MLK_T40 : MLK_T20;
    c->widen_us = now_us(); c->here40 = 0; c->here_n = 0;
    c->mv.hop = c->mv.flip = 0;                     /* a new stream: what was counted in the old one says nothing about it (move_cycle()) */
}
static void mlk_widen(mlk_ctx *c) {
    if (c->swap > 0) return;
    const uint64_t now = now_us();
    switch (c->widen) {
    case 0:
        if (c->widen_dry) {                         /* transmitter off: nobody links, but the two restarts are gone through */
            if (!c->end_us || now - c->t0_us < (uint64_t)(c->widen_s * 1e6)) return;
            mll_change(&c->vrx, 40); c->vrx.count = 0; c->widen = 1;
            return;
        }
        if (!c->s04_us || now - c->s04_us < (uint64_t)(c->widen_s * 1e6)) return;
        mll_change(&c->vrx, 40);
        c->widen = 1;
        printf("ml-link: %6.2f s  asking for 40 MHz: the count begins\n", mlk_secs(c));
        return;
    case 1:
        if (c->vrx.count) return;
        /* the VTX has changed its width at 3 and dropped the link (its "connected to idle"): it is called as at the start, with the new width named */
        c->widen = 2;
        mlk_swap(c, 40);
        printf("ml-link: %6.2f s  the count is over: calling at 40 MHz\n", mlk_secs(c));
        return;
    case 2:
        if (c->s04_us) {
            c->widen = 3; c->widen_us = now;
            printf("ml-link: %6.2f s  linked anew at 40 MHz\n", mlk_secs(c));
        } else if (now - c->widen_us > 5000000u) {
            mll_change(&c->vrx, 20); c->vrx.count = 0; c->widen = 6; mlk_swap(c, 20);
            printf("ml-link: %6.2f s  no link at 40 MHz: calling at 20 again\n", mlk_secs(c));
        }
        return;
    case 3: case 4:
        if (c->vrx.since == -2) {
            mll_change(&c->vrx, 20); c->vrx.count = 0; c->vrx.top = 4; c->widen = 6; mlk_swap(c, 20);
            printf("ml-link: %6.2f s  link lost at 40 MHz: calling at 20 again\n", mlk_secs(c));
        } else if (c->end_us && now + 2000000u >= c->end_us) {       /* the VTX is left as it was */
            c->vrx.top = 4; mll_change(&c->vrx, 20); c->widen = 5;
            printf("ml-link: %6.2f s  asking for 20 MHz: the count begins\n", mlk_secs(c));
        } else if (c->widen == 3 && c->widen16_s > 0 && now - c->widen_us >= (uint64_t)(c->widen16_s * 1e6)) {
            c->vrx.top = 3; c->widen = 4;
            printf("ml-link: %6.2f s  asking for 16-QAM at 40 MHz\n", mlk_secs(c));
        }
        return;
    case 5:
        if (c->vrx.count) return;
        c->widen = 6; mlk_swap(c, 20);
        printf("ml-link: %6.2f s  the count is over: calling at 20 MHz\n", mlk_secs(c));
        return;
    default: return;
    }
}

static int chan_at(const mlk_ctx *c) { return mlc_at(4900 + (c->vrx.settings[0] | (c->vrx.settings[1] & 3) << 8)); }
static void chan_set(mll_vrx *v, int i) { const int a = ml_channels[i].mhz - 4900; v->settings[0] = (uint8_t)a; v->settings[1] = (uint8_t)((v->settings[1] & 0xfcu) | a >> 8); }
static int wide_here(const mlk_ctx *c) { return mlc_wide(chan_at(c), c->fcc); }

/* ---- another channel for a VTX that is linked: named in the beacon with the count of ml_link.h's mll_change(); at 3 the VTX takes it. If only the channel changes its program does not drop
 * the link (read in it: it compares width and frame type only), and it goes on for ~1.8 s without us. So we go there with our cycle in step and stay linked; if it does not come, the usual
 * way: silence, calling, and the VTX looks through its channels by itself */
static int move_start(mlk_ctx *c, int to, const char *why, int autom) {
    if (!mlc_allowed(to, c->fcc) || to == chan_at(c) || (c->mv.step && !(c->mv.step == 3 && now_us() - c->mv.at > 5000000u)) || !c->end_us || !mlk_linked(c) || c->vrx.count || c->swap > 0 || c->hunting || mlc_pair_runs(&c->pair) || c->cmd.state == MLC_SENDING ||
        (c->w.step != MLW_AT20 && c->w.step != MLW_AT40) || (!autom && c->air_us && c->air.armed) || c->ear.on) return 0;       /* (deaf: it would not hear of it) */
    memset(&c->mv, 0, sizeof c->mv);
    c->mv.step = 1; c->mv.from = chan_at(c); c->mv.to = to; c->mv.at = now_us(); c->mv.autom = autom; c->mv.home = c->mv.from;
    c->mv.keep = !(c->xw && !mlc_wide(to, c->fcc));
    if (!c->mv.keep) mll_change(&c->vrx, 20);        /* no room for 40 MHz there: both at once, and that drops the link */
    const int untold = c->stay > 0 && !c->mock && c->mv.keep;
    if (!untold) { chan_set(&c->vrx, to); c->vrx.count = MLL_COUNT; }
    printf("ml-link: %6.2f s  to %d MHz (%s): %s\n", mlk_secs(c), ml_channels[to].mhz, why, untold ? "TEST: the VTX is not told" : "the count begins");
    printf("ml-channel mhz=%d moving=1\n", ml_channels[to].mhz);
    fflush(stdout);
    return 1;
}
/* With a new stream: the radio stops, is tuned, and all that belongs to a stream begins anew. ~0.6 s without a call, and in the live run of 2026-12-29 the VTX heard nothing more
 * from us after four of five such changes: it went on for its 1.95 s and dropped the link. So only where it cannot be helped (another width, no Moonlight mode yet) */
static void move_anew(mlk_ctx *c) {
    c->mv.step = 2; c->mv.since = c->vrx.since;
    if (!c->mv.keep) c->w.step = MLW_AT20;
    c->swap = c->mv.keep && c->xw ? MLK_T40 : MLK_T20;
}
/* The radio says how a change within the stream went (OP_ML 0x92) */
static void move_said(mlk_ctx *c, const uint8_t *slot) {
    const uint32_t say = rd32(slot + 40u), nf = rd32(slot + 44u);
    if (c->hop_known && say == c->hop_said) return;
    c->hop_said = say;
    if (!c->hop_known) { c->hop_known = 1; printf("ml-link: %6.2f s  the synthesizers at %u MHz: %08x %08x\n", mlk_secs(c), nf + 3186u, rd32(slot + 48u), rd32(slot + 52u)); return; }
    if (c->mv.step != 4) return;
    const uint32_t how = say >> 16 & 0xffu, mhz = nf + 3186u;
    printf("ml-link: %6.2f s  the radio is on %u MHz after %u us, %.1f ms after the order (%s); the stream goes on; the synthesizers: %08x %08x\n", mlk_secs(c), mhz, say & 0xffffu, (double)(now_us() - c->mv.asked) / 1e3, how ? "FAILED" : "ok", rd32(slot + 48u), rd32(slot + 52u));
    if (how || mhz != (uint32_t)ml_channels[c->mv.to].mhz + 3u) { move_anew(c); return; }
    c->mv.step = 3; c->mv.there = now_us(); c->mv.hop = 1; c->mv.look = c->mv.seen = 0;
    if (!c->mv.turns) c->mv.at = c->mv.first = c->mv.there;
    c->rf_ch = c->mv.to + 1;
    c->trail_at = c->trail_n;
    mlr_moved(&c->rate, MLR_SETTLE_HOP, now_us());
    mlc_arrived(&c->watch);
}
/* After each cycle on the new channel: is the VTX there? Only a bank read right says so (live, five of five and four of four times: within two cycles). If none comes it has not heard the count
 * and is still on the old channel, where it goes on for 1.95 s after our last call: so back there within a few cycles, and by turns, a little longer each time; at the end the old one.
 * (Until 0.7.2 we stayed, noticed the loss after 0.5 s and called anew. 0.7.3 took rows that stand out for the VTX: on 5735 they do while it sends on 5770, whose 40 MHz overlap these, so
 * we stayed where nothing could be read: 7 s without a picture, live 2026-12-29) */
#define MOVE_TURNS_US 1600000u
/* what noise, or a VTX on the next channel, looks like: the pretended VTX's part of it */
static int mock_like(const mlk_ctx *c) {
    const int d = c->mock_ch && c->rf_ch ? ml_channels[c->mock_ch - 1].mhz - ml_channels[c->rf_ch - 1].mhz : 0;
    return (d && d > -40 && d < 40) || rand() % 100 < 17;
}
static int move_turning(const mlk_ctx *c) { return c->mv.step == 4 || (c->mv.step == 1 && c->mv.turns) || (c->mv.step == 3 && c->mv.hop && !c->mv.right); }
static void move_cycle(mlk_ctx *c, int there) {
    if (c->mv.step != 3 || !c->mv.hop || c->mv.right || c->mv.flip) return;
    if (mock_away(c)) there = mock_like(c);
    else if (c->mock && !c->xw && !(soft(c) && c->x_play) && c->mv.look >= 2) { c->mv.right = now_us(); return; }      /* (the bench without banks to play has no video at 20 MHz) */
    c->mv.look++; c->mv.seen += there != 0;
    if (c->mv.look < 8 + 4 * (c->mv.turns / 2)) return;
    c->mv.flip = now_us() - c->mv.first < MOVE_TURNS_US || c->mv.to != c->mv.home ? 1 : 2;
}
/* a bank read right: was it sent on the new channel? (`sent`: its last piece came then; up to half a cycle later it can still be the old one's) */
static void move_right(mlk_ctx *c, uint64_t sent) { if (c->mv.step == 3 && !c->mv.right && sent > c->mv.there + 3500u) c->mv.right = now_us(); }
/* The VTX goes on for 1.95 s after the last call that it heard, then drops the link by itself. Gone within that time after a change of channel means that it has not heard us
 * there (or is not there): it does not need a silence before it is called again, and no 1.5 s to be sure */
#define MOVE_NEW_US   6000000u
#define MOVE_LOSE     70
/* (Read there once: it did follow, and what comes later is something else. Until 0.8.3 a wall within 6 s of a change counted as this: given up after 0.5 s, back 2 s later, live) */
static int move_new(const mlk_ctx *c) { return c->mv.there && !c->mv.right && now_us() - c->mv.there < MOVE_NEW_US; }
static int lose_after(const mlk_ctx *c) { return move_new(c) && c->lose > MOVE_LOSE ? MOVE_LOSE : c->lose; }
/* before each beacon; s: its number */
static void move_step(mlk_ctx *c, uint32_t s) {
    const uint64_t now = now_us();
    if (c->mv.step == 1 && (c->vrx.since == -2 || !c->vrx.count)) {
        if (c->vrx.since == -2) {                    /* it went during the count: it has not heard it to the end, so it is called where it was. (Until 0.8.3 on the new channel, and at
                                                      * 20 MHz: live 2026-12-29 the VTX was not found there in 57 s) */
            printf("ml-link: %6.2f s  the link went during the count: calling on %d MHz, where it was\nml-channel mhz=%d gone=1\n", mlk_secs(c), ml_channels[c->mv.from].mhz, ml_channels[c->mv.from].mhz);
            if (!c->mv.keep && c->xw) mll_change(&c->vrx, 40);
            chan_set(&c->vrx, c->mv.from); c->vrx.count = 0; c->mv.step = 0;
            fflush(stdout);
            return;
        }
        if (c->mv.keep && c->view_on && !c->view_back && c->hop_known && !c->move_slow) {   /* the beacon before this one was the count's last */
            c->mv.step = 4; c->mv.after = s; c->mv.due = 1; c->mv.asked = now;
            if (!c->mock && c->stay > 0) { c->stay--; chan_set(&c->vrx, c->mv.to); }
            if (c->mock) { c->mock_ch = (c->stay > 0 || gap_on(c) ? c->mv.from : c->mv.to) + 1; c->stay -= c->stay > 0; }
        } else move_anew(c);
    } else if (c->mv.step == 4) {
        if (now - c->mv.asked < 300000u) return;
        printf("ml-link: %6.2f s  no word from the radio on the change of channel: with a new stream\n", mlk_secs(c));
        move_anew(c);
    } else if (c->mv.step == 3 && c->mv.flip == 2) {
        /* read neither here nor there: if it seems to be here it is asked for the slowest rate and has another second (mlv_heard()); otherwise it is called anew, here */
        const int like = 2 * c->mv.seen > c->mv.look;
        printf("ml-link: %6.2f s  nothing can be read on %d MHz either, %.2f s after the change%s\n", mlk_secs(c), ml_channels[c->mv.to].mhz, (double)(now - c->mv.first) / 1e6, like ? ", though something is there: the slowest rate" : "");
        c->mv.step = 0; c->mv.flip = 0; c->mv.unsure = now;
        if (like && c->rate_on) { mlr_to(&c->rate, 2, now); mod_to(c, 2, "nothing can be read"); }
        else c->mv.unsure = 1u;
        mlc_refused(&c->watch, c->ch, c->mv.from, now);
        printf("ml-channel mhz=%d gone=1\n", ml_channels[c->mv.to].mhz);
        fflush(stdout);
    } else if (c->mv.step == 3 && c->mv.flip) {
        const int was = c->mv.to, again = was == c->mv.home;       /* where it was, and nothing there either: it is told once more, then to the new channel again */
        printf("ml-link: %6.2f s  nothing from the VTX can be read on %d MHz (like it: %d of %d cycles): to %d MHz%s\n", mlk_secs(c), ml_channels[was].mhz, c->mv.seen, c->mv.look, ml_channels[c->mv.from].mhz, again ? ", told again" : "");
        c->mv.to = c->mv.from; c->mv.from = was;
        chan_set(&c->vrx, c->mv.to); c->vrx.count = again ? MLL_COUNT : 0;
        c->mv.flip = 0; c->mv.turns++; c->mv.right = 0u;
        if (again) c->mv.step = 1;
        else { c->mv.step = 4; c->mv.after = s; c->mv.due = 1; c->mv.asked = now; }
        fflush(stdout);
    } else if (c->mv.step == 3) {
        const uint64_t right = c->mv.right; const int stayed = right && c->mv.hop && c->mv.to == c->mv.home;
        if (right && !stayed && (!c->mv.autom || !c->lev_fade) && c->rate_on && c->rate.now != c->rate.want) {       /* the rate had come down where the link was bad: here it begins at the one wanted */
            mlr_want(&c->rate, c->rate.want, now);
            mod_to(c, c->rate.now, "another channel");
        }
        if (stayed) { printf("ml-link: %6.2f s  the VTX had stayed on %d MHz\n", mlk_secs(c), ml_channels[c->mv.to].mhz); mlc_refused(&c->watch, c->ch, c->mv.from, now); }
        else if (right) mlc_followed(&c->watch);
        if (right) printf("ml-link: %6.2f s  the picture is back on %d MHz, %.3f s after the move\nml-channel mhz=%d moved=1\n", mlk_secs(c), ml_channels[c->mv.to].mhz, (double)(right - c->mv.at) / 1e6, ml_channels[c->mv.to].mhz);
        else if (now - c->mv.at > 60000000u) printf("ml-link: %6.2f s  no picture on %d MHz a minute after the move\n", mlk_secs(c), ml_channels[c->mv.to].mhz);
        else return;
        c->mv.step = 0;
        fflush(stdout);
    }
}
/* The signal's and the noise's height before the gain, against what they were while all was well: a loss with the noise up is somebody else's, one with the signal down is the way's */
static void air_level(mlk_ctx *c, const uint32_t s[4], const uint32_t q[4], uint32_t gain, int right) {
    double sig = -1e9, noi = 0;
    for (int i = 0; i < 4; i++) { const double g = 45 - 2 * (int)(gain >> (8 * i) & 0xffu), x = 10 * log10(s[i] + 1.0) - g; if (x > sig) sig = x; noi += (10 * log10(q[i] + 1.0) - g) / 4; }
    if (right >= 4) {
        if (!c->lev_have) { c->lev_sig = sig; c->lev_noi = noi; c->lev_have = 1; }
        c->lev_sig += (sig - c->lev_sig) / 256; c->lev_noi += (noi - c->lev_noi) / 256;
    }
    c->lev_fade = c->lev_have && sig < c->lev_sig - 8; c->lev_noisy = c->lev_have && noi > c->lev_noi + 5;
}
/* Each cycle with the VTX there. Only against what it was before, a signal that had always been weak, or one at QPSK, was nobody's fault but the channel's: 41 of 65 changes in the flights of 2026-12-31 */
static void sig_cycle(mlk_ctx *c, uint32_t p0, uint32_t quiet) {
    if (!quiet) return;
    const float db = p0 > quiet ? 10 * log10f((float)p0 / (float)quiet) + .01f : .01f;
    c->sig_db = c->sig_db == 0.f ? db : c->sig_db + .2f * (db - c->sig_db);
    c->sig_low = mlm_weak(c->sig_db, c->rate.now);
}
/* After each cycle, before the rate's rule: how many of its four banks were right (0 also if nothing came). Is another channel better? In the air too since 0.7.3: a change costs a cycle or
 * two (live 2026-12-29), and where the VTX does not follow we go back to it (move_cycle()). -> 1 if we go */
static int link_cycle(mlk_ctx *c, int right, int there) {
    c->trail[c->trail_n++ % 32u] = (uint8_t)right;
    if (c->trail_at && c->trail_n == c->trail_at + 14u) {
        printf("ml-hop: %6.2f s  banks right a cycle, ours in the middle:", mlk_secs(c));
        for (uint32_t k = c->trail_at - 6u; k != c->trail_n; k++) printf("%s %u", k == c->trail_at ? " |" : "", c->trail[k % 32u]);
        printf("\n");
        c->trail_at = 0u;
    }
    if (c->mv.step) return 0;
    const uint64_t now = now_us();
    const int known = c->air_us && now - c->air_us < 5000000u;
    const mlc_now n = { .ok = c->auto_ch && c->view_on && !c->mv.unsure && mlk_linked(c) && c->swap <= 0 && !c->vrx.count && !c->hunting && !mlc_pair_runs(&c->pair) && (c->w.step == MLW_AT20 || c->w.step == MLW_AT40),
                        .armed = !known || c->air.armed, .at40 = c->xw, .noisy = c->lev_noisy, .fade = (c->lev_fade && c->rate.now > 2) || (c->sig_low && !c->lev_noisy), .right = right, .none = !there };
    if (n.ok && c->cmd.state == MLC_SENDING) return 0;
    if (ear_unsure(c, now)) return 0;                                       /* (it may not hear us yet, and would not come along) */
    const int at = chan_at(c), to = mlc_cycle(&c->watch, c->ch, at, c->fcc, c->w.want, &n, now);
    if (to < 0) return 0;
    char why[120];
    snprintf(why, sizeof why, "%.0f of 100 lost over %.2f s%s%s; costs %.0f, there %.0f", c->watch.loss, (c->watch.why ? mlc_tiers[c->watch.why - 1].cycles : n.noisy ? MLC_DEAD : MLC_DEAD_QUIET) * c->period / AR8030_S2_TICKS_PER_US / 1e6,
             n.noisy ? ", noise up" : "", n.fade ? ", signal down" : "", mlc_cost(c->ch, at, c->fcc, c->w.want, now), mlc_cost(c->ch, to, c->fcc, c->w.want, now));
    return move_start(c, to, why, 1);
}
static int mock_pressed(const mlk_ctx *c) { return c->late > 0 && c->pair.t0 && now_us() > c->pair.t0 + (uint64_t)(c->late * 1e6); }
/* something in the way (--view-away)? */
static int gap_on(mlk_ctx *c) {
    if (c->gap_i >= c->away_n) return 0;
    const double t = mlk_secs(c) - c->away_from[c->gap_i];
    if (t < 0) return 0;
    const char kind = c->ear_as[0] ? c->ear_as[c->gap_i % (int)strlen(c->ear_as)] : 0;
    if (!c->gap_said) { c->gap_said = 1; c->kind = kind; if (kind) printf("ml-gap: %6.2f s  TEST %c: %s; our carrier %+d Hz\n", mlk_secs(c), kind, kind != 'n' ? "our calls look for it if it is deaf" : "nothing is done if it is deaf", c->ear.hz); }
    if (t < c->away_for[c->gap_i]) { if (t > 2.0) c->gap_drop = c->vrx.since != -2; return 1; }         /* (a pretended VTX drops the link then, as a real one: measured 2.01 s; 1.95 until 0.8.5) */
    printf("ml-gap: %6.2f s  nothing in the way any more, after %.2f s; %s\n", mlk_secs(c), c->away_for[c->gap_i], c->vrx.since != -2 ? "still linked" : c->silent_us ? "silent" : c->swap > 0 ? "a new stream" : "calling");
    c->gap_i++; c->gap_end = now_us(); c->gap_said = 0;
    return 0;
}
/* a bank read right */
static void gap_right(mlk_ctx *c, uint64_t now) {
    if (!c->gap_end) return;
    printf("ml-gap: %6.2f s  the picture is back %.2f s after it, at %d MHz\n", mlk_secs(c), (double)(now - c->gap_end) / 1e6, c->xw ? 40 : 20);
    c->gap_end = 0;
}
static int mock_away(mlk_ctx *c) {
    const int in = gap_on(c);
    if (c->mock && c->vrx.since == -2) { c->gap_drop = 0; c->drifted = 0; c->mock_moved = -4 * c->ear_lead; c->mk_heard = 0; c->mk_gap = 0; c->mk_mod = c->mk_in = 0; c->mk_row = 0; }
    if (in) return 1;
    if (!c->mock) return 0;
    return c->gap_drop || (mock_pressed(c) && !c->taken && (c->pair.step == MLP_D || c->pair.step == MLP_E)) || (c->mock_ch && c->rf_ch && c->mock_ch != c->rf_ch);
}
/* lost: is it called with the quick steps? (2: every other time, to compare them live) */
static void call_steps(mlk_ctx *c) { c->vrx.quick = c->called_us && (c->quick_ok == 1 || (c->quick_ok == 2 && (c->losses & 1u))); }
/* Lost at 40 MHz: called again in the running stream, whose cycle is the right one. (Until 0.8.5 with a new one: 0.55 s went by after each drop before the first call, 0.32 of them for programs that the DSP
 * had already. Seen in the logs of 0.8.4 and 0.8.5: the VTX then answered within 0.11 to 0.38 s, nine times of ten.) What belongs to the old link is forgotten, as with a new stream */
static void mlk_here(mlk_ctx *c) {
    c->here40 = 0;
    c->xw_sent = c->four_sent = c->mod_sent = 0;
    c->x_none = c->x_read = 0; c->x_dead = c->x_like = 0u; c->x_ok = c->d_ok; c->v_cycles = 0; c->block_us = 0;       /* (x_seek stays: so do the radio core's windows) */
    memset(c->x_cyc, 0, sizeof c->x_cyc); c->x_right_us = c->v20_right_us = 0; c->n_pend = 0;
    if (c->dist_n) c->dist_base = c->dist_m;
    c->dist_n = 0; c->dist_on_us = 0; c->x_on_us = now_us(); c->v20_us = 0;
    memset(&c->mv, 0, sizeof c->mv); c->mod_lost = 0; c->x_from = c->x_cycle;                       /* (until 0.8.6 a change of channel before the loss was left standing: the next link was given up after 0.5 s, live) */
    mlr_want(&c->rate, c->rate.want, now_us()); c->slow_first = 1;
    c->mod = c->mod_dsp = c->rate.now; c->vrx.top = c->mod / 2 + 1; c->mod_mark = 0; mdt_new(&c->dt); c->rate.settle = MLR_SETTLE_NEW;
    mlp_reset(&c->pics);
    printf("ml-link: %6.2f s  the stream goes on: called in it\n", mlk_secs(c));
}
#define MLK_HERE_MOST 430u                      /* calls, 3 s: then with a new stream after all */
/* --wide: the width by itself, looked at before each beacon */
static void mlk_auto(mlk_ctx *c) {
    if (c->swap > 0 || !c->end_us) return;
    const char *why; const uint64_t now = now_us();
    const int at40 = c->xw, went = c->w.step;
    const ml_width_in in = { .now = now, .linked = c->s04_us, .rate_since = c->rate.since, .on = c->view_on ? at40 ? c->x_on_us : c->v20_us : 0u, .right = at40 ? c->x_right_us : c->v20_right_us,
                             .moved = move_new(c), .gone = c->run_off, .lost = c->vrx.since == -2, .count = c->vrx.count, .rate = c->rate.now, .bind = mlc_pair_runs(&c->pair) ? 1 : c->vrx.since == -2 && !c->silent_us && c->rd_th_on && (!c->mock || c->rd_play) && mlc_who_need(&c->who, now) ? 2 : 0, .busy = ear_unsure(c, now) || move_turning(c) || c->mv.step == 1 || c->mv.step == 2 || c->mv.step == 4 || c->hunting || mlc_pair_runs(&c->pair) || c->cmd.state == MLC_SENDING, .here = wide_here(c) };
    const int go = mlw_step(&c->w, &in, &why);
    if (go == MLW_NOTHING && went == MLW_AGAIN40 && c->w.step == went && c->vrx.since == -2 && !c->silent_us && ++c->here_n >= MLK_HERE_MOST) {
        printf("ml-link: %6.2f s  called %u times in the running stream and not answered: with a new one\n", mlk_secs(c), c->here_n);
        mlk_swap(c, 40);
        return;
    }
    if (c->w.step == MLW_AT40 && (went == MLW_CALL40 || went == MLW_AGAIN40)) { c->here_n = 0; c->x_on_us = now; printf("ml-link: %6.2f s  linked anew at 40 MHz\n", mlk_secs(c)); }
    if (go == MLW_NOTHING) return;
    const int mhz = go == MLW_ASK40 || go == MLW_GO40 ? 40 : 20;
    if (go != MLW_GO40) mll_change(&c->vrx, mhz);
    if (go == MLW_GO20 || go == MLW_STAY20) c->vrx.count = 0;
    if (go == MLW_GO40 && went == MLW_AT40 && at40) { c->here40 = 1; c->here_n = 0; c->again = 1; }    /* the cycle is the right one already */
    else if (go == MLW_GO40 || go == MLW_GO20) { mlk_swap(c, mhz); c->again = go == MLW_GO40 && *why; }
    if (go == MLW_ASK40 || go == MLW_ASK20) c->w_change = now;
    if (go == MLW_STAY20 || (go == MLW_GO20 && went != MLW_COUNT20)) c->w_change = 0;     /* (the signal is gone) */
    printf("ml-link: %6.2f s  %s%s%s\n", mlk_secs(c), go == MLW_ASK40 ? "asking for 40 MHz: the count begins" : go == MLW_GO40 ? *why ? "calling at 40 MHz" : "the count is over: calling at 40 MHz" : go == MLW_ASK20 ? "asking for 20 MHz: the count begins"
           : go == MLW_GO20 ? "calling at 20 MHz" : "the link went during the count", *why ? ", " : "", why);
}
/* After something was in the way the VTX often hears nothing more of us and drops the link 2.0 s after the last call it had heard. Its reports tell (ml_ear.h); then each call is another one: earlier or
 * later within its slot, or beside our carrier. Only the call: the radio's schedule is moved once, by the lead that a call needs to come earlier, and reception stays as it is.
 * --view-ear=LETTERS, one for each --view-away: s it is looked for, n not; to compare them live; 0: off */
#define EAR_LOWER (-5500)
#define EAR_LEAD (MLE_REACH / 4)                /* samples of 11.2 MS/s */
_Static_assert(EAR_LEAD + MLE_REACH / 4 + MLB_LEN <= MLK_N, "the latest call in its slot");
static int ear_unsure(const mlk_ctx *c, uint64_t now) { return c->ear_ok && c->ear.known ? mle_unsure(&c->ear, now) : mlf_deaf(&c->fo, now); }
/* We hear it so badly that it cannot hear us any better: then it is not deaf, and the best call is the usual one */
static int ear_weak(const mlk_ctx *c) { return c->up_n >= 20 && c->rx_db + c->up_db < 3; }
static int ear_told(mlk_ctx *c, int report, double db, int missed) {
    ml_ear *const e = &c->ear;
    const uint64_t now = now_us(); const int on = e->on, was = mle_unsure(e, now), n = e->cand_n;
    const double after = (now - e->told_us) / 1e6;
    if (c->vrx.since == -2) return 0;
    if (!mle_word(e, now, report, (uint32_t)lround(db * (report ? 10 : 100) + 5000) | (uint32_t)missed << 16, missed)) return 0;
    if (!was && c->rx_db > 0) { const float d = (float)db - c->rx_db; c->up_db = c->up_n ? c->up_db + .05f * (d - c->up_db) : d; c->up_n++; }
    if (on == 1 && e->on != 1) {
        printf("ml-ear: %6.2f s  IT HEARS US AGAIN (%.1f dB, %d calls missed), after %u calls of other kinds and %.2f s without a word (made %d ahead): one of", mlk_secs(c), db, missed, e->sent, after, (int)(c->ear_seq - c->tlm.consume_seq));
        for (int i = 0; i < e->cand_n; i++) printf(" %+d/%+d", e->cand[i].at, e->cand[i].hz + e->hz);
        printf("\n");
    } else if (on == 2 && e->cand_n != n) printf("ml-ear: %6.2f s  heard: one of %d\n", mlk_secs(c), e->cand_n);
    else if (on == 1) printf("ml-ear: %6.2f s  it heard one (%.1f dB); all sorts of calls go on\n", mlk_secs(c), db);
    else if (was && !on) printf("ml-ear: %6.2f s  it hears us, %.2f s after its last word\n", mlk_secs(c), after);
    if (e->on == 4 && on != 4) printf("ml-ear: %6.2f s  THE CALL IT HEARS: %+d samples, %+d Hz\n", mlk_secs(c), e->found.at, e->found.hz + e->hz);
    if (c->dt.doubt && !c->mod_mark && (int32_t)(c->tlm.consume_seq - c->mod_seq) >= 3) { mdt_asked(&c->dt, 0); c->mod_seq = c->tlm.consume_seq - 3u; }       /* (now it has heard of the other rate) */
    return 1;
}
/* before each call: what it is to be */
static void ear(mlk_ctx *c) {
    ml_ear *const e = &c->ear;
    const uint64_t now = now_us();
    c->ear_try = (mle_try){ 0, 0 };
    if (!c->ear_ok || !c->xw || !c->view_on || !mlk_linked(c) || c->swap > 0) { if (e->told || e->on || e->any || e->rights) mle_new(e); return; }
    const int moving = c->vrx.count || c->mv.step == 1 || c->mv.step == 2 || c->mv.step == 4;
    if (!e->on && mle_deaf(e) && c->kind != 'n' && !moving && !c->fo_ask && now - c->fo_us > 30000u && !ear_weak(c)) {
        printf("ml-ear: %6.2f s  its picture comes, but nothing new from it for %.2f s (%d banks, the same report %d times): it does not hear us. Each call another one\n", mlk_secs(c), e->told ? (double)(now - e->told_us) / 1e6 : 0.0, e->rights, e->same + 1);
        mle_start(e, now); c->ears++;
        e->hear = 1; c->hear_n = 0; mhe_start(&c->hr, e->last_n ? e->last.hz : 0, e->hz);
        if (!c->ear_lead && !e->hear) { c->ear_lead = EAR_LEAD; c->ear_seen = 4 * EAR_LEAD; c->fo_ask = -4 * EAR_LEAD; c->ear_late = 1; c->fo_home += 4 * EAR_LEAD; }
        mlf_seek(&c->seek, c->fo_home);
    }
    e->rest = c->away_n && c->ear_as[0] && c->ear_as[c->gap_i % (int)strlen(c->ear_as)] == 'c' ? EAR_LOWER : 0;       /* (a test: does it wake up right if we are lower?) */
    if (moving) { c->ear_try.hz = (int16_t)e->hz; return; }
    if (e->hear && (e->on == 1 || e->on == 2)) { c->ear_try.hz = (int16_t)mhe_call(&c->hr); e->sent++; return; }
    c->ear_try = mle_call(e, now - c->x_right_us < 30000u, now);
    if (e->on == 4 && !c->fo_ask && now - c->fo_us > 30000u) {              /* the schedule goes there, and the calls are ours again, on the carrier where it listens */
        c->fo_ask = e->found.at; mle_there(e, now); c->ear_try = (mle_try){ 0, (int16_t)e->hz };
        printf("ml-ear: %6.2f s  all our calls go %+d samples, %+d Hz\n", mlk_secs(c), c->fo_ask, e->hz);
        mlf_new(&c->fo);
    }
}
/* our carrier so much higher, from the burst's first sample on */
static void ear_carrier(mlk_ctx *c, int hz) {
    if (c->co2_hz == hz) return;
    float a[16], b[16]; const double w = 2 * M_PI * hz / MLK_TX_HZ; double re = 1, im = 0; const double sr = cos(16 * w), si = sin(16 * w);
    for (int k = 0; k < 16; k++) { a[k] = (float)cos(w * k); b[k] = (float)sin(w * k); }
    for (int i = 0; i < MLB_LEN; i += 16) {
        const float r = (float)re, m = (float)im;
        for (int k = 0; k < 16; k++) { const float x = r * a[k] - m * b[k], y = r * b[k] + m * a[k]; c->co2[i + k] = c->co[i + k] * x - c->si[i + k] * y; c->si2[i + k] = c->co[i + k] * y + c->si[i + k] * x; }
        const double n = re * sr - im * si; im = re * si + im * sr; re = n;
    }
    c->co2_hz = hz;
}
/* --view-deaf=AT,HZ,W,F[,...], one for each --view-away: from then on the pretended VTX listens AT samples and HZ beside where it did, W and F wide; once it hears a call it listens there, 60 samples and
 * 3 kHz wide. While it hears us it sends a link record every 107 ms and a report every 150, and while it does not its last report every third cycle, as the real one does. --view-drift: its rows are so far off as well. It drops the link 2.0 s after the last call that it heard */
#define MK_LATE 2                               /* cycles more until its new blocks come (so that they come three after the call was made, as live) */
static void mock_hears(mlk_ctx *c) {
    const uint64_t now = now_us();
    if (!c->mk_n || !mlk_linked(c)) return;
    const int in = gap_on(c), dumb = in || c->mod_dsp != c->mk_mod; const double at = c->mock_moved + 4 * c->ear_lead + c->ear_try.at, hz = c->ear_try.hz;       /* (what it says comes with its picture) */
    if (c->mk_in && !--c->mk_in) { printf("ml-rate: %6.2f s  BENCH: the VTX sends %d bits a tone from here\n", mlk_secs(c), c->mk_next); c->mk_mod = c->mk_next; }
    if (!c->mk_heard) { c->mk_mod = c->mk_next = c->mod; c->mk_in = 0; c->mk_heard = now; c->mk_at = at; c->mk_hz = 0; c->mk_w = 60; c->mk_f = 3000; c->mk_lock = 1; c->mk_pipe = 0; c->mk_due = 0; c->mk_miss = c->mk_err = 0; c->mk_rn = -4; c->mk_db = 14; }
    if (!c->mk_row) c->mk_row = at + 1e-3;
    if (!in && c->drift && now - c->mk_heard > 20000u) { const double by = c->drift / 143.0; c->drifted += by; c->mk_row += by; c->mk_at += by; }
    if (in && !c->mk_gap) { const int k = c->gap_i % c->mk_n; c->mk_gap = 1; c->drifted += c->drift; c->mk_row += c->drift; c->mk_at += c->drift + c->mk[k].at; c->mk_hz = c->mk[k].hz; c->mk_w = c->mk[k].w; c->mk_f = c->mk[k].f; c->mk_lock = c->mk_same = 0; }
    c->mk_pipe >>= 1; c->mk_new = c->mk_pipe & 1u;
    if (c->mk_due && !--c->mk_due) { c->mk_word = now; if (!dumb) (void)ear_told(c, 0, c->mk_db + .3, 0); }
    c->mk_rn++;
    if (!dumb && (c->mk_rn == 0 || (c->mk_rn > 0 && c->mk_rn % 3 == 0 && now - c->mk_heard > 20000u))) (void)ear_told(c, 1, c->mk_db, c->mk_err);
    if (in) { c->mk_miss += c->mk_miss < 255; return; }
    c->mk_gap = 0;
    /* it hears two of three calls in its window; to the same call again and again it locks on, and hears them all */
    const int near = fabs(at - c->mk_at) <= c->mk_w && fabs(hz - c->mk_hz) <= c->mk_f;
    c->mk_same = near && fabs(hz - c->mk_prev) <= 300 ? c->mk_same + 1 : 0; c->mk_prev = hz; if (c->mk_same >= 3) c->mk_lock = 1;
    if (near && (c->mk_lock || rand() % 100 < 65)) {
        c->mk_pipe |= 1u << MK_LATE;
        if (now - c->mk_heard > 300000u) printf("ml-ear: %6.2f s  BENCH: the VTX hears the call at %+.0f samples, %+.0f Hz, %.2f s after the last one\n", mlk_secs(c), at, hz, (double)(now - c->mk_heard) / 1e6);
        c->mk_heard = now; if (c->mk_lock) { c->drifted += at - c->mk_row; c->mk_row = at + 1e-3; c->mk_at = at; c->mk_hz = hz; c->mk_w = 60; c->mk_f = 3000; }
        if (c->mod != c->mk_next) { c->mk_next = c->mod; c->mk_in = 7; }
        if (!c->mk_due && now - c->mk_word > 107000u) c->mk_due = 4;
        if (c->mk_rn > 21) { c->mk_rn = -4; c->mk_err = c->mk_miss; c->mk_db = c->mk_db > 14.9 ? 14 : c->mk_db + .1; }
        c->mk_miss -= c->mk_miss > 0;
    } else { c->mk_miss += c->mk_miss < 255; if (now - c->mk_heard > 2000000u) c->gap_drop = 1; }
}
/* the message and burst for seq s, into slot s & 1 */
static void mlk_make(mlk_ctx *c, uint32_t s) {
    if (c->mock) {                                  /* bench, transmitter off: as if a VTX answered after 20 calls and stayed */
        if (c->vrx.since == -2) { if (c->away_n && c->mock_ch) c->rf_ch = chan_at(c) + 1; else c->mock_ch = c->rf_ch = 0; }       /* (with --view-away it answers only where it is) */
        const int away = mock_away(c);
        if (!away) c->run_off = 0;
        if (c->pair.step == MLP_C && c->late > 0) { if (!mock_pressed(c)) c->pair.last = now_us(); else if (!c->pair.known) c->taken = 1; }     /* it answers on; or takes our number and starts again */
        if (c->vrx.since != -2 || c->silent_us || away) c->mock_n = 0;
        else if (c->pair.step == MLP_A) { if (++c->mock_n >= 60) { c->mock_n = 0; mlc_pair_heard(&c->pair, now_us()); printf("ml-link: %6.2f s  BENCH: a VTX in pairing mode answers\n", mlk_secs(c)); } }
        else if (c->pair.step == MLP_B || c->pair.step == MLP_C) c->mock_n = 0;
        else if (++c->mock_n >= 20) { if (c->pair.step == MLP_D) mlc_pair_heard(&c->pair, now_us()); if (c->who.on) c->mock_n = 0; else if (!who_first(c)) { call_steps(c); mll_heard(&c->vrx, c->vtx); printf("ml-link: %6.2f s  BENCH: taken as answered\n", mlk_secs(c)); } }
    }
    if (c->mv.step) move_step(c, s);
    if (c->widen_s > 0) mlk_widen(c);
    else if (c->wide_ok && c->mv.step != 1 && c->mv.step != 2 && c->mv.step != 4) mlk_auto(c);
    uint8_t m[36];
    const uint64_t began = now_us();
    /* a cycle left out (mlk_silence(), or none ready in time) puts every later beacon one cycle further on */
    const double on = (double)c->anchor + c->period * ((double)s + (c->tlm_ok ? c->tlm.misses : 0u));
    if (c->ctl) ctl_element(c);
    ear(c);
    if (c->mock) mock_hears(c);
    const int linked = mll_next(&c->vrx, (uint32_t)(uint64_t)llround(on / AR8030_S2_TICKS_PER_US), m);
    const int st = c->vrx.since == -2 ? 0 : mll_state(&c->vrx);
    if (c->mod_mark) { c->mod_mark = 0; c->mod_seq = s; }
    if (st != c->last_state || linked != c->last_linked)
        printf("ml-link: %6.2f s  seq %u: sending %s, state %02x, %s layout\n", mlk_secs(c), s,
               c->vrx.since == -2 ? "waiting (beacon)" : "to the VTX", c->vrx.since == -2 ? 7 : st, linked ? "linked" : "waiting");
    if (st == c->vrx.top && c->vrx.since >= MLL_TO_LINKED) { if (!c->s04_us) c->s04_us = now_us(); } else c->s04_us = 0;
    c->last_state = st;
    c->last_linked = linked;
    static mlb_cf w[MLB_LEN];
    mlb_build(&c->tb, m, linked, w);
    ar8030_ci16 *o = c->iq[s % 3u];
    _Static_assert(sizeof *o == 4, "two of 16 bits");
    c->ear_seq = s;
    const int from = c->ear_lead + c->ear_try.at / 4, hz = c->ear_try.hz;        /* (mostly 0) */
    if (hz) ear_carrier(c, hz);
    memset(o, 0, (size_t)from * sizeof *o);
    mlb_send(w, hz ? c->co2 : c->co, hz ? c->si2 : c->si, c->rms, (int16_t (*)[2])(void *)(o + from));
    memset(o + from + MLB_LEN, 0, (size_t)(MLK_N - MLB_LEN - from) * sizeof *o);
    const uint32_t took = (uint32_t)(now_us() - began);
    c->make_s += took; c->make_n++; if (took > c->make_most) c->make_most = took;
}

static void mlk_status(mlk_ctx *c) {
    const double n = c->seen_s ? c->seen_s : 1;
    const double mean = c->res_s / n, sd = sqrt(fmax(0.0, c->res2_s / n - mean * mean));
    printf("ml-link: %3.0f s  VTX seen %u of %u (offset %+.2f us, spread %.2f), long bursts anywhere %u (last %.0f us after ours) | %s | staged %u, fired %u, missed %u, late %u, "
           "on air seq %u, watchdog %u | slots %u missed %u stale %u\n",
           mlk_secs(c), c->seen_s, c->looked_s, mean, sd, c->any_s, c->any_ph,
           c->vrx.since == -2 ? "waiting" : c->vrx.since < MLL_TO_02 ? "naming the VTX" : mll_state(&c->vrx) == 2 ? "state 02" :
           mll_state(&c->vrx) == 3 ? "state 03" : "state 04 (linked)",
           c->staged + 2u, c->tlm.fires, c->tlm.misses, c->tlm.late, c->tlm.consume_seq, c->tlm.wd_trips,
           c->slots_seen, c->slots_missed, c->slots_stale);
    c->seen_s = c->looked_s = c->any_s = 0u;
    c->res_s = c->res2_s = 0;
    fflush(stdout);
}

/* The power at stream samples [a, b), averaged; -1 if they are not (all) in the ring */
static double mlk_power(const mlk_ctx *c, double a, double b) {
    const ml_mark *m = &c->mark;
    const int64_t r0 = (int64_t)(a - (double)m->first), r1 = (int64_t)(b - (double)m->first);
    if (r0 < 0 || r0 < m->n - ML_BUF || r1 > m->n || r1 <= r0) return -1;
    double sum = 0;
    for (int64_t i = r0; i < r1; i++) sum += m->p[i % ML_BUF];
    return sum / (double)(r1 - r0);
}

/* A VTX burst, not just the end of our receiver's mute (which comes some 20 us before where the VTX belongs, and fooled the first
 * live run): every 0.5 ms piece from 0.3 to 5.0 ms after the edge over MLK_BODY times the gap 5.45..5.70 ms after it, before
 * our next burst. B1's stream: 138 of 138 VTX bursts pass; B2's: 0 of 138 mute ends. */
static int mlk_is_vtx(const mlk_ctx *c, double m) {
    const double gap = c->wide_on ? mlk_power(c, m + 29900, m + 31100) : mlk_power(c, m + 30520, m + 31920);
    if (gap < 0) return 0;
    for (int a = 1680; a < (c->wide_on ? 25200 : 28000); a += 2800) {
        const double piece = mlk_power(c, m + a, m + a + 2800);
        if (piece < 0 || !(piece > MLK_BODY * gap)) return 0;
    }
    return 1;
}

/* --dump: write what the ring holds, then MLK_POST more slots as they come */
static void mlk_trigger(mlk_ctx *c, const char *why) {
    if (!c->dump || c->trig) return;
    c->trig = 1;
    printf("ml-link: %6.2f s  keeping the stream: %u ms before this and %u after (%s)\n", mlk_secs(c),
           c->ring_n < MLK_PRE ? c->ring_n : MLK_PRE, MLK_POST, why);
}

/* at the end, with the radio quiet: the kept stream to the file, in time order */
static void mlk_write_dump(mlk_ctx *c) {
    if (!c->dump) return;
    const uint32_t have = c->ring_n < MLK_PRE ? c->ring_n : MLK_PRE;
    for (uint32_t i = c->ring_n - have; i < c->ring_n; i++) {
        fwrite(c->ringh[i % MLK_PRE], sizeof c->ringh[0], 1u, c->dump);
        fwrite(c->ring[i % MLK_PRE], sizeof c->ring[0], 1u, c->dump);
    }
    for (uint32_t i = 0; i < c->post_n; i++) {
        fwrite(c->ringh[MLK_PRE + i], sizeof c->ringh[0], 1u, c->dump);
        fwrite(c->ring[MLK_PRE + i], sizeof c->ring[0], 1u, c->dump);
    }
    printf("ml-link: stream written: %u slots (%s)\n", have + c->post_n, c->trig ? "around the trigger" : "nothing triggered: the last ones");
}

/* A VTX whose link broke wants silence before it is called again (AVATAR-OPENRF, docs/PORTING.md: 2.4 s; AVATAR-SBC-VRX, docs/RESEARCH.md: 3 s). It goes on
 * for ~1.8 s without us, then listens. A beacon that is not staged is a cycle left out, nothing else. (Bursts at a wrong place after a loss, taken for "only its
 * carrier" until 0.5.2, were our own clock: mlk_slot_cb()) */
#define MLK_SILENCE_US 2500000u
static void mlk_silence(mlk_ctx *c, const char *why) {
    const uint32_t us = MLK_SILENCE_US;
    c->silent_us = now_us() + us;
    c->run_on = 0; c->carrier_s = 0;
    printf("ml-link: %6.2f s  silent for %.1f s before calling again (%s)\n", mlk_secs(c), us / 1e6, why);
}

/* Not heard for longer than the VTX goes on without us: it has dropped the link as well and waits to be called, so no silence first (live 2026-12-29, 0.7.3: called at once it answered within 0.2 s of its
 * dropping the link). If nothing was read since the last time, that did not work: then with the silence. `right`: the last bank read right */
static void mlk_call(mlk_ctx *c, uint64_t right) {
    c->losses++;
    if (c->called_us && right < c->called_us) { c->called_us = 0; mlk_silence(c, "lost again before anything was read"); return; }
    c->called_us = now_us(); c->run_on = 0; c->carrier_s = 0;
    printf("ml-link: %6.2f s  called again at once (the VTX has dropped the link by itself)\n", mlk_secs(c));
}

/* long bursts at any phase (the VTX switching on need not line up with us yet) */
static void mlk_anywhere(mlk_ctx *c) {
    double m;
    while (ml_mark_next(&c->mark, &m)) if (c->n_pend < MLK_PEND) c->pend[c->n_pend++] = m;
    int k = 0;
    for (int i = 0; i < c->n_pend; i++) {
        const double mi = c->pend[i];
        if (mi + 33000.0 > (double)c->idx) { c->pend[k++] = mi; continue; }
        if (!mlk_is_vtx(c, mi)) continue;
        c->any++; c->any_s++;
        if (c->started) {
            double ph = fmod((double)c->idx_tick0 + mi * MLK_TPS - (double)c->anchor, c->period);
            if (ph < 0) ph += c->period;
            c->any_ph = ph / AR8030_S2_TICKS_PER_US;
        }
        if (c->end_us && !c->dump_only_at) mlk_trigger(c, "a long burst");
    }
    c->n_pend = k;
}

/* the VTX after each of our bursts that the stream now covers */
static void mlk_listen(mlk_ctx *c) {
    for (;;) {
        const double expect = (double)c->anchor + c->period * (double)c->chk + c->vtx_off;
        const double ei = (expect - (double)c->idx_tick0) / MLK_TPS;
        if (ei + 33000.0 > (double)c->idx) return;              /* up to the gap after its burst */
        c->chk++;
        if (ei - c->win - 500.0 < (double)(c->idx - ML_BUF)) continue;   /* before a gap: not looked at */
        double m;
        const int got = ml_mark_at(&c->mark, ei, c->win, &m) && mlk_is_vtx(c, m) && (c->mock || !gap_on(c));
        c->looked++; c->looked_s++;
        const double r = got ? (m - ei) * MLK_TPS / AR8030_S2_TICKS_PER_US : 0.0;
        if (c->silent_us && now_us() < c->silent_us) { c->run_on = 0; continue; }
        if (got && c->pair.step == MLP_C) c->pair.last = now_us();
        if (got) { c->seen++; c->seen_s++; c->res_s += r; c->res2_s += r * r; }
        if (c->vrx.since == -2) {             /* a run: marks in a row that agree within MLK_RUN_US (noise falls anywhere in the window) */
            if (got && c->run_on > 0 && fabs(r - c->run_r) < MLK_RUN_US) c->run_on++;
            else c->run_on = got ? 1 : 0;
            if (got) c->run_r = r;
            c->run_off = 0;
        } else if (got && fabs(r - c->vtx_r) < MLK_KEEP_US) {   /* heard: only marks near its offset count, which follows slowly */
            c->vtx_r += 0.05 * (r - c->vtx_r);
            c->run_off = c->else_on = 0;
        } else {
            c->run_off++;
            /* its first bursts come up to 0.1 ms late, then it settles: followed there. (Kept at the first place, a VTX that was there all the time was given up
             * after 1.5 s: three of the four starts of 2026-12-28's last session) */
            if (got) { c->else_on = c->else_on > 0 && fabs(r - c->else_r) < MLK_RUN_US ? c->else_on + 1 : 1; c->else_r = r; }
            if (c->else_on >= c->hear) {
                printf("ml-link: %6.2f s  the VTX now at offset %+.2f us (was %+.2f)\n", mlk_secs(c), r, c->vtx_r);
                c->vtx_r = r; c->run_off = c->else_on = 0;
            }
        }
        if (c->pair.step == MLP_A && c->run_on >= c->hear) { mlc_pair_heard(&c->pair, now_us()); c->run_on = 0; }
        else if (c->pair.step == MLP_B || c->pair.step == MLP_C) { }                /* (pair_step() goes on) */
        else if (c->vrx.since == -2 && c->run_on >= c->hear && !c->who.on) {
            if (c->pair.step == MLP_D) mlc_pair_heard(&c->pair, now_us());
            c->vtx_r = c->run_r;
            c->run_on = 0;
            if (!who_first(c)) mlk_name(c, "VTX heard");
        } else if (c->vrx.since != -2 && (move_new(c) ? c->run_off >= lose_after(c) : mlh_lost(c->run_off, c->lose, (uint64_t)(c->run_off * c->period / AR8030_S2_TICKS_PER_US)))) {
            const int moved = move_new(c);
            mll_lost(&c->vrx);
            printf("ml-link: %6.2f s  VTX not heard for %d cycles: back to waiting%s\n", mlk_secs(c), c->run_off, moved ? " (it has not heard us on the new channel: called at once)" : "");
            mlc_pair_lost(&c->pair, now_us());
            if (!moved) mlk_call(c, c->x_right_us > c->v20_right_us ? c->x_right_us : c->v20_right_us); else c->run_on = 0;
        }
    }
}

/* bench, --view-film: an H.265 file's pictures, over and over, in place of the ones received: other scenes than the recorded one, with everything else as busy as ever */
static struct { uint8_t *d; size_t at[2048]; int n, i, hold; } g_film;       /* hold: stands still from that picture on (--view-film-hold), to be photographed */
static int film_read(const char *path) {
    FILE *f = fopen(path, "rb"); size_t n; int slice = 1;
    if (!f || !(g_film.d = malloc(24u << 20))) return -1;
    n = fread(g_film.d, 1, 24u << 20, f); fclose(f);
    for (size_t i = 0; i + 5 < n; i++) {
        if (g_film.d[i] || g_film.d[i + 1] || g_film.d[i + 2] != 1) continue;
        const int t = g_film.d[i + 3] >> 1 & 63, first = t < 32 ? g_film.d[i + 5] >> 7 : t == 32 || t == 33 || t == 34 || t == 35 || t == 39;
        if (first && slice && g_film.n < 2047) g_film.at[g_film.n++] = i && !g_film.d[i - 1] ? i - 1 : i;
        slice = t < 32; i += 2;
    }
    g_film.at[g_film.n] = n;
    return g_film.n ? 0 : -1;
}
/* --view-decode: the panel's thread, which alone waits for the decoder */
#define MLQ 8
static void *mlq_run(void *arg) {
    mlk_ctx *c = arg;
    static uint8_t *buf; static size_t cap;
    fpvos_video_first();
    pthread_mutex_lock(&c->q_mu);
    for (;;) {
        while (!c->q_n && !c->q_stop) pthread_cond_wait(&c->q_cv, &c->q_mu);
        if (!c->q_n) break;
        const int i = c->q_head; const size_t len = c->q_len[i];
        if (len > cap) { free(buf); cap = len; buf = malloc(cap); }
        if (buf) memcpy(buf, c->q_buf[i], len);
        const int big = c->q_big[i]; const uint64_t when = c->q_taken[i];
        const uint64_t taken = c->q_cap_us[i]; const int sixty = c->cap_n60 > 90u && c->follow == 1 && !c->locked60;
        if (sixty) c->locked60 = 1;
        c->q_head = (c->q_head + 1) % MLQ; c->q_n--;
        pthread_mutex_unlock(&c->q_mu);
        if (c->vout && big && big != c->dec_h) {   /* another picture size: the decoder and the plane anew */
            pthread_mutex_lock(&c->vo_mu);
            c->dec_h = big; c->dec_w = big == 720 ? 1280 : 1920;
            c->vout = fpvos_video_again(c->vout, FPVOS_CODEC_HEVC, c->dec_w, c->dec_h, c->lease);
            if (c->vout && c->follow == 2) fpvos_video_pace(c->vout);
            fpvos_video_show_ui(c->vout, 1);
            pthread_mutex_unlock(&c->vo_mu);
            printf("ml-link: HEVC %dx%d decoder %s\n", c->dec_w, c->dec_h, c->vout ? "open" : "NOT open");
            if (!c->vout) printf("ml-size %d\n", c->dec_h);        /* the session starts us again with --view-size */
            fflush(stdout);
        }
        const uint64_t t = now_us();
        if (when) {
            pthread_mutex_lock(&c->lat_mu);
            c->lat[c->lat_n % 64u].pts = t; c->lat[c->lat_n++ % 64u].taken = when;
            pthread_mutex_unlock(&c->lat_mu);
        }
        /* 60 pictures a second on the panel's own 100 Hz are shown for one refresh and two by turns: movement stumbles. So the panel goes at the camera's rate */
        if (sixty && c->vout) printf("ml-link: the camera takes 60 pictures a second: the panel %s\n", fpvos_video_follow(c->vout, 60) == 0 ? "is to follow it" : "cannot follow it");
        if (c->vout && taken) fpvos_video_captured(c->vout, t, taken);
        if (g_film.n) { const int over = g_film.hold && g_film.i >= g_film.hold, k = g_film.i % g_film.n; g_film.i += !over; if (c->vout && !over) (void)fpvos_video_submit_au(c->vout, g_film.d + g_film.at[k], g_film.at[k + 1] - g_film.at[k], t); }
        else if (buf && c->vout) (void)fpvos_video_submit_au(c->vout, buf, len, t);
        if (now_us() - t > 100000u) c->q_slow++;
        pthread_mutex_lock(&c->q_mu);
    }
    pthread_mutex_unlock(&c->q_mu);
    return NULL;
}
/* --view-decode: a picture for the panel: into the queue, never waiting */
static void mld_au(const uint8_t *annexb, size_t len, int key, void *ctx) {
    mlk_ctx *c = ctx;
    { const uint64_t now = now_us(), was = c->pic_us;
      if (was && now - was > 60000u && now - was < 5000000u) { const double s = (double)(now - was) / 1e6; c->still_many++; c->still_all += s; if (s > c->still_most) c->still_most = s; printf("ml-still: %6.2f s  no new picture for %.0f ms (%u banks read meanwhile, %u of them old ones)\n", mlk_secs(c), s * 1e3, c->still_n, c->still_old); }
      c->still_n = c->still_old = 0; c->pic_us = now; }
    c->d_pics++; c->d_pics_s++; c->d_keys_s += key != 0;
    /* Its capture time: the VTX's, made 64 bits; if its notes were lost, a picture's time after the one before */
    const uint32_t step = c->cap_n60 > 30u ? 16667u : 10000u;
    const uint32_t d = c->pics.stamped && c->cap_have ? c->pics.capture - c->cap_last : step;
    if (c->pics.stamped || c->cap_have) {
        if (d > 2000000u) { c->cap_n60 = c->cap_odd = 0; }
        else if (d % 16667u < 400u || d % 16667u > 16267u) c->cap_n60++;
        else if (++c->cap_odd > 20u) c->cap_n60 = c->cap_odd = 0;
        c->cap_us = c->cap_have ? c->cap_us + (d > 2000000u ? 2000000u : d) : 1000000u;
        c->cap_last = c->pics.stamped ? c->pics.capture : c->cap_last + d;
        c->cap_have = 1;
    }
    if (c->save && (c->saved < 600u || c->save_pipe) && fwrite(annexb, 1, len, c->save) == len) c->saved++;   /* (at most 600: /tmp holds 32 MB) */
    if (!c->q_on) return;
    pthread_mutex_lock(&c->q_mu);
    if (c->q_wait_key && key) c->q_wait_key = 0;
    if (c->q_n == MLQ || c->q_wait_key) {      /* full, or after a drop: until a keyframe */
        c->q_wait_key = 1; c->q_dropped++; c->q_dropped_s++;
    } else {
        const int i = (c->q_head + c->q_n) % MLQ;
        if (len > c->q_cap[i]) { uint8_t *b = realloc(c->q_buf[i], len); if (b) { c->q_buf[i] = b; c->q_cap[i] = len; } }
        if (len <= c->q_cap[i]) {
            memcpy(c->q_buf[i], annexb, len); c->q_cap_us[i] = c->cap_us; c->q_big[i] = c->pics.h >= 1000 ? 1080 : c->pics.h == 720 ? 720 : 0;
            c->q_taken[i] = c->pics.stamped ? clk_taken(c, c->pics.capture, now_us()) : 0u; c->q_len[i] = len; c->q_key[i] = key; c->q_n++;
            pthread_cond_signal(&c->q_cv);
        }
    }
    pthread_mutex_unlock(&c->q_mu);
}

/* A bank's video, to the pictures; runs: of a damaged one, the pieces that are right */
static void mld_part(mlk_ctx *c, int seq, const uint8_t *video, int n, const uint16_t (*run)[2], int runs) {
    if (c->d_seq >= 0 && seq != ((c->d_seq + 1) & 0xff)) c->d_gaps++;
    c->d_seq = seq;
    c->d_video += (uint32_t)n; c->d_video_s += (uint32_t)n;
    const uint64_t t = now_us();
    if (c->block_us && t - c->block_us > 200000u) mlp_gap(&c->pics);     /* 128 blocks are 0.22 s at 40 MHz */
    c->block_us = t;
    mlp_part(&c->pics, seq, video, (size_t)n, run, runs);
    if (c->pair.step == MLP_E) mlc_pair_video(&c->pair, t);
}
static void mld_block(mlk_ctx *c, int seq, const uint8_t *video, int n) { mld_part(c, seq, video, n, NULL, 0); }
/* --view-decode: the banks of a cycle */
static void mld_slot(mlk_ctx *c, const uint8_t *slot) {
    const uint8_t *v = slot + ML_DEC_AT;
    if (rd32(v) != ML_DEC_MARK) return;
    const uint32_t banks = rd32(v + 4u) & 15u, pairs_said = rd32(v + 4u) >> 8 & 63u;
    const int pairs = pairs_said == 8u || pairs_said == 16u || pairs_said == 24u ? (int)pairs_said : 4 * c->mod;   /* (the rate this cycle was decoded at) */
    uint32_t right = 0u;
    const int go = rd32(v + 12u) != 0u, there = (int)(rd32(v + 12u) >> 1 & 1u);     /* read; and row 0 stood out (ap_fpvos.c, ML_HELD) */
    c->d_go_s += (uint32_t)there; c->d_held_s += go && !there;
    c->d_rows_s += rd32(v + 16u);
    if (rd32(v + 20u) > c->d_rtook_s) c->d_rtook_s = rd32(v + 20u);
    if (rd32(v + 24u) > c->d_btook_s) c->d_btook_s = rd32(v + 24u);
    c->d_p0_s += there ? rd32(v + 28u) : 0u;
    if (there) { c->d_turned = (int32_t)rd32(v + 40u); c->d_cfo = (int32_t)rd32(v + 60u); }
    static uint8_t bytes[MLBH_BYTES], video[MLBH_VIDEO_MOST];
    if (rd32(slot + 0x9800u) == 0x4d4c4c47u) { for (int r = 0; r < 52; r++) c->d_lag[r] += rd32(slot + 0x9804u + 4u * (uint32_t)r); c->d_lag_n++; }
    if (rd32(slot + 0x9900u) == 0x4d4c3441u) {   /* 'ML4A': the antennas and the rows' place */
        const uint8_t *f = slot + 0x9900u;
        c->v4_ants = (int)rd32(f + 4u); c->v4_ant = (int)rd32(f + 8u); c->v4_place = (int32_t)rd32(f + 12u); c->v4_err = (int32_t)rd32(f + 16u);
        for (uint32_t i = 0; i < 4u; i++) { c->v4_s[i] += rd32(f + 20u + 4u * i); c->v4_q_s[i] += rd32(f + 36u + 4u * i); c->v4_w[i] = rd32(f + 52u + 4u * i); }
        c->v4_off += rd32(f + 68u); c->v4_offw += rd32(f + 72u);
        c->v4_n++;
    }
    if (go) { for (int k = 0; k < 4; k++) c->d_kpass[k] += rd32(v + 36u) >> (8 * k) & 0xffu; c->d_kpass_n++; }
    int read = 0;
    for (uint32_t k = 0u; k < 4u; k++) {
        if (!(banks >> k & 1u)) continue;
        c->d_kin[k]++;
        const uint8_t *b = v + 64u + k * ML_BANK_STEP;
        int bad = 0, seq = 0;
        if (mlbh_bank(b, b + MLBH_BITS, pairs, bytes, &bad) != 0) continue;
        c->d_banks++; c->d_banks_s++;
        c->d_bad_s += (uint32_t)bad;
        c->d_kseen[k]++; c->d_kbad[k] += (uint32_t)bad;
        for (int p = 0; p < pairs; p++) c->d_pass_s += rd32(b + MLBH_BITS + 4u * (FPVOS_BURST_NUM_WORDS + FPVOS_BURST_H_FAILS + (uint32_t)p)) >> 12 & 15u;
        c->d_pass_n++;
        if (bad || mock_away(c)) continue;
        right++;
        c->v20_right_us = now_us(); gap_right(c, c->v20_right_us); mlc_who_sure(&c->who, c->v20_right_us);
        move_right(c, now_us());
        c->d_ok++; c->d_ok_s++; c->d_kok[k]++; c->d_kok_s[k]++;
        const int n = mlbh_video(bytes, pairs, video, &seq);
        if (n < 0) { c->d_recbad_s++; continue; }
        if (c->ctl) { int un; const uint8_t *u = mlbh_user(&un); if (un > 4) (void)mlc_messages(u, un, ctl_message, c); }
        mld_block(c, seq, video, n);
        read = 1;
    }
    if ((there || right) && c->rate.settle && c->mod_dsp == c->mod) {      /* what a change cost */
        c->mod_lost += 4u - right;
        if (c->rate.settle == 1) { printf("ml-rate: %6.2f s  %u banks lost at the change\n", mlk_secs(c), c->mod_lost); c->mod_lost = 0; }
    }
    if (there) sig_cycle(c, rd32(v + 28u), rd32(v + 32u));
    if (4 * c->mod == pairs && c->mod_dsp == c->mod) (void)link_cycle(c, (int)right, mock_away(c) ? mock_like(c) : there || right);
    if (c->rate_on && !c->mv.step && (there || right) && 4 * c->mod == pairs && c->mod_dsp == c->mod && c->vrx.since >= MLL_TO_04)
        mod_to(c, mlr_cycle(&c->rate, right, now_us()), c->rate.went_up ? "it holds: trying more" : "banks lost");
    if (c->cyc && go && rd32(slot + 0x9900u) == 0x4d4c3441u) {     /* v[0..11], then the antennas' words; v[0], a mark until here: the passes used by bank */
        uint32_t w[80]; memcpy(w, v, 48); memcpy(w + 12, slot + 0x9900u, 208); memset(w + 64, 0, 64); w[0] = 0u;
        for (uint32_t k = 0u; k < 4u; k++) for (int p = 0; p < pairs; p++) {
            const uint32_t f = banks >> k & 1u ? rd32(v + 64u + k * ML_BANK_STEP + MLBH_BITS + 4u * (FPVOS_BURST_NUM_WORDS + FPVOS_BURST_H_FAILS + (uint32_t)p)) : 0u;
            w[0] += (f >> 12 & 15u) << (8u * k);
            if (f & 0xfffu) w[64 + 2 * k + (p >> 4)] |= 1u << (2 * p & 31);
            if (f >> 16) w[64 + 2 * k + (p >> 4)] |= 2u << (2 * p & 31);
        }
        w[72] = (uint32_t)c->mod_dsp; w[73] = (uint32_t)c->mod; w[74] = (uint32_t)(now_us() / 100u);
        (void)fwrite(w, sizeof w, 1, c->cyc);
    }
    /* A burst was there and nothing of it could be read: its numbers, against those of the good ones */
    if (there && (banks & 1u)) {
        if (!read) {
            c->lost_n++; c->lost_run++;
            if (c->lost_shown < 60u) {
                c->lost_shown++;
                printf("ml-lost: %7.3f s  row 0 %.1f dB, quiet %.1f, scale %u, carrier %+.0f (measured %+.0f), weights %d,%d %d,%d, rows' first lag %u\n", mlk_secs(c),
                       10 * log10(rd32(v + 28u) + 1e-9), 10 * log10(rd32(v + 32u) + 1e-9), rd32(v + 36u) & 0xffu, (int32_t)rd32(v + 40u) * 22.4e6 / 4294967296.0, (int32_t)rd32(v + 60u) * 22.4e6 / 4294967296.0,
                       (int16_t)rd32(v + 52u), (int16_t)(rd32(v + 52u) >> 16), (int16_t)rd32(v + 56u), (int16_t)(rd32(v + 56u) >> 16), rd32(slot + 0x9804u + 8u));
            }
        } else {
            if (c->lost_run) c->lost_runs[c->lost_run > 5u ? 5 : c->lost_run]++;
            c->lost_run = 0;
        }
    }
}

static void mlv_heard(mlk_ctx *c, int heard, int sure) {
    if (mock_away(c)) { sure = 0; heard = soft(c) && mock_like(c); }
    c->v_heard_s += heard;
    int over = 0;
    if (move_turning(c)) { c->run_off = 0; return; }                   /* (move_cycle() decides) */
    if (c->mv.unsure && c->vrx.since != -2) {                           /* after a change nothing was read, on either channel */
        if (sure) c->mv.unsure = 0u;
        else if (now_us() - c->mv.unsure > 1000000u) { heard = 0; c->run_off = c->lose; over = 1; }
        else { c->run_off = 0; return; }
    }
    if (c->vrx.since != -2) {                  /* linked or linking: the rows say whether the VTX is still there */
        c->run_off = mlh_gone(c->run_off, heard, sure);
        const uint64_t on = c->xw ? c->x_on_us : c->v20_us, right = c->xw ? c->x_right_us : c->v20_right_us;
        const int known = c->ear_ok && c->ear.known && c->ear.told;                /* (then its words decide: a few banks lost just 2 s after an obstacle are no drop if it has said since that it hears us) */
        const int told = !over && (known ? mle_dropped(&c->ear, right, c->run_off, now_us()) : mlf_dropped(&c->fo, right, c->run_off, now_us()));
        if (told) printf("ml-follow: %6.2f s  the VTX went %.2f s after the last call that it can have heard: it has dropped the link\n", mlk_secs(c), (double)(right - (known ? c->ear.told_us : c->fo.from)) / 1e6);
        if (told || (over || move_new(c) ? c->run_off >= lose_after(c) : mlh_lost(c->run_off, c->lose, now_us() - (right > on ? right : on)))) {
            const int moved = move_new(c);
            mll_lost(&c->vrx); c->mv.unsure = 0u;
            printf("ml-link: %6.2f s  VTX not heard in its rows for %d cycles: back to waiting, and to link mode%s\n", mlk_secs(c), c->run_off, moved ? " (it has not heard us on the new channel: called at once)" : "");
            mlc_pair_lost(&c->pair, now_us()); mlc_gone(&c->watch);
            if (c->ear_late) c->ear_lead = c->ear_seen = c->ear_late = 0;       /* (the schedule was never moved) */
            mle_new(&c->ear); mlf_new(&c->fo); c->fo_ask = 0;             /* (until 0.8.5 the time without the link counted as something in the way, and the next 2 s as the time after it) */
            c->view_back = 1;
            c->run_off = 0;
            if (!moved) mlk_call(c, right);
        }
    }
}

/* ---- 40 MHz: the banks that are done, in their order */
/* The rate by ml_margin.h. A new stream or another channel (rate.settle): what is lost there says nothing about the rate; but far away nothing at all may be read at this one */
static void mar_cycle(mlk_ctx *c, uint32_t i) {
    ml_margin *m = &c->mar; const int right = c->x_cyc[i].right, was = c->rate.now;
    if (m->want != c->rate.want || m->now != was) { mlm_want(m, c->rate.want); m->now = was; }
    if (c->slow_first) {
        /* A link that broke comes back where the signal is weak or something is in the way: the slowest rate first, and up from there by the rule's own steps of a quarter of a second. (At the
         * full one 840 banks were lost in the flight of 2026-12-31, two seconds of picture, before it came down. It is linked at the full one all the same: the steps a VTX is known to follow) */
        c->slow_first = 0; c->rate.settle = 0u;
        if (was > 2) mlm_to(m, 2);
    } else if (c->rate.settle) {
        c->rate.settle--; mlm_clear(m);
        c->mar_none = right ? 0u : c->mar_none + 1u;
        if (c->mar_none < 24u || was == 2) return;
        c->rate.settle = 0u; mlm_to(m, 2);
    } else {
        const mlm_in in = { right, (c->x_cyc[i].passes + 12.f * (float)(4 - c->x_cyc[i].banks)) / 4, right ? c->x_cyc[i].best : 12, c->x_cyc[i].put_n ? (float)c->x_cyc[i].put / (float)c->x_cyc[i].put_n : -1, c->lev_noisy,
            c->x_cyc[i].p0 > c->x_cyc[i].quiet && c->x_cyc[i].quiet ? 10 * log10f((float)c->x_cyc[i].p0 / (float)c->x_cyc[i].quiet) : 0 };
        mlm_cycle(m, &in);
    }
    c->mar_none = 0u;
    if (m->now == was) return;
    c->rate.now = m->now; c->mod_lost = 0u;
    mod_to(c, m->now, m->now > was ? "enough to spare" : right ? "little to spare" : "nothing right");
}
static void cyc_trace(mlk_ctx *c, uint32_t i, int there) {
    struct { uint32_t cycle, ms; uint8_t mod, right, there, how, gain[4]; uint16_t passes, best, put, asked; int16_t s[4], q[4]; uint32_t p0, quiet; uint8_t seq[4], seqs; int8_t try_at; int16_t try_hz; int32_t turned; int16_t cfo, err; } t = { .p0 = c->x_cyc[i].p0, .quiet = c->x_cyc[i].quiet, .cycle = c->x_cyc[i].cycle, .ms = (uint32_t)(mlk_secs(c) * 1e3),
        .mod = (uint8_t)c->x_cyc[i].mod, .right = (uint8_t)c->x_cyc[i].right, .there = (uint8_t)there, .how = (uint8_t)(c->lev_noisy | c->lev_fade << 1 | c->plan_dsp << 2 | c->rule << 3 | (c->x_cyc[i].mod != c->mod || c->mod_dsp != c->mod) << 4),
        .passes = (uint16_t)((c->x_cyc[i].passes + 12.f * (float)(4 - c->x_cyc[i].banks)) * 64), .best = (uint16_t)(c->x_cyc[i].best * 256), .put = c->x_cyc[i].put_n ? (uint16_t)(16 * c->x_cyc[i].put / c->x_cyc[i].put_n) : 0xffffu, .asked = (uint16_t)(c->mod | (uint32_t)((int)lround(c->v4_place - c->v4_err / 16.0) + 2048) << 4) };
    if (c->x_cyc[i].put_n) { const int b = (c->x_cyc[i].blank / c->x_cyc[i].put_n + 72) / 144; t.how |= (uint8_t)((b > 7 ? 7 : b) << 5); }      /* blank sixteenths of the band */
    for (int k = 0; k < 4; k++) { t.gain[k] = (uint8_t)(c->x_cyc[i].gain >> (8 * k)); t.s[k] = (int16_t)(80 * log10(c->x_cyc[i].s[k] + 1.0)); t.q[k] = (int16_t)(80 * log10(c->x_cyc[i].q[k] + 1.0)); }
    /* (the blocks' numbers, which of the four were read; the call made last, in fours; our carrier turned by, what is left of the VTX's in Hz; its rows' place, sixteenths) */
    memcpy(t.seq, c->x_cyc[i].seq, 4); t.seqs = (uint8_t)(c->x_cyc[i].seqs | (c->tlm.consume_seq & 15u) << 4); t.try_at = (int8_t)(c->ear_try.at / 4); t.try_hz = c->ear_try.hz; t.turned = c->x_cyc[i].turned; t.err = (int16_t)c->v4_err;
    { const double f = c->x_cyc[i].cfo * rate_hz(c) / 4294967296.0; t.cfo = (int16_t)(f > 32000 ? 32000 : f < -32000 ? -32000 : f); }
    _Static_assert(sizeof t == 64, "a cycle's line");
    (void)fwrite(&t, sizeof t, 1, c->trace);
}
static void plan_step(mlk_ctx *c) {
    if (!c->plan_n || !c->view_on || (!c->x_ever && c->vrx.since >= MLL_TO_04)) return;
    const uint64_t now = now_us();
    if (!c->plan_t0 && c->plan[0].ant >= 0 && !c->x_ever) return;                       /* (the antennas one by one: once there is a picture) */
    if (!c->plan_t0) c->plan_t0 = now;
    for (; c->plan_i < c->plan_n && (double)(now - c->plan_t0) / 1e6 >= c->plan[c->plan_i].at; c->plan_i++) {
        const int st = c->plan[c->plan_i].steps, dsp = c->plan[c->plan_i].dsp, rule = c->plan[c->plan_i].rule;
        const int ant = c->plan[c->plan_i].ant;
        if (st != c->plan_steps || ant != c->plan_ant) { if (c->plan_steps < 0) c->plan_base = c->v_gain; c->plan_steps = st; c->plan_ant = ant; c->plan_due |= 1; }
        if (dsp != c->plan_dsp) { c->plan_dsp = dsp; c->plan_due |= 2; }
        if (rule != c->rule) { c->rule = rule; mlr_moved(&c->rate, MLR_SETTLE_HOP, now); c->mar.want = 0; }
        c->plan_rate = c->plan[c->plan_i].rate;
        if (c->plan_rate && c->plan_rate != c->rate.now) { mlr_to(&c->rate, c->plan_rate, now); mod_to(c, c->plan_rate, "the test's plan"); }
        if (ant >= 0 && st >= 0) { printf("ml-plan: %6.2f s  antenna %d at step %d, the others at %d / %d / %d / %d%s\n", mlk_secs(c), ant + 1, st, (int)(c->plan_base & 0x7fu), (int)(c->plan_base >> 8 & 0x7fu), (int)(c->plan_base >> 16 & 0x7fu), (int)(c->plan_base >> 24 & 0x7fu), c->plan_i + 1 == c->plan_n ? " (the last)" : ""); continue; }
        printf("ml-plan: %6.2f s  gain %s%d dB, the DSP %s, rule %s%s\n", mlk_secs(c), st < 0 ? "by itself " : "", st < 0 ? 0 : -2 * st, dsp ? "as before" : "corrected", c->plan_rate ? "off, rate held" : rule ? "by the margin" : "by losses", c->plan_i + 1 == c->plan_n ? " (the last)" : "");
    }
}
#define MLX_RATE_AFTER  8
#define MLX_DOUBT      12u                      /* cycles without a bank */
/* An order for another rate may not have been heard: which one comes? (ml_doubt.h) */
static void mod_look(mlk_ctx *c, uint32_t i, int there) {
    const mdt_in in = { c->mod, c->mod_dsp, c->x_cyc[i].mod, c->x_cyc[i].right, c->x_cyc[i].rmod, c->x_cyc[i].mixed, there, c->mod_mark ? -1 : (int32_t)(c->tlm.consume_seq - c->mod_seq) };
    const int to = mdt_cycle(&c->dt, &in);
    if (to != c->mod_dsp && c->looks++ < 40u) printf("ml-rate: %6.2f s  nothing to be read at %d bits a tone, asked for %d: a look at %d\n", mlk_secs(c), c->mod_dsp, c->mod, to);
    c->mod_dsp = to;
}
/* A cycle is over while a deaf VTX is being looked for: new blocks in it are the answer to a call made three cycles before (ml_hear.h) */
static void hear_cycle(mlk_ctx *c, uint32_t i) {
    if (!c->ear.hear || (c->ear.on != 1 && c->ear.on != 2) || !(c->x_cyc[i].seqs & 15u)) return;
    const int first = !c->hr.heard, news = c->x_cyc[i].news > 0; c->hear_n++;
    const int found = mhe_cycle(&c->hr, news);
    if (first && news) printf("ml-hear: %6.2f s  new blocks: it has heard one of %+d %+d %+d Hz, %u calls after the search began\n", mlk_secs(c), c->hr.hist[(c->hr.made - 3u) & 7u], c->hr.hist[(c->hr.made - 4u) & 7u], c->hr.hist[(c->hr.made - 5u) & 7u], c->ear.sent);
    if (!found) return;
    c->ear.found = (mle_try){ 0, (int16_t)(c->hr.best - c->ear.hz) }; c->ear.on = 4;
    printf("ml-hear: %6.2f s  IT HEARS US at %+d Hz: all calls go there (%d cycles after the search began, %d of them with new blocks)\n", mlk_secs(c), c->hr.best, c->hear_n, c->hr.heard);
}
/* the rate control's look at a cycle: the numbers say whether the VTX was there, and its banks are done (`late`: or will not come) */
static void mlx_cycle(mlk_ctx *c, uint32_t cycle, int late) {
    const uint32_t i = cycle & 15u;
    if (c->x_cyc[i].cycle != cycle || !c->x_cyc[i].used || c->x_cyc[i].over || !c->x_cyc[i].said || (c->x_cyc[i].banks < 4 && !late)) return;
    c->x_cyc[i].over = 1;
    const int there = mock_away(c) ? mock_like(c) : c->x_cyc[i].go >> 1 || c->x_cyc[i].right;
    if (c->trace) cyc_trace(c, i, there);
    hear_cycle(c, i);
    mod_look(c, i, there);
    if (c->x_cyc[i].mod != c->mod || c->mod_dsp != c->mod || c->x_cyc[i].mixed) return;                             /* (of before a change) */
    if (c->x_cyc[i].right) c->x_dead = c->x_like = 0u; else { c->x_dead++; c->x_like += there != 0; }
    if (there) sig_cycle(c, c->x_cyc[i].p0, c->x_cyc[i].quiet);
    if (link_cycle(c, c->x_cyc[i].right, there) || !there || (mlc_nobody(c->x_dead, c->x_like, c->lev_noisy) && !(c->rule && c->x_like == c->x_dead))) return;       /* (nobody there: the rate stays as well. The margin's rule goes on while all of them stand out: a signal suddenly too weak) */
    if (c->rate.settle) {
        c->mod_lost += 4u - (uint32_t)c->x_cyc[i].right;
        if (c->rate.settle == 1) { if (c->mod_lost) printf("ml-rate: %6.2f s  %u banks lost at the change\n", mlk_secs(c), c->mod_lost); c->mod_lost = 0; }
    }
    const int doubt = ear_unsure(c, now_us());
    if (doubt && !c->rule) return;
    if (doubt) { c->mar.calm = 0u; if (c->x_dead < MLX_DOUBT) return; }                          /* (a deaf one hears of no other rate, and if it hears again it has the wrong one. But if nothing can be read any more, less is asked for: mod_look() copes if that is not heard) */
    if (c->plan_rate) return;
    if (c->rate_on && !c->mv.step && c->vrx.since >= MLL_TO_04 && c->rule) mar_cycle(c, i);
    else if (c->rate_on && !c->mv.step && c->vrx.since >= MLL_TO_04) mod_to(c, mlr_cycle(&c->rate, (uint32_t)c->x_cyc[i].right, now_us()), c->rate.went_up ? "it holds: trying more" : "banks lost");
}
static uint32_t mlx_of(mlk_ctx *c, uint32_t cycle) {
    const uint32_t i = cycle & 15u;
    if (c->x_cyc[i].cycle != cycle || !c->x_cyc[i].used) { memset(&c->x_cyc[i], 0, sizeof c->x_cyc[i]); c->x_cyc[i].cycle = cycle; c->x_cyc[i].used = 1; c->x_cyc[i].mod = c->mod_dsp; }
    return i;
}
/* tests, also with a real VTX: banks that count as lost, on one channel or (0) on all, from a second on; or only for 0.4 s, again every so many seconds, on the channel
 * we are on when it begins */
static int spoiled(mlk_ctx *c) {
    const double t = mlk_secs(c) - c->x_spoil[2]; const int mhz = ml_channels[chan_at(c)].mhz, on = t >= 0 && (!c->x_spoil[3] || fmod(t, c->x_spoil[3]) < 0.4);
    if (on && !c->x_spoil_on) c->x_spoil_ch = c->x_spoil[3] ? mhz : 0;
    c->x_spoil_on = on;
    return on && (!c->x_spoil[0] || mhz == c->x_spoil[0]) && (!c->x_spoil_ch || mhz == c->x_spoil_ch) && rand() % 100 < c->x_spoil[1];
}
/* at most `most` of them at a time: a bank's video takes this thread up to half a millisecond, and the next beacon goes first (mlk_pull_one()) */
static void mlx_banks(mlk_ctx *c, int most) {
    for (const mlwh_bank *b; most > 0 && (b = mlwh_next(&c->xp)); mlwh_free(&c->xp), most--) {
        static uint8_t all[MLWH_VIDEO_MOST];
        if (b->narrow == c->xw) continue;                       /* of before the width changed: its last piece did not come, and the first new one closed it */
        const uint8_t *bytes = b->bytes;
        const int k = b->bank; int words = mlwh_count(b->narrow, b->mod), bad = b->bad;
        const uint32_t wait = (uint32_t)(b->done_us - b->last_us);
        c->x_wait_s += wait; if (wait > c->x_wait_most) c->x_wait_most = wait;
        c->x_gone_s += (b->narrow ? 6u : 12u) - (uint32_t)__builtin_popcount(b->have);
        c->d_kin[k]++; c->d_kseen[k]++; c->d_banks++; c->d_banks_s++;
        c->d_bad_s += (uint32_t)b->bad; c->d_kbad[k] += (uint32_t)b->bad;
        c->x_used_s += (uint32_t)b->used; c->x_tried_s += (uint32_t)b->tried;
        if (c->x_save && c->x_saved < c->x_save_n) {
            const uint32_t h[6] = { 0x424b574du, b->cycle, (uint32_t)k, b->have, (uint32_t)b->bad, (uint32_t)b->used };
            if (fwrite(h, sizeof h, 1, c->x_save) == 1 && fwrite(b->bytes, MLWH_BYTES, 1, c->x_save) == 1) c->x_saved++;
        }
        if (c->x_play) { bytes = c->x_play + (size_t)c->x_play_at * MLWH_BYTES; if (c->mk_n && c->mk_heard && !c->mk_new) { if (!c->mk_old) c->mk_old = 1; c->x_play_at = c->x_play_at / 4 * 4 + (c->x_play_at + 1) % 4; } else c->x_play_at = (c->x_play_at + 1) % c->x_play_n, c->mk_old = 0; words = MLWH_WORDS; bad = c->mk_n && c->mk_mod && b->mod != c->mk_mod ? MLWH_WRONG + 1 : 0; }       /* (it cannot be read at another rate than its own) */
        if (c->x_spoil[1] && spoiled(c)) bad = MLWH_WRONG + 1;
        if (c->x_from && (int32_t)(b->cycle - (uint32_t)c->x_from) <= 0) continue;               /* (of before the loss) */
        if (mock_away(c)) bad = 1;
        const uint32_t i = mlx_of(c, b->cycle);
        { const float p = bad || !b->tried ? 12 : (float)b->used / (float)b->tried;
          c->x_cyc[i].best = !c->x_cyc[i].banks || p < c->x_cyc[i].best ? p : c->x_cyc[i].best; c->x_cyc[i].passes += p; if (!bad) { c->x_cyc[i].put += b->put; c->x_cyc[i].put_n += b->put_n; c->x_cyc[i].blank += b->blank; } }
        c->x_cyc[i].mixed |= c->x_cyc[i].banks && c->x_cyc[i].mod != b->mod; if (!bad) c->x_cyc[i].rmod = b->mod;       /* (the first bank after a change can be of the rate before) */
        c->x_cyc[i].banks++; c->x_cyc[i].right += !bad; c->x_cyc[i].mod = b->mod;
        c->x_put_s += (uint32_t)b->put; c->x_putn_s += (uint32_t)b->put_n; c->x_blank_s += (uint32_t)b->blank;
        mlx_cycle(c, b->cycle, 0);
        c->x_less_s += (uint32_t)b->less; c->x_hit_s += b->less > 0;
        if (bad && !gap_on(c) && c->when_n < (int)sizeof c->when - 32) c->when_n += snprintf(c->when + c->when_n, sizeof c->when - (size_t)c->when_n, " %.1f/%d/%d", (double)(b->last_us - c->t0_us) / 1e3, k, bad);
        if (bad) {                                               /* a few words wrong: the video in the others is good */
            const uint8_t *video; int seq = 0, n = 0; uint16_t run[MLWH_RUNS][2];
            const int runs = b->bad && b->bad <= MLWH_WRONG && !mock_away(c) && !c->x_play ? mlwh_video_part(b->bytes, words, b->wrong, all, &video, &n, &seq, run) : 0;
            if (runs > 0) { mld_part(c, seq, video, n, (const uint16_t (*)[2])run, runs); c->x_part_s++; c->x_part++; }
            continue;
        }
        { const uint64_t now = now_us(); if (c->xw) mle_right(&c->ear, c->x_right_us && now - c->x_right_us > 250000u, now); else c->v20_right_us = now; c->x_right_us = now; }
        mlc_who_sure(&c->who, c->x_right_us); gap_right(c, c->x_right_us);
        move_right(c, b->last_us);
        c->d_ok++; c->d_ok_s++; c->d_kok[k]++; c->d_kok_s[k]++;
        const uint8_t *video; int seq = 0, users = 0;
        const int n = mlwh_video(bytes, words, all, &video, &seq, &users);
        if (n < 0) { c->d_recbad_s++; continue; }
        if (c->ctl && users > 4) (void)mlc_messages(all, users, ctl_message, c);
        c->x_cyc[i].seq[k & 3] = (uint8_t)seq; c->x_cyc[i].seqs |= (uint8_t)(1 << (k & 3));
        { const int new = mle_number(&c->ear, seq); c->still_n++; c->still_old += !new; c->x_cyc[i].news += (uint8_t)new; }
        mld_block(c, seq, video, n);
    }
}
/* Where the rows are looked for if nothing can be read, against the place worked out (MLX_ROW0_US). From each the radio core's own tracking finds them up to
 * ~250 samples to either side within 60 cycles */
static const int16_t MLX_SEEK[] = { 0, 300, -300, 600, -600 };
#define MLX_SEEK_CYCLES 100
/* Row 0 comes earlier at 40 MHz: the burst's preamble has as many samples (4,116) and so takes half the time. Against our own call, same recorder: 1,360.8 us
 * at 40 MHz, 1,459.0 at 20 (two recordings, 2026-12-28; found after a live run in which nothing could be read, 2026-12-29) */
#define MLX_ROW0_US     (-98.1)
/* In a burst's first slot the radio core's count names the beacon after the one that began this cycle */
/* Is the VTX where our calls would have it? (ml_follow.h) */
static void follow(mlk_ctx *c, int ok, int there) {
    const double place = c->v4_place + MLX_SEEK[c->x_seek] + c->drifted;
    if (c->ear.on) {                            /* (deaf: its rows are followed another way, and the usual one begins anew) */
        const int by = c->fo_known && !c->fo_ask && !c->fo_off && mlk_linked(c) && !c->mv.step ? mlf_seeking(&c->seek, ok || (there && !gap_on(c)), place, c->v4_err / 16.0) : 0;
        if (by) { c->fo_ask = by; printf("ml-follow: %6.2f s  deaf, its rows are %+d samples from their place: we go along\n", mlk_secs(c), by); }
        return;
    }
    if (c->fo_off || !mlk_linked(c) || c->mv.step == 4) { if (c->vrx.since == -2) { mlf_new(&c->fo); c->fo_known = 0; } return; }
    const int was = c->fo.back, by = mlf_cycle(&c->fo, ok, !c->mv.there || now_us() - c->mv.there > 500000u, place, c->v4_err / 16.0, now_us());
    if (c->fo.n >= MLF_FIND && !c->fo.back) { c->fo_home = c->fo.home; c->fo_known = 1; }
    if (!was && c->fo.back) {
        printf("ml-follow: %6.2f s  back after %.2f s without a bank; the VTX keeps to %+.0f samples\n", mlk_secs(c), (double)(now_us() - c->fo.from) / 1e6, c->fo.home);
        mlc_arrived(&c->watch);                                         /* (what was lost in between is not the channel's) */
    }
    if (was && !c->fo.back) printf("ml-follow: %6.2f s  %.2f s after the last call before it the VTX %s (moved %d times, by %+d samples in all)\n", mlk_secs(c), (double)(now_us() - c->fo.from) / 1e6,  c->fo.heard ? "came along with our calls: it hears us" : c->ear.known && c->ear.told_us > c->fo.from + 250000u ? "is there and hears us" : "is still there", c->fo.moves, c->fo.moved);
    if (by) { c->fo_ask = by; printf("ml-follow: %6.2f s  the VTX is %+d samples from its place: our calls go there\n", mlk_secs(c), by); }
}
static void mlx_slot(mlk_ctx *c, const uint8_t *slot) {
    const uint32_t q = rd32(slot + 24u) & 15u;
    if (c->x_raw && c->x_raw_n < 26 && rd32(slot + 32u) >= 200u && (c->x_raw_n || q == 0u) && fwrite(slot, 0x1000u + 4u * MLWH_PAIR_BYTES, 1, c->x_raw) == 1) c->x_raw_n++;
    if (q < (c->xw ? MLWH_SLOTS : MLWH_SLOTS20)) {
        /* the VTX changes 7 cycles after the first beacon that asks: this slot's burst is the first of the new rate */
        if (q == 0u && c->mod_dsp != c->mod && !c->mod_mark && !c->dt.doubt && !c->dt.back && (int32_t)(c->tlm.consume_seq - c->mod_seq) >= MLX_RATE_AFTER) {
            c->mod_dsp = c->mod;
            printf("ml-rate: %6.2f s  decoding %s at %d MHz from here (asked for by beacon %u, now %u)\n", mlk_secs(c), c->mod == 2 ? "QPSK" : c->mod == 4 ? "16-QAM" : "64-QAM", c->xw ? 40 : 20, c->mod_seq, c->tlm.consume_seq);
        }
        c->xp.mod = c->mod_dsp; c->xp.narrow = !c->xw; c->xp.part = (int)(rd32(slot + 36u) >> 8 & 1u);
        mlwh_slot(&c->xp, rd32(slot + 32u), (int)q, rd32(slot + 36u), slot + 0x1000u, now_us());
        if (c->xp.in - c->xp.out >= MLWH_QUEUE - 2) mlx_banks(c, 2);
        return;
    }
    if (q != 15u) return;                       /* (14: only the header, for what goes out next; without the VTX four a cycle) */
    uint32_t v[148];
    memcpy(v, slot + 64u, sizeof v);
    mlwh_close(&c->xp);
    const uint32_t cycle = rd32(slot + 32u), at = mlx_of(c, cycle);
    c->x_cycle = (int)cycle;
    const int there = !c->mock && gap_on(c) ? mock_like(c) : (int)(v[1] >> 1 & 1u);            /* (--view-away with a real VTX: its rows do not stand out either, but for noise) */
    c->x_cyc[at].said = 1; c->x_cyc[at].go = (int)v[1];
    memcpy(c->x_cyc[at].s, v + 36, 16); memcpy(c->x_cyc[at].q, v + 40, 16); c->x_cyc[at].gain = v[20]; c->x_cyc[at].p0 = v[10]; c->x_cyc[at].quiet = v[11]; c->x_cyc[at].turned = (int32_t)v[12]; c->x_cyc[at].cfo = (int32_t)v[13];
    if (v[11] && v[10] > v[11]) { const float d = 10 * log10f((float)v[10] / (float)v[11]); c->rx_db = c->rx_db > 0 ? c->rx_db + .1f * (d - c->rx_db) : d; }
    if (v[11] && v[10] > v[11]) { c->snr_s += log10((double)v[10] / v[11] - 1); c->snr_n++; }
    if (c->joint && there && rd32(slot + 64u + 640u) == 0x4d4c4a4fu) {
        uint32_t w[42] = { cycle, (uint32_t)(mlk_secs(c) * 1e3), v[20], v[15], v[44], v[45], v[46], v[47] };
        memcpy(w + 8, slot + 64u + 640u, 136);
        (void)fwrite(w, sizeof w, 1, c->joint);
    }
    plan_step(c);
    mlx_cycle(c, cycle, 0);
    mlx_cycle(c, cycle - 2u, 1);
    if (!c->view_on && c->xw) { c->x_from = 0; c->x_on_us = now_us(); c->w_change = 0; c->pics.depth = MLP_DEPTH40; }
    else if (!c->view_on) { c->x_from = 0; c->v20_us = now_us(); c->pics.depth = MLP_DEPTH; if (c->w.step == MLW_AT20) c->w_change = 0; }
    if (!c->view_on) printf("ml-link: %6.2f s  Moonlight mode at %d MHz on: ring %u samples, lag %u, %u antennas; row 0 %.2f us after our beacon\n",
                            mlk_secs(c), c->xw ? 40 : 20, v[19], v[18], v[14], (c->xw ? c->x_row0_q8 : c->view_q8) / 256.0 / AR8030_S2_TICKS_PER_US);
    c->view_on = c->x_on = 1;
    if (c->v_cycles && v[0] != c->v_last + 1u) c->v_gaps += v[0] - c->v_last - 1u;
    if (c->fo_us && now_us() - c->fo_us < 500000u && v[0] == c->v_last + 1u) {      /* the radio's own schedule: did our calls move? */
        int32_t d = (int32_t)((v[29] + 2u * FPVOS_SCHED_WRAP - c->x_tx - (v[31] >> 8)) % FPVOS_SCHED_WRAP);
        if (d > (int32_t)(FPVOS_SCHED_WRAP / 2u)) d -= (int32_t)FPVOS_SCHED_WRAP;
        if (d > 13 || d < -13) printf("ml-follow: %6.2f s  the radio's schedule: our calls %+.1f samples from where they were\n", mlk_secs(c), d * 35 / 96.0);
    }
    c->x_tx = v[29];
    c->v_last = v[0]; c->v_cycles++; c->v_cycles_s++; c->v_dsp = 1;
    c->v_late_s += v[4] - c->v_late; c->v_late = v[4];
    c->v_skipped = v[21]; c->v_resnaps = v[22]; c->v_fires = v[24]; c->v_misses = v[25]; c->v_mlate = v[26]; c->v_gain = v[20];
    c->d_go_s += (uint32_t)there; c->d_held_s += v[1] == 1u; c->d_rows_s += v[2]; c->x_pairs_s += v[3]; c->x_lost = v[5];
    if (v[6] > c->x_worst) c->x_worst = v[6];
    if (v[7] > c->x_rtook) c->x_rtook = v[7];
    c->x_took_s += v[8] / 123u; c->x_jobs_s += v[9];
    if (there) { c->d_p0_s += v[10]; c->d_turned = (int32_t)v[12]; c->d_cfo = (int32_t)v[13]; }
    c->v4_ants = (int)v[14]; c->v4_ant = (int)v[15]; c->v4_place = (int32_t)v[16]; c->v4_err = (int32_t)v[17]; c->v4_off += v[28];
    for (int i = 0; i < 4; i++) { c->v4_s[i] += v[36 + i]; c->v4_q_s[i] += v[40 + i]; c->v4_w[i] = v[44 + i]; }
    c->v4_n++;
    for (int k = 0; k < 100; k++) c->x_lag[k] += v[48 + k];
    c->d_lag_n++;
    const int ok = c->d_ok != c->x_ok;          /* (of this burst or the one before: the last banks are still being corrected) */
    c->x_ok = c->d_ok;
    c->x_none = !there || ok ? 0 : c->x_none + 1;
    c->x_edge[0] = v[34]; c->x_edge[1] = v[35];
    if (ok && !c->x_read) {
        c->x_read = c->x_ever = 1;
        printf("ml-link: %6.2f s  the first %d MHz burst is read: windows moved by %+d samples, place %+d, carrier %+.0f Hz off, guard's edges %u / %u\n", mlk_secs(c), c->xw ? 40 : 20, MLX_SEEK[c->x_seek], (int32_t)v[16],
               (double)(int32_t)v[13] * rate_hz(c) / 4294967296.0, v[34], v[35]);
    }
    if (c->v4_ants == 4) air_level(c, v + 36, v + 40, c->plan_steps >= 0 && c->plan_ant < 0 ? c->plan_base : v[20], c->trail_n ? c->trail[(c->trail_n - 1u) % 32u] : 0);
    if (c->xw) follow(c, ok, there);
    mlv_heard(c, there || ok, ok);
    move_cycle(c, there);
}
static void mlx_print(mlk_ctx *c) {
    const double n = c->v_cycles_s ? c->v_cycles_s : 1, bn = c->d_banks_s ? c->d_banks_s : 1, ln = c->d_lag_n ? c->d_lag_n : 1, k = 1e6 / rate_hz(c);
    const int at[6] = { 2, 9, c->xw ? 25 : 19, c->xw ? 49 : 29, c->xw ? 73 : 39, c->xw ? 97 : 49 };
    uint32_t dec = 0, shown = 0, skip = 0, err = 0;
    if (c->vout) fpvos_video_stats(c->vout, &dec, &shown, &skip, &err);
    uint64_t cpu = 0; for (int i = 0; i < c->xp.n; i++) cpu += c->xp.cpu_us[i];
    printf("ml-wide: %3.0f s  cycles %u (gaps %u, left out %u), with the VTX %u | rows %u, late %u, up to %.0f us behind; a job %.1f us on average, up to %.1f; carrier %+.0f Hz (last %+.0f) | pairs %u, slots without room %u in all\n",
           mlk_secs(c), c->v_cycles_s, c->v_gaps, c->v_skipped, c->d_go_s, c->d_rows_s, c->v_late_s, c->x_worst * k, c->x_jobs_s ? c->x_took_s / (double)c->x_jobs_s : 0.0, c->x_rtook / AR8030_S2_TICKS_PER_US,
           c->d_turned * rate_hz(c) / 4294967296.0, c->d_cfo * rate_hz(c) / 4294967296.0, c->x_pairs_s, c->x_lost);
    if (c->airs_n) printf("ml-vtx: %3.0f s  how it hears us (second:dB/byte 21; S its report:dB/errors):%s\n", mlk_secs(c), c->airs);
    c->airs_n = 0; c->airs[0] = 0;
    if (c->v4_n) {
        printf("ml-margin: %3.0f s  row 0 over the quiet row %.1f dB; bits put right a word %.1f, blank %.1f %%; rule %s, passes followed %.2f, wait for a step up %u / %u cycles\n", mlk_secs(c), c->snr_n ? 10 * c->snr_s / c->snr_n : -99.0,
               c->x_putn_s ? c->x_put_s / (double)c->x_putn_s : -1.0, c->x_putn_s ? c->x_blank_s / 23.04 / (double)c->x_putn_s : -1.0, c->rule ? "by the margin" : "by losses", (double)c->mar.p, c->mar.wait[1], c->mar.wait[0]);
        c->snr_s = 0; c->snr_n = 0u;
    }
    if (c->when_n) printf("ml-when: %3.0f s %s\n", mlk_secs(c), c->when);
    c->when_n = 0; c->when[0] = 0;
    printf("ml-wide: %3.0f s  %s, banks %u (%u found no room in all): right %u (%u %u %u %u), words wrong %u, records wrong %u, pairs missing %u, %.2f passes a word; done %.2f ms after its last slot, up to %.2f; %.2f ms of the cores a cycle, "
           "the link's own thread %.2f, up to %.2f | video %.1f Mbit/s, %u pictures (%u key; %u dropped), %u gaps in the numbers in all\n", mlk_secs(c), c->mod_dsp == 2 ? "QPSK" : c->mod_dsp == 4 ? "16-QAM" : "64-QAM", c->d_banks_s, c->xp.dropped, c->d_ok_s, c->d_kok_s[0], c->d_kok_s[1], c->d_kok_s[2], c->d_kok_s[3],
           c->d_bad_s, c->d_recbad_s, c->x_gone_s, c->x_tried_s ? c->x_used_s / (double)c->x_tried_s : 0.0, c->x_wait_s / bn / 1e3, c->x_wait_most / 1e3, (cpu - c->x_cpu) / n / 1e3, c->work_s / n / 1e3, c->work_most / 1e3,
           c->d_video_s * 8 / 1e6, c->d_pics_s, c->d_keys_s, c->q_dropped_s, c->d_gaps);
    printf("ml-wide: %3.0f s  behind when taken (us), rows %d, %d, %d, %d, %d, %d: %.0f %.0f %.0f %.0f %.0f %.0f | beacons fired %u, missed %u, late %u; one made in %.2f ms, up to %.2f; longest pause %.2f (radio took none %.2f, slept %.2f, a slot %.2f, a bank %.2f) | panel decoded %u shown %u\n", mlk_secs(c),
           at[0], at[1], at[2], at[3], at[4], at[5], c->x_lag[at[0]] / ln * k, c->x_lag[at[1]] / ln * k, c->x_lag[at[2]] / ln * k, c->x_lag[at[3]] / ln * k, c->x_lag[at[4]] / ln * k, c->x_lag[at[5]] / ln * k, c->v_fires, c->v_misses, c->v_mlate,
           c->make_n ? c->make_s / 1e3 / c->make_n : 0.0, c->make_most / 1e3, c->pull_most / 1e3, s2_stream_longest.full / 1e3, s2_stream_longest.sleep / 1e3, s2_stream_longest.slot / 1e3, c->bank_most / 1e3, dec, shown);
    printf("ml-air: %3.0f s  read on without row 0 standing out %u | pieces of rows that count less %u, in %u banks of %u | damaged banks used in part %u\n", mlk_secs(c), c->d_held_s, c->x_less_s, c->x_hit_s, c->d_banks_s, c->x_part_s);
    c->x_less_s = c->x_hit_s = c->x_part_s = 0u;
    memset(&s2_stream_longest, 0, sizeof s2_stream_longest); c->bank_most = 0;
    if (c->v4_n) {
        printf("ml-wide: %3.0f s  %d antennas: rows", mlk_secs(c), c->v4_ants);
        for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.1f", i ? " /" : "", 10 * log10(c->v4_s[i] / c->v4_n + 1e-9));
        printf(" dB, quiet");
        for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.1f", i ? " /" : "", 10 * log10(c->v4_q_s[i] / c->v4_n + 1e-9));
        printf(", gain");
        for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %+d", i ? " /" : "", 45 - 2 * (int)(c->v_gain >> (8 * i) & 0xffu));
        printf(" dB, weights");
        for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.2f", i ? " /" : "", hypot((int16_t)(c->v4_w[i] & 0xffffu), (int16_t)(c->v4_w[i] >> 16)) / 32768.0);
        printf(" | rows' place %+d (off %+.1f samples, by antenna %d)\n", c->v4_place, c->v4_err / 16.0, c->v4_ant);
    }
    c->x_cpu = cpu;
    c->x_wait_s = 0; c->x_wait_most = c->x_gone_s = c->x_worst = c->x_rtook = c->x_took_s = c->x_jobs_s = c->x_pairs_s = c->x_used_s = c->x_tried_s = c->x_put_s = c->x_putn_s = c->x_blank_s = 0u;
    c->work_s = c->make_s = 0; c->work_n = c->work_most = c->make_n = c->make_most = c->pull_most = 0;
    for (int i = 0; i < 100; i++) c->x_lag[i] = 0;
}

/* --view: a cycle's numbers from the bridge (ml_fill() in ap_fpvos.c) */
static void mlv_slot(mlk_ctx *c, const uint8_t *slot) {
    uint32_t w[ML_VIEW_WORDS];
    for (int i = 0; i < ML_VIEW_WORDS; i++) w[i] = rd32(slot + 64u + 4u * (uint32_t)i);
    if (!c->view_on) { c->v20_us = now_us(); c->pics.depth = MLP_DEPTH; if (c->w.step == MLW_AT20) c->w_change = 0; }
    if (!c->view_on) printf("ml-link: %6.2f s  Moonlight mode on: %s measures the rows; ring %u samples, place %u, lag %u; row 0 %.2f us after our beacon\n",
                            mlk_secs(c), rd32(slot + 24u) & 1u ? "the DSP" : "the bridge", w[14], w[7], w[8], w[12] / 256.0 / AR8030_S2_TICKS_PER_US);
    c->view_on = 1;
    if (c->v_cycles && w[4] != c->v_last + 1u) c->v_gaps += w[4] - c->v_last - 1u;
    c->v_last = w[4];
    c->v_cycles++; c->v_cycles_s++;
    c->v_dsp = rd32(slot + 24u) & 1u;
    c->v_late_s += w[5] - c->v_late; c->v_late = w[5];
    c->v_skipped = w[15]; c->v_resnaps = w[17]; c->v_hung = w[11];
    if (w[9] > c->v_worst_s) c->v_worst_s = w[9];
    if (w[10] > c->v_took_s) c->v_took_s = w[10];
    c->v_mean_s += w[28];
    const int32_t d = (int32_t)w[16];
    if (c->v_cycles == 1 || d < c->v_dmin) c->v_dmin = d;
    if (c->v_cycles == 1 || d > c->v_dmax) c->v_dmax = d;
    c->v_fires = w[18]; c->v_misses = w[19]; c->v_mlate = w[20];
    double pw[2] = { 0, 0 };
    int n = 0;
    for (int r = 0; r < ML_VIEW_ROWS; r++) {
        if (w[ML_VIEW_HEAD + r] == 0xffffffffu) continue;
        pw[0] += w[ML_VIEW_HEAD + r]; pw[1] += w[ML_VIEW_HEAD + ML_VIEW_ROWS + r]; n++;
    }
    if (n) { pw[0] /= n; pw[1] /= n; }
    c->v_pw_s[0] += pw[0]; c->v_pw_s[1] += pw[1];
    const double both = pw[0] + pw[1], quiet = w[24] == 0xffffffffu || w[26] == 0xffffffffu ? -1.0 : (w[24] + w[25] + w[26] + w[27]) / 2.0;
    c->v_quiet_s += quiet > 0 ? quiet / 2.0 : 0.0;
    int over = 0;
    for (int r = 0; quiet >= 0 && r < ML_VIEW_ROWS; r++)
        over += w[ML_VIEW_HEAD + r] != 0xffffffffu && (double)w[ML_VIEW_HEAD + r] + w[ML_VIEW_HEAD + ML_VIEW_ROWS + r] > 4.0 * quiet;
    /* A bank read right is the VTX for certain. The rows alone are not enough to say it has gone: `quiet` has the receivers' own offset in it (48 dB here), and with
     * an antenna at 52 dB "not heard" came while 374 of 560 banks a second were right; the link was cut for it (live 2026-12-28) */
    const uint32_t ok_before = c->d_ok;
    if (c->view_dec && (w[30] & 1u)) mld_slot(c, slot);
    const int heard = over >= 40 || c->d_ok != ok_before;
    (void)both;
    move_cycle(c, heard);
    mlv_heard(c, heard, heard);                 /* (40 of 50 rows over four times the quiet ones: noise does not do that) */
    if (c->v_keep && c->v_kept < ML_VIEW_KEEP) memcpy(c->v_keep + (size_t)c->v_kept++ * ML_VIEW_WORDS, w, sizeof w);
    c->v_gain = w[31];
    if (c->cap && (w[30] & 2u) && (w[30] >> 4 & 4u)) { static int n; if (n++ < 12) printf("ml-capture: debug left %u, done %u, banks %x, d %d, ring %u\n", w[30] >> 8 & 0xffu, w[30] >> 16 & 0xffu, w[30] >> 4 & 0xfu, (int)rd32(slot + 0x0fa4u), rd32(slot + 0x0fa8u)); }
    if (c->pts && rd32(slot + 0x0f80u) == 0x4d4c444du && rd32(slot + 0x0f88u) == MLK_PTS_LEN) {   /* 64 B of the dump's, 64 of the decoding's, 256 of the antennas', the points */
        if (fwrite(slot + 0x0f80u, 64, 1, c->pts) == 1 && fwrite(slot + ML_DEC_AT, 64, 1, c->pts) == 1 && fwrite(slot + 0x9900u, 256, 1, c->pts) == 1 && fwrite(slot + 0x1040u, MLK_PTS_LEN, 1, c->pts) == 1) c->pts_got++;
    }
    if (c->dm && rd32(slot + 0x0f80u) == 0x4d4c444du) {   /* a DSP memory dump: numbers, then the bytes */
        const uint32_t len = rd32(slot + 0x0f88u);
        if (len <= 0xd000u && fwrite(slot + 0x0f80u, 64, 1, c->dm) == 1 && fwrite(slot + 0x1040u, len, 1, c->dm) == 1) c->dm_got++;
        printf("ml-dmem: %6.2f s  DSP memory %#x, %u bytes\n", mlk_secs(c), rd32(slot + 0x0f84u), len);
    }
    if (c->rb && rd32(slot + 0x0f80u) == 0x4d4c5250u) {   /* a pair readback: numbers, antenna 0's two windows, the pair's output, tables, shift */
        if (fwrite(slot + 0x0f80u, 64, 1, c->rb) == 1 && fwrite(slot + 0x1040u, 2 * 8192 + 5 * 0x1b00 + 640 + 128, 1, c->rb) == 1) c->rb_got++;
        printf("ml-readback: %6.2f s  pair of rows %u/%u\n", mlk_secs(c), rd32(slot + 0x0f84u), rd32(slot + 0x0f84u) + 1u);
    }
    if (c->rb && rd32(slot + 0x0f80u) == 0x4d4c5242u) {   /* a readback: numbers, then raw rows, DSP rows, tables, shift */
        if (fwrite(slot + 0x0f80u, 64, 1, c->rb) == 1 && fwrite(slot + 0x1040u, 2 * 18560 + 2 * 7040 + 640 + 128, 1, c->rb) == 1) c->rb_got++;
        printf("ml-readback: %6.2f s  rows %u and %u\n", mlk_secs(c), rd32(slot + 0x0f84u), rd32(slot + 0x0f84u) + 1u);
    }
    if (c->cap && rd32(slot + 0x0f80u) == 0x4d4c424bu) {   /* a whole bank: its numbers, the decode's words, 28,000 8-bit samples */
        if (fwrite(slot + 0x0f80u, 64, 1, c->cap) == 1 && fwrite(slot + 0x1000u, 64, 1, c->cap) == 1 && fwrite(slot + 0x1040u, 55424 + 896, 1, c->cap) == 1) c->cap_got++;
        printf("ml-capture: %6.2f s  bank %u, antenna %u: the DSP failed %u of its 48 words\n", mlk_secs(c), rd32(slot + 0x0f88u), rd32(slot + 0x0f8cu), rd32(slot + 0x0f94u));
    }
    if (c->raw && c->raw_long && rd32(slot + ML_RAW_LONG_HEAD) == ML_RAW_MARK) {
        const int copied = rd32(slot + ML_RAW_LONG_HEAD + 24u) == 1u;
        c->raw_late += !copied;
        static uint8_t zero[ML_RAW_LONG_BYTES];
        if (fwrite(slot + ML_RAW_LONG_HEAD, 64, 1, c->raw) == 1 && fwrite(copied ? slot + ML_RAW_LONG_AT : zero, ML_RAW_LONG_BYTES, 1, c->raw) == 1) c->raw_n++;
    }
    if (c->raw && !c->raw_long && rd32(slot + ML_RAW_HEAD_AT) == ML_RAW_MARK) {
        const int copied = rd32(slot + ML_RAW_HEAD_AT + 24u) == 1u;
        c->raw_late += !copied;
        if (fwrite(slot + ML_RAW_HEAD_AT, 64, 1, c->raw) == 1 && fwrite(slot + ML_RAW_AT, copied ? ML_RAW_BYTES : 0u, 1, c->raw) <= 1) c->raw_n++;
        if (!copied) { static uint8_t zero[ML_RAW_BYTES]; fwrite(zero, ML_RAW_BYTES, 1, c->raw); }
    }
}

static void mlv_status(mlk_ctx *c) {
    const double n = c->v_cycles_s ? c->v_cycles_s : 1;
    uint32_t dec = 0, shown = 0, skip = 0, err = 0;
    if (pthread_mutex_trylock(&c->vo_mu) != 0) return;      /* the decoder is being opened anew */
    const uint32_t okb = c->d_ok_s;             /* (before it is set to 0 below: until 2026-12-28 it was taken after, and the distance was never shown) */
    if (c->x_on) mlx_print(c);
    if (!c->x_on && c->vout) fpvos_video_stats(c->vout, &dec, &shown, &skip, &err);
    if (!c->x_on) printf("ml-view: %3.0f s  cycles %u (gaps %u, skipped %u) | rows late %u, worst %.2f ms behind | DSP %s, job %.1f us, up to %.1f, hung %u | "
           "grid %+d..%+d ticks, resnaps %u | rows %.1f / %.1f dB, quiet %.1f, heard %.0f%% | beacons fired %u, missed %u, late %u | panel decoded %u shown %u\n",
           mlk_secs(c), c->v_cycles_s, c->v_gaps, c->v_skipped, c->v_late_s, c->v_worst_s / 22400.0, c->v_dsp ? "on" : "off",
           c->v_mean_s / n / AR8030_S2_TICKS_PER_US, c->v_took_s / AR8030_S2_TICKS_PER_US, c->v_hung, c->v_dmin, c->v_dmax, c->v_resnaps,
           10 * log10(c->v_pw_s[0] / n + 1e-9), 10 * log10(c->v_pw_s[1] / n + 1e-9), 10 * log10(c->v_quiet_s / n + 1e-9), 100.0 * c->v_heard_s / n,
           c->v_fires, c->v_misses, c->v_mlate, dec, shown);
    if (c->view_dec && !c->x_on) {
        printf("ml-decode: %3.0f s  gain %+d/%+d dB, carrier %+.0f Hz (last %+.0f) | cycles with the VTX %u (row 0 %.1f dB), rows done %u | banks %u: corrected %u, words failing %u, records wrong %u | "
               "video %u B, %u pictures (%u key; %u dropped, %u slow at the panel), %u gaps in the bank numbers in all | row job up to %.0f us, bank part up to %.0f us\n",
               mlk_secs(c), 45 - 2 * (int)(c->v_gain & 0xffu), 45 - 2 * (int)(c->v_gain >> 8 & 0xffu), c->d_turned * 22.4e6 / 4294967296.0, c->d_cfo * 22.4e6 / 4294967296.0, c->d_go_s, 10 * log10(c->d_p0_s / (c->d_go_s ? c->d_go_s : 1) + 1e-9), c->d_rows_s, c->d_banks_s, c->d_ok_s, c->d_bad_s,
               c->d_recbad_s, c->d_video_s, c->d_pics_s, c->d_keys_s, c->q_dropped_s, c->q_slow, c->d_gaps, c->d_rtook_s / AR8030_S2_TICKS_PER_US, c->d_btook_s / AR8030_S2_TICKS_PER_US);
        const double pn = c->d_kpass_n ? c->d_kpass_n : 1;
        printf("ml-cpu: %3.0f s  a cycle's banks %.2f ms, up to %.2f; a beacon made in %.2f ms, up to %.2f\n", mlk_secs(c), c->work_n ? c->work_s / 1e3 / c->work_n : 0.0, c->work_most / 1e3,
               c->make_n ? c->make_s / 1e3 / c->make_n : 0.0, c->make_most / 1e3);
        c->work_s = c->make_s = 0; c->work_n = c->work_most = c->make_n = c->make_most = c->pull_most = 0;
        printf("ml-decode: %3.0f s  corrected by bank of the cycle: %u %u %u %u; %s, passes used %.1f a bank, given %.0f %.0f %.0f %.0f\n", mlk_secs(c), c->d_kok_s[0], c->d_kok_s[1], c->d_kok_s[2], c->d_kok_s[3], c->mod == 2 ? "QPSK" : c->mod == 4 ? "16-QAM" : "64-QAM", c->d_pass_n ? (double)c->d_pass_s / c->d_pass_n : 0.0,
               c->d_kpass[0] / pn, c->d_kpass[1] / pn, c->d_kpass[2] / pn, c->d_kpass[3] / pn);
        c->d_kpass[0] = c->d_kpass[1] = c->d_kpass[2] = c->d_kpass[3] = 0u; c->d_kpass_n = 0u;
        c->d_pass_s = 0; c->d_pass_n = 0;
        if (c->d_lag_n) {
            static const int at[] = { 2, 13, 14, 25, 26, 37, 38, 49 };
            printf("ml-decode: %3.0f s  behind when taken (ms), rows 2 13 | 14 25 | 26 37 | 38 49:", mlk_secs(c));
            for (int i = 0; i < 8; i++) printf(" %.2f%s", c->d_lag[at[i]] / c->d_lag_n / 22400.0, i % 2 ? (i < 7 ? " |" : "") : "");
            printf("\n");
        }
        if (c->v4_n) {
            printf("ml-decode: %3.0f s  %d antennas: rows", mlk_secs(c), c->v4_ants);
            for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.1f", i ? " /" : "", 10 * log10(c->v4_s[i] / c->v4_n + 1e-9));
            printf(" dB, quiet");
            for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.1f", i ? " /" : "", 10 * log10(c->v4_q_s[i] / c->v4_n + 1e-9));
            printf(", gain");
            for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %+d", i ? " /" : "", 45 - 2 * (int)(c->v_gain >> (8 * i) & 0xffu));
            printf(" dB, weights");
            for (int i = 0; i < c->v4_ants && i < 4; i++) printf("%s %.2f", i ? " /" : "", hypot((int16_t)(c->v4_w[i] & 0xffffu), (int16_t)(c->v4_w[i] >> 16)) / 32768.0);
            printf(" | own offsets %.1f steps off a cycle (the quiet row before: %.1f)", c->v4_off / 16.0 / c->v4_n, c->v4_offw / 16.0 / c->v4_n);
            uint32_t st[5], ho[3]; fpvos_video_stays(c->vout, st); fpvos_video_handover(c->vout, ho);
            printf(" | rows' place %+d (off %+.1f samples, by antenna %d) | pictures held %d us; on the panel for 1, 2, 3, 4, more refreshes: %u %u %u %u %u; refreshes missed %u, handed over too late %u, at most %d us after the plan\n", c->v4_place, c->v4_err / 16.0, c->v4_ant, c->vout ? fpvos_video_paced(c->vout) : -1, st[0], st[1], st[2], st[3], st[4], ho[0], ho[1], (int)ho[2]);
        }
    }
    if (c->view_dec) {
        for (int r = 0; r < 52; r++) c->d_lag[r] = 0; c->d_lag_n = 0u;
        c->v4_off = c->v4_offw = 0u;
        c->d_kok_s[0] = c->d_kok_s[1] = c->d_kok_s[2] = c->d_kok_s[3] = 0u;
        c->d_go_s = c->d_held_s = c->d_rows_s = c->d_rtook_s = c->d_btook_s = c->d_banks_s = c->d_ok_s = c->d_bad_s = c->d_recbad_s = c->d_video_s = c->d_pics_s = c->d_keys_s = c->q_dropped_s = 0u;
        c->d_p0_s = 0;
    }
    const uint32_t cycles = c->v_cycles_s;
    c->v_cycles_s = c->v_late_s = c->v_worst_s = c->v_took_s = c->v_mean_s = 0u;
    if (c->v4_n > 50u) {
        double best = 0;
        for (int i = 0; i < c->v4_ants && i < 4; i++) { const double l = 10 * log10(c->v4_s[i] / c->v4_n + 1e-9) - (45 - 2 * (int)(c->v_gain >> (8 * i) & 0xffu)); if (!i || l > best) best = l; }
        c->level = best;
    }
    /* Each antenna's rows are kept at 45..55 dB (the converter's end is ~66, and the signal's peaks lie ~11 above its mean): three steps of 2 dB a second at most.
     * Until 2026-12-28 antenna 0 had a fixed -7 dB from the 64-QAM tests, 15-20 dB below the other one. */
    /* For the bench only. Until 0.4.1 the session asked for it, but it never acted (v_cycles_s had been set to 0 just above): what kept the levels in the
     * live runs is the radio core's own control (agc_on_8ms_tick() in l1c_fpvos.c, 125 looks a second), and the first order from here ends that one. */
    /* That control sees an antenna's own offset as signal: once a loud moment has turned an antenna down, it stays there (live 2026-12-29: antenna 3 at -23 dB for
     * eight minutes, the others at +5; 18.6 passes a 16-QAM bank against 12.7). Here the level is what the rows have over the quiet one: too little, and it goes
     * up again, 8 dB a second at most, as long as the whole stays 8 dB below where the core turns down */
    if (c->agc == 2 && c->plan_steps < 0 && !(c->plan_due & 1) && c->view_on && cycles > 50u && c->v_heard_s > 0.5 * n && c->v4_ants == 4 && c->v4_n) {
        const int same = c->agc_was == c->v_gain;
        c->agc_was = c->v_gain;
        for (int i = 0; same && i < 4; i++) {
            const int st = (int)(c->v_gain >> (8 * i) & 0xffu); const double all = c->v4_s[i] / c->v4_n, own = all - c->v4_q_s[i] / c->v4_n;
            const int by = mla_up(all, own);
            c->agc_step[i] = st - by < 2 ? st < 2 ? st : 2 : st - by;
            c->agc_due |= c->agc_step[i] != st;
        }
    }
    if (c->agc == 1 && c->view_on && cycles > 50u && c->v_heard_s > 0.5 * n) {
        for (int i = 0; i < 4; i++) c->agc_step[i] = 0;   /* 0: as it is */
        for (int i = 0; i < (c->v4_ants == 4 && c->v4_n ? 4 : 2); i++) {
            const int st = (int)(c->v_gain >> (8 * i) & 0xffu); const double l = 10 * log10((c->v4_n ? c->v4_s[i] / c->v4_n : c->v_pw_s[i] / n) + 1e-9);
            int by = l < 45.0 || l > 55.0 ? (int)lround((l - 50.0) / 2.0) : 0;
            by = by > 3 ? 3 : by < -3 ? -3 : by;
            c->agc_step[i] = st + by < 2 ? 2 : st + by > 43 ? 43 : st + by;
            c->agc_due |= c->agc_step[i] != st;
        }
    }
    /* How far the VTX is from where it first linked: its burst comes later by the way there and back, 6.69 m a sample. The rows' place settles within some
     * seconds and does not change with another link (+-1 sample, live 2026-12-28), but it does from start to start: so the first is the zero */
    if (c->v4_n > 50u && okb > 250u) {
        const uint64_t t = now_us();
        const double at = (c->v4_place - c->ear_seen - c->v4_err / 16.0) / (c->xw ? 2 : 1);        /* (at 40 MHz a sample is half as long) */
        if (!c->dist_on_us) { c->dist_on_us = t; c->dist_t = at; }
        c->dist_t += 0.4 * (at - c->dist_t);
        if (t - c->dist_on_us > 6000000u) {
            if (!c->dist_n) { c->dist_ref = c->dist_t - c->dist_base / 6.69; c->dist_n = 1; }
            if (c->dist_t < c->dist_ref) c->dist_ref = c->dist_t;
            c->dist_m = (c->dist_t - c->dist_ref) * 6.69;
        }
    }
    for (int i = 0; i < 4; i++) c->v4_s[i] = c->v4_q_s[i] = 0;
    c->v4_n = 0u;
    c->v_pw_s[0] = c->v_pw_s[1] = c->v_quiet_s = c->v_heard_s = 0;
    pthread_mutex_unlock(&c->vo_mu);
    fflush(stdout);
}

/* ---- --hunt ---- */
static void hunt_end(mlk_ctx *c, const char *how) {
    c->hunting = 0;
    c->view = c->hunt_view;
    printf("ml-hunt mhz=%u %s\n", c->hunt[c->hunt_i], how);
    fflush(stdout);
}
/* While it is called on a channel. 1: on to the next one */
static int hunt_look(mlk_ctx *c, uint64_t now) {
    if (mlc_pair_runs(&c->pair)) { hunt_end(c, "stopped=1"); return 0; }
    if (c->vrx.since != -2 && c->s04_us && now - c->s04_us >= 1000000u && c->run_off < 5) { hunt_end(c, "found=1"); return 0; }     /* it answers, for a second */
    if (c->vrx.since == -2 && !c->silent_us && !c->hunt_hushed && c->any > 60u && !c->seen) {   /* bursts, none of them an answer: ours may want silence first */
        c->hunt_hushed = 1;
        mlk_silence(c, "a VTX that does not answer");
    }
    if (c->vrx.since != -2 || c->silent_us || c->who.on) c->hunt_until = now + (uint64_t)(c->hunt_each * 1e6);
    if (now < c->hunt_until && now < c->hunt_most) return 0;
    if (!c->hunt_left) { hunt_end(c, "none=1"); return 0; }          /* the first channel again, where we go on calling */
    c->hop = 1;
    return 1;
}
/* Everything the stream and the schedule had, as at the start */
typedef struct { uint32_t n, last, gaps, torn; uint64_t t, most; } mlk_usb;
static int mlk_usb_cb(const uint8_t *slot, void *v) {
    mlk_usb *u = v; const uint32_t seq = rd32(slot + 8u); const uint64_t now = now_us();
    if (u->n && seq != u->last + 1u) u->gaps += seq - u->last - 1u;
    if (rd32(slot + 0xfffcu) != seq) u->torn++;
    if (u->n && now - u->t > u->most) u->most = now - u->t;
    u->t = now; u->last = seq; u->n++;
    return g_stop;
}
static void mlk_fresh(mlk_ctx *c) {
    c->ear_lead = c->ear_seen = c->ear_late = 0; c->x_from = 0; mle_new(&c->ear);       /* (a new stream: its cycles are counted from 0 again, and the calls lie at the start of their slots) */
    mll_lost(&c->vrx);
    c->end_us = 0; c->have_slot = 0; c->clk_have = 0; c->tlm_ok = 0; c->started = 0;
    c->run_on = c->run_off = 0; c->silent_us = 0; c->s04_us = 0; c->carrier_s = 0;
    c->mv.unsure = 0u;                          /* (else the next link would be given up in its first cycle) */
    c->made = c->make_next = 0; c->stage_part = 0; c->next_seq = 0; c->last_state = -1;
    c->any = c->any_s = 0; c->n_pend = 0; c->seen = c->seen_s = c->looked_s = 0; c->res_s = c->res2_s = 0;
    c->hunt_hushed = 0;
}
static void hunt_fresh(mlk_ctx *c) {
    mlk_fresh(c);
    const uint32_t a = c->hunt[c->hunt_i] - 3u - 4900u;                /* we listen 3 MHz over the channel; the beacon says it */
    c->vrx.settings[0] = (uint8_t)a; c->vrx.settings[1] = (uint8_t)((c->vrx.settings[1] & 0xfcu) | a >> 8);
}

static int mlk_slot_cb(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    mlk_ctx *c = ctx;
    if (c->end_us) {
        const uint64_t now = now_us();
        if (now >= c->next_print) {
            c->next_print += 1000000u;
            /* bursts, but none where the VTX's answer would be, for 8 s: our clock is off, not only its carrier */
            c->carrier_s = !c->view_on && !c->silent_us && !mlc_pair_runs(&c->pair) && !c->who.on && c->vrx.since == -2 && c->any_s >= 10u && !c->seen_s ? c->carrier_s + 1 : 0;
            if (c->carrier_s >= (c->called_us ? 3 : 8)) { c->called_us = 0; mlk_silence(c, "bursts, but none where the VTX would be"); }
            if (c->view_on) mlv_status(c); else mlk_status(c);
        }
        if (now >= c->end_us) return 1;
        if (c->hunting && hunt_look(c, now)) return 1;
        if (c->swap > 0) { if (!c->mv.tick_us) c->mv.tick_us = now, c->mv.tick = c->tick; return 1; }      /* (the stream takes a while to end) */
    }
    const uint32_t seq = rd32(slot + 8u), bb28 = rd32(slot + 12u), pay = rd32(slot + 28u);
    s2_sched_tlm_from_slot(slot, &c->tlm);
    c->tlm_ok = 1;
    c->slots_seen++;
    { const uint32_t hot = rd32(slot + S2_FIQ_HEAT_OFF); if (hot >> 24 != c->heat.word >> 24) (void)mlh_take(&c->heat, hot, now_us()); }
    if (c->ctl && c->end_us) {
        const uint64_t now = now_us();
        const uint32_t mark = rd32(slot + 24u) & 0xff000000u;
        if (mark == ML_VIEW_MARK || pay == S2_FIQ_DDC_BYTES) {
            if (!c->clk_have && c->started) { c->clk_tick = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->tick, 0); c->clk_us = now; c->clk_have = 1; }
            clk_slot(c, bb28, now);
        }
        ctl_read(c, now);
        pair_step(c, now); who_step(c, now);
        ctl_status(c, now);
        ctl_log(c, now);
    }
    if ((rd32(slot + 24u) & 0xff000000u) == ML_VIEW_MARK) {
        /* The radio's time wraps after 1.024 s. Not counted on here, everything after Moonlight mode was looked for 316.15 us off a second: a VTX that was
         * calling again was not seen, for as long as the receiver ran (all three losses in the logs of 2026-12-28 fit to 1 us) */
        if (c->have_slot) {
            const int64_t t = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->tick, 122880);
            if (!c->ml_us) { c->ml_us = now_us(); c->ml_tick = t; }
            if (t > c->tick) c->tick = t;
        }
        move_said(c, slot);
        if (c->view_asked && (soft(c) || rd32(slot + 24u) >> 16 != MLX_MARK)) {   /* (20 MHz: the radio's second report, ml_word(), is only its header: nothing to work on) */
            const uint64_t t = now_us();
            if (rd32(slot + 24u) >> 16 == MLX_MARK) { if (soft(c)) mlx_slot(c, slot); }
            else mlv_slot(c, slot);
            while (c->busy_us && now_us() - t < c->busy_us) { }
            const uint32_t took = (uint32_t)(now_us() - t);
            c->work_s += took; c->work_n++; if (took > c->work_most) c->work_most = took;
        }
        return g_stop;
    }   /* (late ones after leaving: dropped) */
    const uint32_t mlw = rd32(slot + S2_FIQ_TLM_OFF + 124u);   /* the bridge's Moonlight switches tried, and why the last failed */
    if (mlw >> 16 == 0x4d4cu && mlw != c->v_why) {
        c->v_why = mlw;
        static const char *const what[] = { "ok", "no schedule", "the rate", "the capture", "the ring's clock" };
        printf("ml-link: %6.2f s  Moonlight switch %u: %s%s\n", mlk_secs(c), mlw >> 8 & 0xffu, what[(mlw & 0xfu) < 5u ? mlw & 0xfu : 0u],
               mlw & 0x10u ? ", the DSP did not change program" : mlw & 0x20u ? ", the DSP was busy" : "");
        const uint32_t still = rd32(slot + S2_FIQ_TLM_OFF + 96u), rearm = rd32(slot + S2_FIQ_TLM_OFF + 100u);
        if (rearm != c->v_rearm || (mlw & 0xfu) == 4u)
            printf("ml-link: %6.2f s  the capture stood still and was set going again: %u times in all; the last time %s\n", mlk_secs(c), rearm, still >> 1 ? "samples came, but their place did not fit the clock" : "no sample came in 2.5 ms");
        c->v_rearm = rearm;
    }
    if (pay != S2_FIQ_DDC_BYTES) {
        const uint32_t mark = rd32(slot + 24u);
        if ((mark & 0xff000000u) == S2_FIQ_WIDE && c->have_slot) {   /* its time wraps after 1.024 s, and pairing listens for seconds: keep count */
            const int64_t t = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->tick, 122880);
            if (!c->ml_us && c->rd_on) { c->ml_us = now_us(); c->ml_tick = t; }
            if (t > c->tick) c->tick = t;
        }
        if ((mark & 0xff000000u) == S2_FIQ_WIDE && c->rd_on) { rd_slot(c, slot, mark >> 8 & 0xffu, pay); return g_stop; }
        if ((mark & 0xff000000u) == S2_FIQ_WIDE && c->wide && c->wide_got < c->wide_want && pay <= 61440u) {
            const uint32_t part = mark >> 8 & 0xffu;
            uint8_t *w = c->wide + (size_t)c->wide_got * (MLK_WIDE_HEAD + (MLK_WIDE_BYTES << c->wide_q));
            if (part == 0u) { memcpy(w, slot, MLK_WIDE_HEAD); c->wide_part = 0; }
            if (part == (uint32_t)c->wide_part && part < MLK_WIDE_PARTS << c->wide_q) {
                memcpy(w + MLK_WIDE_HEAD + part * 61440u, slot + 64u, pay);
                c->wide_part++;
                if (c->wide_part == (int)MLK_WIDE_PARTS << c->wide_q) {
                    c->wide_got++;
                    c->wide_part = 0;
                    printf("ml-link: %6.2f s  snapshot %d of %d (%s)\n", mlk_secs(c), c->wide_got, c->wide_want, c->wide_44 ? "44.8 MS/s, 2 ms" : "22.4 MS/s, 4 ms");
                }
            }
        }
        return g_stop;
    }
    int64_t end = c->have_slot ? ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->tick, 122880) : (int64_t)ar8030_bb28_to_ticks(bb28);
    if (c->have_slot && end <= c->tick) { c->slots_stale++; return g_stop; }
    if (c->ml_us) {                              /* back in link mode: did the radio's time go on as the CPU's did? */
        const double cpu = (double)(now_us() - c->ml_us) / 1e6, radio = (double)(end - c->ml_tick) / (AR8030_S2_TICKS_PER_US * 1e6);
        printf("ml-link: %6.2f s  after %.3f s of Moonlight mode or snapshots the radio's clock %s (%+.3f s)\n", mlk_secs(c), cpu, fabs(radio - cpu) < 0.5 ? "is right" : "IS WRONG", radio - cpu);
        c->ml_us = 0;
    }
    if (!c->have_slot || llabs(end - c->tick - 122880) > 64) {
        if (c->have_slot) c->slots_missed += (uint32_t)llround((double)(end - c->tick) / 122880.0) - 1u;
        ml_mark_reset(&c->mark, c->idx);
    }
    c->have_slot = 1;
    c->tick = end;
    c->idx_tick0 = end - 122880 - AR8030_SLOT_DELAY_TICKS - (int64_t)llround((double)c->idx * MLK_TPS);
    static int16_t ord[2 * AR8030_SLOT_OUT];
    const int16_t *in = (const int16_t *)(const void *)(slot + 64u);
    enum { P = AR8030_SLOT_PHASES, N = AR8030_SLOT_LANES };
    for (int t = 0; t < AR8030_SLOT_OUT; t += P * N)
        for (int n = 0; n < N; n++)
            for (int p = 0; p < P; p++) {
                ord[2 * (t + n * P + p)] = in[2 * (t + p * N + n)];
                ord[2 * (t + n * P + p) + 1] = in[2 * (t + p * N + n) + 1];
            }
    if (c->dump) {
        uint32_t h[4] = { seq, pay, (uint32_t)end, (uint32_t)((uint64_t)end >> 32) };
        if (!c->trig) {                       /* kept in memory until something triggers the save */
            memcpy(c->ringh[c->ring_n % MLK_PRE], h, sizeof h);
            memcpy(c->ring[c->ring_n % MLK_PRE], ord, sizeof ord);
            c->ring_n++;
            if (c->end_us && c->dump_from && now_us() >= c->dump_from) mlk_trigger(c, "--dump-at");
        } else if (c->post_n < MLK_POST) {
            memcpy(c->ringh[MLK_PRE + c->post_n], h, sizeof h);
            memcpy(c->ring[MLK_PRE + c->post_n], ord, sizeof ord);
            c->post_n++;
        }
    }
    ml_dc_remove(ord, AR8030_SLOT_OUT);
    ml_mark_add(&c->mark, ord, AR8030_SLOT_OUT);
    c->idx += AR8030_SLOT_OUT;
    mlk_anywhere(c);
    if (c->started) mlk_listen(c);
    return g_stop;
}

/* ---- --scan: how busy the channels are, transmitter off. A channel is 18.9 MHz wide and the stream shows 5.6: three looks each ---- */
#define SCAN_MOST  8
#define SCAN_LOOK  120u                        /* slots (ms) a look */
#define SCAN_PIECE 700                         /* 125 us */
#define SCAN_GAIN  21                          /* dB, the same for every look: under the radio core's own control the gain climbs within a look, and noise counts as traffic */
typedef struct { uint64_t hb; double p[3 * SCAN_LOOK * (AR8030_SLOT_OUT / SCAN_PIECE)]; int n, skip; } mlk_scan;
static int scan_slot(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    mlk_scan *k = ctx;
    if (rd32(slot + 28u) != S2_FIQ_DDC_BYTES) return g_stop;
    if (k->skip > 0) { k->skip--; return g_stop; }          /* what was in the ring before the radio had settled */
    static int16_t x[2 * AR8030_SLOT_OUT];
    memcpy(x, slot + 64u, sizeof x);                         /* (its samples are interleaved within 1 ms / 25: no matter for a power) */
    ml_dc_remove(x, AR8030_SLOT_OUT);
    for (int i = 0; i + SCAN_PIECE <= AR8030_SLOT_OUT && k->n < (int)(sizeof k->p / sizeof *k->p); i += SCAN_PIECE) {
        double sum = 0;
        for (int j = 0; j < SCAN_PIECE; j++) sum += (double)x[2 * (i + j)] * x[2 * (i + j)] + (double)x[2 * (i + j) + 1] * x[2 * (i + j) + 1];
        k->p[k->n++] = sum / SCAN_PIECE;
    }
    return g_stop;
}
static int scan_pull(void *ctx, s2_duplex_pkt *pk) {
    mlk_scan *k = ctx;
    const uint64_t now = now_us();
    if (now - k->hb <= 20000u) return 0;
    k->hb = now;
    memset(pk, 0, sizeof *pk);
    pk->op = S2_DUPLEX_OP_HB;
    return 1;
}
static int scan_cmp(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static void mlk_scan_all(const uint32_t *mhz, int n, uint32_t sel, mlc_seen *seen) {
    static mlk_scan k; static double sorted[sizeof k.p / sizeof *k.p];
    const uint64_t t0 = now_us();
    for (int c = 0; c < n && !g_stop; c++) {
        memset(&k, 0, sizeof k);
        for (int part = -1; part <= 1 && !g_stop; part++) {
            s2_rx_stats rst; uint32_t got = 0;
            memset(&rst, 0, sizeof rst);
            if (s2_bridge_tune_5g((uint32_t)((int)mhz[c] + 6 * part), 0x104u | (uint32_t)(100 + SCAN_GAIN) << 16, &rst, 5000) != 0) break;
            k.skip = 20;
            (void)s2_bridge_stream_duplex(sel, SCAN_LOOK + 20u, scan_slot, &k, scan_pull, &k, &g_stop, &got, 3000);
        }
        if (k.n < 200) { printf("ml-scan mhz=%u failed=1\n", mhz[c]); continue; }
        memcpy(sorted, k.p, sizeof *sorted * (size_t)k.n);
        qsort(sorted, (size_t)k.n, sizeof *sorted, scan_cmp);
        const double low = sorted[k.n / 20] + 1e-9;           /* the quiet of the air, unless someone sends all the time: then `db` shows it */
        int busy = 0; double sum = 0;
        for (int i = 0; i < k.n; i++) { sum += k.p[i]; busy += k.p[i] > 4.0 * low; }
        const int at = mlc_at((int)mhz[c] - 3);
        if (at >= 0) { seen[at].have = 1; seen[at].busy = (int)lround(100.0 * busy / k.n); seen[at].low = 10 * log10(low); }
        printf("ml-scan mhz=%u db=%.1f low=%.1f busy=%d mid=%.1f high=%.1f ms=%u\n", mhz[c], 10 * log10(sum / k.n + 1e-9), 10 * log10(low), (int)lround(100.0 * busy / k.n),
               10 * log10(sorted[k.n / 2] + 1e-9), 10 * log10(sorted[k.n * 19 / 20] + 1e-9), (unsigned)((now_us() - t0) / 1000u));
        fflush(stdout);
    }
    printf("ml-scan done=1\n");
    fflush(stdout);
}

/* linked for so long, then Moonlight mode is asked for. After a move together the VTX has it on already: as soon as it is heard */
static uint64_t view_wait(const mlk_ctx *c) {
    return c->mv.step == 3 && c->mv.keep ? c->seen >= 10u ? 100000u : 1200000u : c->xw && c->wide_ok ? c->vrx.quick ? 70000u : 300000u : c->view_delay_us;      /* (at 40 MHz 1 s until 0.8.1, and 0.3 only when called again there; called with the quick steps 0.15 until 0.8.5) */
}
static int mlk_pull(void *ctx, s2_duplex_pkt *pk) {
    mlk_ctx *c = ctx;
    const uint64_t now = now_us();
    if (now - c->last_hb > 20000u) {
        c->last_hb = now;
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_HB;
        return 1;
    }
    if (!c->started || !c->tlm_ok) return 0;
    if (c->mv.step == 4 && c->mv.due && c->stage_part == 0) {      /* another channel, between two beacons */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x92u;
        pk->a1 = (uint32_t)(ml_channels[c->mv.to].mhz + 3 - 3186) | c->mv.after << 16;
        c->mv.due = 0;
        return 1;
    }
    if (c->x_ring && c->x_on && c->stage_part == 0 && c->x_ring_at < c->x_ring_n) {    /* the bench: a recorded bank into the ring the capture has been taken off */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_WRITE;
        pk->a0 = MLX_RING + (uint32_t)c->x_ring_at;
        pk->a1 = pk->len = (uint32_t)(c->x_ring_n - c->x_ring_at > S2_DUPLEX_MAX_CHUNK ? S2_DUPLEX_MAX_CHUNK : c->x_ring_n - c->x_ring_at);
        pk->data = c->x_ring + c->x_ring_at;
        c->x_ring_at += pk->len;
        if (c->x_ring_at == c->x_ring_n) printf("ml-link: %6.2f s  the recorded bank is in the ring\n", mlk_secs(c));
        return 1;
    }
    /* Bursts, nothing of which can be read since the mode is on: the rows may lie elsewhere at this rate than at 22.4 MS/s. Once read, their place is known, for each link after it too (0.7.7, 0.7.8: moved away from the right place in a new link). (Until 0.8.3 0.7 s without a bank
     * moved the windows away from the right place as well, and there was no picture when the disturbance had ended: live 2026-12-29) */
    if (c->fo_ask && c->x_on && c->stage_part == 0) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x93u;
        pk->a1 = (uint32_t)(int32_t)c->fo_ask;
        c->anchor += c->fo_ask * 96 / 35;       /* (samples of 44.8 MS/s to ticks) */
        c->mock_moved += c->fo_ask; c->mk_sum += c->fo_ask; c->fo_us = now_us();
        c->fo_ask = c->ear_late = 0;
        return 1;
    }
    if (c->x_on && c->xw && !c->x_ring && c->stage_part == 0 && !c->x_ever && c->x_none >= MLX_SEEK_CYCLES) {
        c->x_none = 0;
        c->x_seek = (c->x_seek + 1) % (int)(sizeof MLX_SEEK / sizeof *MLX_SEEK);
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8au;
        pk->a1 = (uint32_t)(int32_t)MLX_SEEK[c->x_seek];
        printf("ml-link: %6.2f s  bursts that cannot be read (place %+d, off %+.1f, guard's edges %u / %u): row windows moved by %+d samples\n", mlk_secs(c), c->v4_place, c->v4_err / 16.0, c->x_edge[0], c->x_edge[1], MLX_SEEK[c->x_seek]);
        return 1;
    }
    if (c->stage_part == 0 && c->rd_want != c->rd_on && !c->view_on && !c->view_back) {   /* pairing: 4 ms snapshots in place of the narrow stream, or back */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_WIDE;
        pk->a0 = c->rd_want ? 1u : 0u;
        c->rd_on = c->rd_want; c->rd_part = 99u;
        return 1;
    }
    if (c->stage_part == 0 && c->pool && c->view_on && !c->pool_sent) {   /* passes a bank job */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8cu;
        pk->a1 = (uint32_t)c->pool;
        printf("ml-link: %6.2f s  passes a bank job: %d\n", mlk_secs(c), c->pool);
        c->pool_sent = 1;
        return 1;
    }
    if (c->stage_part == 0 && c->skip && c->view_on && !c->skip_sent) {   /* banks not decoded */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8bu;
        pk->a1 = (uint32_t)c->skip;
        printf("ml-link: %6.2f s  banks not decoded: mask %x\n", mlk_secs(c), c->skip);
        c->skip_sent = 1;
        return 1;
    }
    if (c->stage_part == 0 && c->shift_n && c->view_on && c->shift_i < c->shift_n && now >= c->shift_at) {   /* the next shift */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8au;
        pk->a1 = (uint32_t)c->shift[c->shift_i];
        printf("ml-link: %6.2f s  row windows moved by %+d samples\n", mlk_secs(c), c->shift[c->shift_i]);
        c->shift_i++;
        c->shift_at = now + 6000000u;
        return 1;
    }
    if (c->stage_part == 0 && c->bench && c->view_on && !c->bench_sent) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8eu;
        pk->a1 = (uint32_t)c->bench;
        c->bench_sent = 1;
        return 1;
    }
    if (c->stage_part == 0 && c->agc && c->view_on && c->agc_due) {   /* the antennas' gains, by their levels (mlv_status()) */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x89u;
        pk->a1 = (uint32_t)c->agc_step[0] | (uint32_t)c->agc_step[1] << 8 | (uint32_t)c->agc_step[2] << 16 | (uint32_t)c->agc_step[3] << 24 | (c->agc == 2 ? 1u << 31 : 0u);
        c->agc_due = 0;
        printf("ml-link: %6.2f s  gain steps %d / %d / %d / %d\n", mlk_secs(c), c->agc_step[0], c->agc_step[1], c->agc_step[2], c->agc_step[3]);
        return 1;
    }
    if (c->stage_part == 0 && c->plan_due && c->view_on) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        if (c->plan_due & 2) { pk->a0 = 0x94u; pk->a1 = (uint32_t)c->plan_dsp; c->plan_due &= ~2; return 1; }
        pk->a0 = 0x89u;
        for (int i = 0; i < 4; i++) { const int was = (int)(c->plan_base >> (8 * i) & 0x7fu), up = c->plan_steps < 0 ? 0 : c->plan_steps, st = c->plan_ant < 0 ? was + up : i == c->plan_ant && c->plan_steps >= 0 ? up : was; pk->a1 |= (uint32_t)(st > 43 ? 43 : st < 1 ? 1 : st) << (8 * i); }
        if (c->plan_steps < 0 && c->agc != 1) pk->a1 |= 1u << 31;                  /* the radio core's own control again */
        c->plan_due = 0;
        return 1;
    }
    if (c->stage_part == 0 && c->sweep_n && c->view_on && c->sweep_i < c->sweep_n && now >= c->sweep_at) {   /* the next gain of the sweep */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x89u;
        pk->a1 = (uint32_t)c->sweep[c->sweep_i] | (uint32_t)(c->v_gain >> 8 & 0xffu) << 8;   /* antenna 1 as it is */
        printf("ml-link: %6.2f s  antenna 0's gain to step %d (%+d dB)\n", mlk_secs(c), c->sweep[c->sweep_i], 45 - 2 * c->sweep[c->sweep_i]);
        c->sweep_i++;
        c->sweep_at = now + 7000000u;
        return 1;
    }
    if (c->stage_part == 0 && c->view_dec && c->margin && !c->margin_sent && c->step_sent) {   /* before the mode: the margin */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x88u;
        pk->a1 = (uint32_t)c->margin;
        c->margin_sent = 1;
        printf("ml-link: %6.2f s  rows taken %d samples later\n", mlk_secs(c), c->margin);
        return 1;
    }
    if (c->stage_part == 0 && c->view_dec && c->ml_ant != 2 && !c->ant_sent && c->step_sent) {   /* before the mode: which antennas */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x85u;
        pk->a1 = (uint32_t)c->ml_ant;
        c->ant_sent = 1;
        printf("ml-link: %6.2f s  decoding antenna %d alone\n", mlk_secs(c), c->ml_ant);
        return 1;
    }
    if (c->stage_part == 0 && c->dm && c->view_on && c->dm_sent < 5 && now >= c->dm_at) {   /* the image's constant tables, ~1 s into the mode */
        static const uint32_t r[5][2] = { { 0x0800u, 0xd000u }, { 0xd800u, 0x2800u }, { 0x2b600u, 0x180u }, { 0x6a700u, 0x4c00u }, { 0x74300u, 0x80u } };
        if (!c->dm_at) { c->dm_at = now + 1000000u; return 0; }
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x87u;
        pk->a1 = r[c->dm_sent][0] / 128u | (r[c->dm_sent][1] / 128u) << 16;
        c->dm_sent++;
        c->dm_at = now + 20000u;
        return 1;
    }
    if (c->stage_part == 0 && c->pts && c->view_on && c->pts_got < 300u && c->tlm_ok && c->tlm.consume_seq - c->pts_seq >= 5u) {
        c->pts_seq = c->tlm.consume_seq;
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x87u;
        pk->a1 = MLK_PTS_AT / 128u | (MLK_PTS_LEN / 128u) << 16;
        return 1;
    }
    if (c->mod_bench && c->stage_part == 0 && c->view_on && now - c->mod_bench_us > 1000000u) {     /* bench: each rate in turn, a second each */
        c->mod_bench_us = now;
        mod_to(c, c->mod == 6 ? 2 : c->mod + 2, "bench");
    }
    if (c->stage_part == 0 && c->view_dec && c->view_asked && !soft(c) && c->mod_dsp != c->mod && !c->mod_mark && c->tlm_ok && (int32_t)(c->tlm.consume_seq - c->mod_seq) >= 6) {   /* the VTX's next burst is of the new rate */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8du;
        pk->a1 = 4u * (uint32_t)c->mod;
        c->mod_dsp = c->mod;
        printf("ml-rate: %6.2f s  decoding %s from here (asked for by beacon %u, now %u)\n", mlk_secs(c), c->mod == 2 ? "QPSK" : c->mod == 4 ? "16-QAM" : "64-QAM", c->mod_seq, c->tlm.consume_seq);
        return 1;
    }
    if (c->stage_part == 0 && c->rb && c->view_asked && !c->rb_sent) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x86u;
        pk->a1 = (uint32_t)c->rb_n | (uint32_t)c->rb_row << 16 | (c->rb_pair ? 0x80000000u : 0u);
        c->rb_sent = 1;
        printf("ml-link: %6.2f s  asking for %d readbacks of rows %d/%d\n", mlk_secs(c), c->rb_n, c->rb_row, c->rb_row + 1);
        return 1;
    }
    if (c->stage_part == 0 && c->cap && c->view_asked && !c->cap_sent) {   /* the whole-bank captures, once Moonlight mode is asked for */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x84u;
        pk->a1 = (uint32_t)c->cap_n | (uint32_t)c->cap_bank << 16 | (uint32_t)c->cap_ant << 24 | (uint32_t)c->cap_lost << 30;
        c->cap_sent = 1;
        printf("ml-link: %6.2f s  asking for %d captures of bank %d (antenna %d)\n", mlk_secs(c), c->cap_n, c->cap_bank, c->cap_ant);
        return 1;
    }
    if (c->stage_part == 0 && c->raw && c->view_asked && !c->raw_sent) {   /* the raw windows, once Moonlight mode is asked for */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = c->raw_long ? 0x83u : 0x82u;
        pk->a1 = (uint32_t)c->raw_sweeps;
        c->raw_sent = 1;
        printf("ml-link: %6.2f s  asking for %d sweeps of raw windows\n", mlk_secs(c), c->raw_sweeps);
        return 1;
    }
    if (c->stage_part == 0 && c->hurt && c->view_on) {   /* bench */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x91u;
        pk->a1 = (uint32_t)c->hurt;
        c->hurt = 0;
        return 1;
    }
    if (c->view_on && c->v4_ants && c->v4_ants != c->v4_ants_said) { c->v4_ants_said = c->v4_ants; printf("ml-ants %d of %d\n", c->v4_ants, c->four ? 4 : 2); }       /* (the session reads it) */
    if (c->stage_part == 0 && c->view_on) c->no_start = 0;
    else if (c->stage_part == 0 && c->view_asked && c->view_dec && !c->view_back && now - c->asked_us > MLK_START_US) {    /* (it takes 10 to 30 ms) */
        printf("ml-link: %6.2f s  Moonlight mode did not start (%d in a row)%s\n", mlk_secs(c), c->no_start + 1, c->no_start >= 2 ? ": the radio's program anew" : ": asked for anew");
        c->view_back = 1;
        if (++c->no_start >= 3) { g_stop = 1; return 0; }       /* ends with an error: the session starts the receiver again, and that the radio */
    }
    if (c->here40 && c->stage_part == 0 && !c->view_back && !c->view_asked) mlk_here(c);
    if (c->stage_part == 0 && c->view_back) {   /* the VTX lost in Moonlight mode: back to link mode, where we listen for it */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0u;
        c->view_back = 0;
        c->view_asked = c->view_on = c->step_sent = c->x_on = 0;
        c->mod_sent = c->mod_dsp == c->mod;
        c->view = 1;                            /* asked again once linked (and --view-delay) */
        c->view_rounds++;
        printf("ml-link: %6.2f s  leaving Moonlight mode (round %d)\n", mlk_secs(c), c->view_rounds);
        return 1;
    }
    if (c->stage_part == 0 && c->view && !c->view_asked && !(c->pair.step >= MLP_A && c->pair.step <= MLP_D) && (c->view == 2 || (c->vrx.since != -2 && mll_state(&c->vrx) == c->vrx.top && c->s04_us && now - c->s04_us >= view_wait(c))) &&
        now - c->t0_us > 300000u && c->view_dec && !c->step_sent) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x80u;                         /* the carrier first */
        pk->a1 = (uint32_t)c->ml_step;
        c->step_sent = 1;
        return 1;
    }
    if (c->stage_part == 0 && c->view_dec && c->step_sent && !c->view_asked && !c->four_sent) {   /* before the mode: how many antennas */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8fu;
        pk->a1 = (uint32_t)c->four | (uint32_t)c->noalign << 1 | (uint32_t)c->weigh << 2 | (uint32_t)c->fine << 5 | (uint32_t)c->part << 6;
        c->four_sent = 1;
        printf("ml-link: %6.2f s  receiving with %s antennas%s\n", mlk_secs(c), c->four ? "all four" : "two", c->noalign ? ", the rows' place not followed" : "");
        return 1;
    }
    if (c->stage_part == 0 && c->view_dec && soft(c) && c->step_sent && !c->view_asked && !c->xw_sent) {     /* before the mode: the width, and that the soft values come here */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x90u;
        pk->a1 = (c->xw ? 1u : 4u) | (c->x_ring ? 2u : 0u);
        c->xw_sent = 1;
        printf("ml-link: %6.2f s  at %d MHz, corrected here by %d threads%s\n", mlk_secs(c), c->xw ? 40 : 20, c->xp.n, c->x_ring ? "; the bench's still ring" : "");
        return 1;
    }
    if (c->stage_part == 0 && c->view_dec && c->step_sent && !c->view_asked && !c->mod_sent) {   /* and how many pairs a bank has */
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 0x8du;
        pk->a1 = 4u * (uint32_t)c->mod;
        c->mod_sent = 1; c->mod_dsp = c->mod;
        printf("ml-link: %6.2f s  decoding %s\n", mlk_secs(c), c->mod == 2 ? "QPSK" : c->mod == 4 ? "16-QAM" : "64-QAM");
        return 1;
    }
    if (c->stage_part == 0 && c->view && !c->view_asked && !(c->pair.step >= MLP_A && c->pair.step <= MLP_D) && (c->view == 2 || (c->vrx.since != -2 && mll_state(&c->vrx) == c->vrx.top && c->s04_us && now - c->s04_us >= view_wait(c))) &&
        now - c->t0_us > 300000u) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ML;
        pk->a0 = 1u | (c->view_dsp ? 2u : 0u) | (c->view_dec ? 4u : 0u);
        /* The call lies so much later in its slot since the VTX was looked for: so does what comes back. (The bench's recorded VTX does not follow our calls when they are moved) */
        const int late = 4 * c->ear_lead, stays = c->mock ? c->mk_sum + late : 0;
        pk->a1 = (uint32_t)((int32_t)(c->xw ? c->x_row0_q8 : c->view_q8) + (late - stays) * 96 / 35 * 256);
        c->ear_seen = 0;
        c->view_asked = 1; c->asked_us = now;
        printf("ml-link: %6.2f s  asking for Moonlight mode (%s)\n", mlk_secs(c), c->view_dec ? "DSP decodes" : c->view_dsp ? "DSP measures" : "bridge measures");
        return 1;
    }
    if (c->stage_part == 0 && c->wide && ((!c->wide_asked && c->wide_from && now >= c->wide_from) ||
                                          (c->wide_asked && !c->wide_back && c->wide_got >= c->wide_want))) {
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_WIDE;
        pk->a0 = c->wide_asked ? 0u : (c->wide_44 ? 2u : 1u) | (c->wide_q ? S2_WIDE_QUAD | (c->wide_loud ? 16u : 0u) | (uint32_t)c->wide_lpf << 8 : 0u); pk->a1 = c->wide_asked ? 0u : (uint32_t)c->wide_loud;    /* 1: one antenna at 22.4 MS/s, a ring (4 ms) at a time; 2: at 44.8, 2 ms; 0: back */
        if (c->wide_asked) c->wide_back = 1; else c->wide_asked = 1;
        printf("ml-link: %6.2f s  %s\n", mlk_secs(c), pk->a0 ? "asking for 22.4 MS/s snapshots" : "back to the narrow stream");
        return 1;
    }
    if (c->stage_part == 0 && c->wide && c->wide_every && c->wide_back) {
        /* a round is done: to its own file (FILE.N; the PC takes them away), then the next one */
        char name[512];
        snprintf(name, sizeof name, "%s.%d", c->wide_out, c->wide_round);
        FILE *wf = fopen(name, "wb");
        const size_t ok = wf ? fwrite(c->wide, MLK_WIDE_HEAD + (MLK_WIDE_BYTES << c->wide_q), (size_t)c->wide_got, wf) : 0;
        if (wf) fclose(wf);
        printf("ml-link: %6.2f s  round %d: %d snapshots to %s%s\n", mlk_secs(c), c->wide_round, c->wide_got, name, ok == (size_t)c->wide_got ? "" : " FAILED");
        c->wide_round++;
        c->wide_got = c->wide_part = c->wide_asked = c->wide_back = 0;
        c->wide_from = now + c->wide_every;
    }
    if (c->leave_us) {                           /* bench */
        if (!c->leave_at) { if (c->view_on) c->leave_at = now + c->leave_us; else if (c->view == 1) c->leave_at = now + (c->leave_us < 100000u ? 60000u : 300000u); }
        else if (now >= c->leave_at) { c->leave_at = 0; if (c->view_on) c->view_back = 1; else c->view = 2; }
    }
    if (c->lost_at > 0 && mlk_secs(c) >= c->lost_at) {   /* bench */
        c->lost_at = 0;
        mll_lost(&c->vrx);
        if (c->view_on) c->view_back = 1;
        mlk_silence(c, "bench");
    }
    if (c->silent_us && c->stage_part == 0) {
        if (now < c->silent_us) { c->made = 0; c->make_next = 0; return 0; }
        c->silent_us = 0;
        printf("ml-link: %6.2f s  calling again\n", mlk_secs(c));
    }
    if (!c->mock && c->stage_part == 0 && gap_on(c)) { c->made = 0; c->make_next = 0; return 0; }          /* --view-away with a real VTX: it hears nothing of us */
    if (c->make_next && c->stage_part == 0) {      /* made ahead, right after the one before was handed over: ready when the slot is */
        c->make_next = 0;
        mlk_make(c, c->next_seq);
        c->made = 1; c->made_seq = c->next_seq;
        return 0;
    }
    if (c->stage_part == 0) {
        const uint32_t s = c->next_seq, k = s & 1u;
        if (c->tlm.slot_state[k] != S2_SLOT_FREE || s > c->tlm.consume_seq + 1u) return 0;
        c->stage_seq = s;
        if (!c->made || c->made_seq != s) mlk_make(c, s);
        c->made = 0;                       /* built now, from the latest state (about 1 to 2 cycles before it is on air) */
        c->stage_part = 1;
    }
    const uint32_t part = MLK_N * 4u / 4u, k = c->stage_seq & 1u;
    memset(pk, 0, sizeof *pk);
    if (c->stage_part <= 4) {
        const uint32_t off = (uint32_t)(c->stage_part - 1) * part;
        pk->op = S2_DUPLEX_OP_WRITE;
        pk->a0 = c->slot_addr[k] + off;
        pk->a1 = part;
        pk->data = (const uint8_t *)c->iq[c->stage_seq % 3u] + off;
        pk->len = part;
        c->stage_part++;
        return 1;
    }
    pk->op = S2_DUPLEX_OP_READY;
    pk->a0 = k;
    pk->a1 = c->stage_seq;
    c->stage_part = 0;
    c->next_seq++;
    c->staged++;
    c->make_next = !c->late_make;
    return 1;
}

static int mlk_pull_one(void *ctx, s2_duplex_pkt *pk) {
    mlk_ctx *c = ctx;
    const uint64_t t = now_us();
    if (c->pull_us && t - c->pull_us > c->pull_most) { c->pull_most = (uint32_t)(t - c->pull_us); }
    c->pull_us = t;
    if (c->tlm_ok && c->tlm.misses != c->miss_seen) {
        if (c->tlm.misses > c->miss_seen && !c->silent_us && (c->mock || !gap_on(c)) && c->miss_said++ < 40)
            printf("ml-miss: %7.3f s  beacon %u left out: places %u (seq %u) %u (seq %u), handed over up to %u, part %d, made ahead %d; longest pause %.2f ms\n", mlk_secs(c), c->tlm.consume_seq, c->tlm.slot_state[0], c->tlm.slot_seq_lo[0],
                   c->tlm.slot_state[1], c->tlm.slot_seq_lo[1], c->next_seq, c->stage_part, c->made, c->pull_most / 1e3);
        c->miss_seen = c->tlm.misses;
    }
    const int got = mlk_pull(ctx, pk);
    if (!got && c->x_on) {                          /* nothing to send: a bank's video */
        const uint64_t b = now_us();
        mlx_banks(c, 1);
        const uint32_t took = (uint32_t)(now_us() - b);
        if (took > c->bank_most) c->bank_most = took;
    }
    return got;
}

/* --view-decode: the Moonlight DSP image in place of fpvOS's burst program, its cell tables where fpvOS's go */
static int mld_image_load(int values) {   /* all three rates' cells one after the other, then their places: ml_rate() in ap_fpvos.c */
    static const struct { const char *name; size_t at, len; } T[4] = { { "ml_cells.bin", 0u, 24u * 4608u }, { "ml_cells_qam16.bin", 24u * 4608u, 16u * 4608u },
                                                                       { "ml_cells_qpsk.bin", 40u * 4608u, 8u * 4608u }, { "ml_desc.bin", 48u * 4608u, 3u * 3072u } };
    size_t bl = 0u, il = 0u;
    uint8_t *b = load_asset_file("ml_burst_boot.bin", 0x800u, &bl);
    uint8_t *im = load_asset_file(values ? "ml_burst4w.bin" : "ml_burst4.bin", (size_t)(TG_S2DSP_DSP_BURST_CELLS_BASE - TG_S2DSP_DSP_BURST_BASE), &il);
    uint32_t *all = calloc(FPVOS_BURST_CELLS_ALL, 4u), *thin = calloc(FPVOS_BURST_THIN_ALL, 4u);
    int rc = -1, whole = all != NULL;
    _Static_assert(48u * 4608u + 3u * 3072u <= 4u * FPVOS_BURST_CELLS_ALL, "three rates");
    for (int i = 0; i < 4 && whole; i++) {
        size_t n = 0u;
        uint8_t *t = load_asset_file(T[i].name, T[i].len, &n);
        if (t && n == T[i].len) memcpy((uint8_t *)all + T[i].at, t, n); else whole = 0;
        free(t);
    }
    if (b && im && thin && whole) {
        rc = s2_bridge_burst_image(b, bl, im, il, all, thin);
    }
    free(b); free(im); free(all); free(thin);
    return rc;
}

int cmd_ml_link(int argc, char **argv) {
    const char *tables = NULL, *dump = NULL, *wide_out = NULL;
    double wide_at = 0.0, wide_every = 0.0;
    int wide_n = 6, wide_44 = 0, wide_q = 0, wide_loud = 0, wide_lpf = 0;
    int usb_test = 0;
    double widen_s = 0.0, widen16_s = 0.0, widen_rec = 0.0;
    int wide_view = 0, x_threads = 3, x_passes = 12, x_only = 0, x_plain = 0, dsp20 = 0, fcc = 0, auto_ch = 0, pick_ch = 0, x_save_n = 40; const char *x_ring = NULL, *x_ring20 = NULL, *x_save = NULL, *x_raw = NULL;
    int leave_ms = 0, leave_hurt = 0, spoil[4] = { 0, 0, 0, 0 }, stay = 0, move_slow = 0;
    double lost_at = 0.0, dump_at = 0.0, period_us = 7163.05, delay_us = 5874.14, win_us = 150.0, carrier = -997500.0, rms = 500.0;   /* where the VRX's beacon lands in our receiver at 5842 (lock.bin); -493312.5 (fpvOS's DJI value) was 504 kHz off */
    setvbuf(stdout, NULL, _IOLBF, 0);   /* line by line into a pipe (the Avatar mod's session reads it) */
    uint32_t mhz = 5842u, ant = 1u, secs = 20u;
    int live = 0, hear = 5, lose = 210, no_mute = 0, view = 0, view_dsp = 1, view_dec = 0;
    double ml_hz = -3494940.0, view_delay = 0.0;   /* -3.52 MHz + 25.06 kHz (raw dump 2026-12-26) */
    const char *raw_out = NULL;
    const char *plan = NULL, *trace = NULL, *joint = NULL; int rule = 1;
    int raw_sweeps = 4, raw_long = 0, cap_bank = 2, cap_n = 16, cap_ant = 2, ml_ant = 2, margin = 0, sweep[8], sweep_n = 0, shift[8], shift_n = 0, skip = 0, pool = 0, mod = 6, agc = 0, weigh = 0, fine = 0, part = 0, cap_lost = 0, bench = 0, late_make = 0, follow = 0, fixed = 0, mod_bench = 0; uint32_t busy = 0; int four = 0, noalign = 0;
    int ctl = 0, lease = 1, scan_n = 0, hunt_n = 0, view_size = 1080; uint32_t scan[SCAN_MOST], hunt[8] = { 0 }; double hunt_each = 3.0;
    const char *cap_out = NULL, *rb_out = NULL, *dm_out = NULL, *pts_out = NULL, *save_out = NULL, *cyc_out = NULL;
    const char *bind_play = NULL; double late = 0; int late_n = 0;
    int rb_row = 26, rb_n = 8, rb_pair = 0;                  /* the VTX in our 22.4 MS/s rows: -3.52 MHz, and its +22.7 kHz on the bench (C2 snapshots) */
    double wide_row0 = MLX_ROW0_US;
    const char *rd_keep = NULL; int heat_add = 0; double away[2 * GAPS]; const char *ear_as = ""; double mk[4 * GAPS]; int mk_n = 0; int away_n = 0, quick_ok = 1, fo_off = 0, drift = 0; const char *x_play = NULL, *film = NULL; int wide_ok = 0, wide_first = 0, act = 0, mock = 0;
    double row0_us = 1457.67;   /* the VTX's row 0 in Moonlight mode's ring (1,454.46 failed outright, live 2026-12-26) */
    const char *view_out = NULL;
    uint8_t gain = AR8030_S2_TX_GAIN_SAFE_MIN;
    uint8_t vtx[4] = { 0xff, 0xff, 0xff, 0xff }, own[7] = { 0x80, 0x06, 0x02, 0x19, 0x02, 0x12, 0x34 }, set[3] = { 0xab, 0xbf, 0x41 },
            qual[2] = { 0xa0, 0x69 };
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        int bad = 0;
        if (!strncmp(a, "--tables=", 9)) tables = a + 9;
        else if (!strncmp(a, "--seconds=", 10)) secs = (uint32_t)strtoul(a + 10, NULL, 0);
        else if (!strncmp(a, "--period-us=", 12)) period_us = atof(a + 12);
        else if (!strncmp(a, "--delay-us=", 11)) delay_us = atof(a + 11);
        else if (!strncmp(a, "--win-us=", 9)) win_us = atof(a + 9);
        else if (!strncmp(a, "--hear=", 7)) hear = atoi(a + 7);
        else if (!strncmp(a, "--lose=", 7)) lose = atoi(a + 7);
        else if (!strncmp(a, "--vtx=", 6)) bad = hex_arg(a + 6, vtx, 4);
        else if (!strncmp(a, "--own=", 6)) bad = hex_arg(a + 6, own, 7);
        else if (!strncmp(a, "--settings=", 11)) bad = hex_arg(a + 11, set, 3);
        else if (!strncmp(a, "--quality=", 10)) bad = hex_arg(a + 10, qual, 2);
        else if (!strncmp(a, "--carrier-hz=", 13)) carrier = atof(a + 13);
        else if (!strncmp(a, "--mhz=", 6)) mhz = (uint32_t)strtoul(a + 6, NULL, 0);
        else if (!strncmp(a, "--ant=", 6)) ant = (uint32_t)strtoul(a + 6, NULL, 0);
        else if (!strncmp(a, "--rms=", 6)) rms = atof(a + 6);
        else if (!strcmp(a, "--live-tx")) live = 1;
        else if (!strcmp(a, "--no-mute")) no_mute = 1;
        else if (!strcmp(a, "--view")) view = 1;
        else if (!strcmp(a, "--view-now")) view = 2;
        else if (!strncmp(a, "--view-dsp=", 11)) view_dsp = atoi(a + 11) != 0;
        else if (!strcmp(a, "--view-decode")) view_dec = 1;
        else if (!strncmp(a, "--view-delay=", 13)) view_delay = atof(a + 13);
        else if (!strncmp(a, "--view-raw=", 11)) raw_out = a + 11;
        else if (!strncmp(a, "--view-raw-sweeps=", 18)) raw_sweeps = atoi(a + 18);
        else if (!strcmp(a, "--view-raw-long")) raw_long = 1;
        else if (!strncmp(a, "--view-bank-capture=", 20)) cap_out = a + 20;
        else if (!strncmp(a, "--view-bank=", 12)) cap_bank = atoi(a + 12);
        else if (!strncmp(a, "--view-bank-n=", 14)) cap_n = atoi(a + 14);
        else if (!strncmp(a, "--view-bank-ant=", 16)) cap_ant = atoi(a + 16);
        else if (!strncmp(a, "--view-ant=", 11)) ml_ant = atoi(a + 11);
        else if (!strncmp(a, "--view-margin=", 14)) margin = atoi(a + 14);
        else if (!strncmp(a, "--view-bench=", 13)) bench = atoi(a + 13);   /* bit 0: work through noise as if it were a VTX; x 16: orders a turn */
        else if (!strcmp(a, "--view-pace")) follow = 2;             /* the panel as it is, the pictures shown evenly */
        else if (!strcmp(a, "--view-four")) four = 1;               /* all four antennas */
        else if (!strcmp(a, "--view-no-align")) noalign = 1;
        else if (!strcmp(a, "--view-fine")) fine = 1;                            /* the rows' place put right from 2 samples on */
        else if (!strcmp(a, "--view-follow")) follow = 1;           /* the panel at the camera's rate */
        else if (!strcmp(a, "--view-late-make")) late_make = 1;
        else if (!strncmp(a, "--bind-keep=", 12)) rd_keep = a + 12;
        else if (!strncmp(a, "--heat-add=", 11)) heat_add = atoi(a + 11);
        else if (!strncmp(a, "--view-rule=", 12)) rule = atoi(a + 12) != 0;          /* 0: the bitrate by the banks lost, as until 0.8.7 */
        else if (!strncmp(a, "--view-plan=", 12)) plan = a + 12;
        else if (!strncmp(a, "--view-joint=", 13)) joint = a + 13;
        else if (!strncmp(a, "--view-trace=", 13)) trace = a + 13;
        else if (!strncmp(a, "--view-away=", 12)) { char *e = argv[i] + 11; int n = 0; while (*e && n < 2 * GAPS) { char *b = e + 1; away[n] = strtod(b, &e); if (e == b || (*e && *e != ',') || !(away[n] >= 0)) break; n++; } away_n = n / 2; if (*e || !n || n % 2) bad = 1; }
        else if (!strncmp(a, "--view-follow=", 14)) fo_off = !atoi(a + 14);     /* 0: our calls stay where they are when the VTX has drifted */
        else if (!strncmp(a, "--view-drift=", 13)) drift = atoi(a + 13);        /* bench: the pretended VTX is so many samples off after something was in the way */
        else if (!strncmp(a, "--view-ear=", 11)) { ear_as = a + 11; if (strcmp(ear_as, "0") && (!*ear_as || strlen(ear_as) > GAPS || strspn(ear_as, "nsc") != strlen(ear_as))) bad = 1; }
        else if (!strncmp(a, "--view-deaf=", 12)) { char *e = argv[i] + 11; int n = 0; while (*e && n < 4 * GAPS) { mk[n++] = strtod(e + 1, &e); if (*e && *e != ',') break; } if (*e || n % 4) bad = 1; mk_n = n / 4; }     /* bench: mock_hears() */
        else if (!strncmp(a, "--view-quick=", 13)) quick_ok = atoi(a + 13);      /* the way back without the steps 02 and 03: 1 always, 2 every other time */
        else if (!strcmp(a, "--view-mock")) mock = 1;                              /* bench, transmitter off: every call is taken as answered, so that --wide goes through its steps */
        else if (!strncmp(a, "--view-bind-late=", 17)) { if (sscanf(a + 17, "%lf,%d", &late, &late_n) != 2 || late_n < 1) bad = 1; }
        else if (!strncmp(a, "--view-bind=", 12)) bind_play = a + 12;              /* bench, with --view-mock: the VTX to be bound, recorded: 4 ms pieces, 22.4 MS/s, int16 */
        else if (!strcmp(a, "--view-act")) act = 1;                                /* bench, transmitter off: a beacon's place is busy for as long as the burst would last */
        else if (!strcmp(a, "--view-agc")) agc = 1;
        else if (!strcmp(a, "--view-agc=no")) agc = 0;
        else if (!strcmp(a, "--view-agc=up")) agc = 2;
        else if (!strcmp(a, "--ctl")) ctl = 1;
        else if (!strcmp(a, "--move-slow")) move_slow = 1;                          /* bench: a change of channel with a new stream, as until 0.7.1 */
        else if (!strncmp(a, "--scan=", 7)) {
            for (const char *q = a + 7; *q && scan_n < SCAN_MOST; q += strcspn(q, ","), q += *q == ',') scan[scan_n++] = (uint32_t)strtoul(q, NULL, 10);
            for (int k = 0; k < scan_n; k++) if (scan[k] < 5500u || scan[k] > 5930u) bad = 1;
        }
        else if (!strncmp(a, "--hunt=", 7)) {                       /* tuned MHz, the first tried first: the VTX is called on each until it answers, twice over */
            for (const char *q = a + 7; *q && hunt_n < 8; q += strcspn(q, ","), q += *q == ',') hunt[hunt_n++] = (uint32_t)strtoul(q, NULL, 10);
        }
        else if (!strncmp(a, "--hunt-each=", 12)) { hunt_each = atof(a + 12); if (!(hunt_each >= 1 && hunt_each <= 20)) bad = 1; }
        else if (!strncmp(a, "--view-size=", 12)) view_size = atoi(a + 12);
        else if (!strcmp(a, "--no-lease")) lease = 0;
        else if (!strncmp(a, "--lost-at=", 10)) lost_at = atof(a + 10);
        else if (!strncmp(a, "--view-leave-hurt=", 18)) leave_hurt |= atoi(a + 18) & 255;
        else if (!strncmp(a, "--view-sick=", 12)) leave_hurt |= (atoi(a + 12) & 3) << 8;    /* after the first start: 1 four antennas' capture gives nothing any more, 3 nor does two's */
        else if (!strncmp(a, "--view-leave=", 13)) leave_ms = atoi(a + 13);      /* (taken with the transmitter off only) */
        else if (!strncmp(a, "--view-part=", 12)) part = atoi(a + 12) & 3;       /* ml_part.h: 0 no, 1 yes, 2 by turns, a burst each */
        else if (!strncmp(a, "--view-weigh=", 13)) weigh = atoi(a + 13);          /* ml_weigh.h: 0..3, 4 by turns, 5 all four together (ml_joint.h), 6: 3 and 5 by turns */
        else if (!strncmp(a, "--view-cycles=", 14)) cyc_out = a + 14;             /* every burst's numbers: 320 B each */
        else if (!strcmp(a, "--view-bank-wrong")) cap_lost = 1;    /* the captures: banks with words wrong */
        else if (!strcmp(a, "--view-bank-lost")) cap_lost = 2;     /* the captures: bursts that cannot be read */
        else if (!strcmp(a, "--view-mod-fixed")) fixed = 1;              /* never less than asked for */
        else if (!strcmp(a, "--view-mod-bench")) mod_bench = 1;
        else if (!strncmp(a, "--bench-busy=", 13)) busy = (uint32_t)strtoul(a + 13, NULL, 0);
        else if (!strncmp(a, "--view-mod=", 11)) mod = atoi(a + 11);     /* bits of a tone asked for: 2 QPSK, 4 16-QAM, 6 64-QAM */
        else if (!strncmp(a, "--view-pool=", 12)) pool = atoi(a + 12);
        else if (!strncmp(a, "--view-skip-banks=", 18)) skip = atoi(a + 18) & 0x10f;   /* (+ 256: no putting back of the DSP state after bank jobs) */
        else if (!strncmp(a, "--view-shift-sweep=", 19)) {   /* samples, comma separated */
            const char *q = a + 19;
            while (*q && shift_n < 8) { shift[shift_n++] = atoi(q); while (*q && *q != ',') q++; if (*q) q++; }
        }
        else if (!strncmp(a, "--view-gain-sweep=", 18)) {   /* steps, comma separated: antenna 0's gain = 45 - 2 step dB */
            const char *q = a + 18;
            while (*q && sweep_n < 8) { sweep[sweep_n++] = atoi(q); while (*q && *q != ',') q++; if (*q) q++; }
        }
        else if (!strncmp(a, "--view-readback=", 16)) rb_out = a + 16;
        else if (!strncmp(a, "--view-dmem=", 12)) dm_out = a + 12;
        else if (!strncmp(a, "--view-points=", 14)) pts_out = a + 14;
        else if (!strcmp(a, "--view-readback-pair")) rb_pair = 1;
        else if (!strncmp(a, "--view-save=", 12)) save_out = a + 12;
        else if (!strncmp(a, "--view-readback-row=", 20)) rb_row = atoi(a + 20);
        else if (!strncmp(a, "--view-readback-n=", 18)) rb_n = atoi(a + 18);
        else if (!strncmp(a, "--ml-hz=", 8)) ml_hz = atof(a + 8);
        else if (!strncmp(a, "--row0-us=", 10)) row0_us = atof(a + 10);
        else if (!strcmp(a, "--fcc")) fcc = 1;                              /* the FCC channels and powers (ml_channel.h) */
        else if (!strcmp(a, "--no-auto-channel")) auto_ch = 0;              /* (tests) */
        else if (!strcmp(a, "--auto-channel")) auto_ch = 1;                 /* move with the VTX if the link stays bad */
        else if (!strcmp(a, "--pick-channel")) pick_ch = 1;                 /* with --scan=: call on the quietest */
        else if (!strcmp(a, "--view-wide-plain")) x_plain = 1;          /* bench: disturbed values count like the others */
        else if (!strncmp(a, "--view-wide-row0=", 17)) wide_row0 = atof(a + 17);     /* us, against --row0-us */
        else if (!strncmp(a, "--view-out=", 11)) view_out = a + 11;   /* receivers 0/1 stay on during our burst: the goggles hear their own beacon */
        else if (!strncmp(a, "--dump=", 7)) dump = a + 7;
        else if (!strncmp(a, "--dump-at=", 10)) dump_at = atof(a + 10);
        else if (!strncmp(a, "--wide-at=", 10)) wide_at = atof(a + 10);
        else if (!strncmp(a, "--wide-n=", 9)) wide_n = atoi(a + 9);
        else if (!strcmp(a, "--wide-rate=44")) wide_44 = 1;
        else if (!strncmp(a, "--wide-loud=", 12)) { double db = 0; int st = 0; if (sscanf(a + 12, "%lf,%d", &db, &st) != 2 || db < 20 || db > 66 || st < 1 || st > 43) { fprintf(stderr, "ml-link: --wide-loud=DB,STEP\n"); return 2; } wide_loud = st | (int)(pow(10, db / 10) / 16) << 8; }   /* with --wide-quad: kept only once an antenna hears so much */
        else if (!strncmp(a, "--wide-lpf=", 11)) wide_lpf = atoi(a + 11) & 7;      /* with --wide-quad, the analog filter: 1..3 = 40, 36, 33 MHz wide, +4: without the converter's own */
        else if (!strcmp(a, "--wide-quad")) wide_q = 1;                            /* all four antennas, 16 bits each: antenna after antenna, 1 ms at 44.8 MS/s */
        else if (!strncmp(a, "--usb-test=", 11)) { usb_test = atoi(a + 11); if (usb_test < 1 || usb_test > 4) bad = 1; }
        else if (!strncmp(a, "--widen-rec=", 12)) widen_rec = atof(a + 12);       /* --wide-out or --dump begin so long after the first call at 40 MHz */
        else if (!strncmp(a, "--widen=", 8)) { char *e; widen_s = strtod(a + 8, &e); if (*e == ',') widen16_s = strtod(e + 1, &e); if (*e || widen_s < 0.5 || widen_s > 60 || widen16_s < 0 || widen16_s > 60) bad = 1; }
        else if (!strcmp(a, "--view-wide")) wide_view = 1;                         /* 40 MHz from the start: for the bench, no VTX begins there */
        else if (!strncmp(a, "--view-wide-threads=", 20)) { x_threads = atoi(a + 20); if (x_threads < 1 || x_threads > MLWH_THREADS_MOST) bad = 1; }
        else if (!strncmp(a, "--view-wide-passes=", 19)) { x_passes = atoi(a + 19); if (x_passes < 1 || x_passes > 40) bad = 1; }
        else if (!strncmp(a, "--view-wide-only=", 17)) x_only = 1 + atoi(a + 17);     /* the bank in that ring: the others cannot be read, one pass each */
        else if (!strncmp(a, "--view-wide-ring20=", 19)) x_ring20 = a + 19;
        else if (!strncmp(a, "--view-wide-ring=", 17)) x_ring = a + 17;            /* a recorded bank in place of the air */
        else if (!strncmp(a, "--view-wide-save=", 17)) x_save = a + 17;            /* the first banks, 24 + 13,824 bytes each */
        else if (!strncmp(a, "--view-wide-raw=", 16)) x_raw = a + 16;
        else if (!strncmp(a, "--view-wide-save-n=", 19)) x_save_n = atoi(a + 19);
        else if (!strncmp(a, "--view-film-hold=", 17)) g_film.hold = atoi(a + 17);
        else if (!strncmp(a, "--view-film=", 12)) film = a + 12;
        else if (!strncmp(a, "--view-wide-play=", 17)) x_play = a + 17;            /* bench: saved banks played in place of what comes out */
        else if (sscanf(a, "--view-wide-spoil=%d,%d,%d,%d", &spoil[0], &spoil[1], &spoil[2], &spoil[3]) >= 2) { }  /* tests: spoiled() */
        else if (sscanf(a, "--view-stay=%d", &stay) == 1) { }                         /* tests: so many changes of channel the VTX does not follow: a pretended one stays, a real one is not told */
        else if (!strcmp(a, "--view-dsp20")) dsp20 = 1;                            /* 20 MHz corrected on the DSP, as until 0.9.3: to compare */
        else if (!strcmp(a, "--wide")) wide_ok = 1;                                /* "rate 8" and --view-mod=8: 50 Mbit/s in the 40 MHz channel, where the VRX has it */
        else if (!strncmp(a, "--wide-every=", 13)) wide_every = atof(a + 13);
        else if (!strncmp(a, "--wide-out=", 11)) wide_out = a + 11;
        else if (!strncmp(a, "--tx-gain=", 10)) {
            unsigned long g = strtoul(a + 10, NULL, 0);
            if (g > 0xffu || !ar8030_s2_tx_gain_is_safe((uint8_t)g)) { fprintf(stderr, "ml-link: unsafe --tx-gain\n"); return 2; }
            gain = (uint8_t)g;
        } else bad = 1;
        if (bad) { fprintf(stderr, "ml-link: bad option %s\n", a); return 2; }
    }
    if (mod == 8) { mod = 6; wide_first = wide_ok; }
    /* nothing is called but on the VTX's channels, and without --fcc only on the four of the CE list */
    for (int k = 0; k < hunt_n; k++) if (!mlc_allowed(mlc_at((int)hunt[k] - 3), fcc)) { fprintf(stderr, "ml-link: --hunt: %u MHz is not allowed%s\n", hunt[k], fcc ? "" : " without --fcc"); return 2; }
    if (live && !mlc_allowed(mlc_at((int)mhz - 3), fcc)) { fprintf(stderr, "ml-link: --mhz: %u MHz is not allowed%s\n", mhz, fcc ? "" : " without --fcc"); return 2; }
    if (mock && live) { fprintf(stderr, "ml-link: --view-mock is for the bench: with the transmitter off\n"); return 2; }
    if (wide_ok && ((!live && !mock) || !view_dec || widen_s > 0)) { fprintf(stderr, "ml-link: --wide needs --live-tx (or --view-mock) and --view-decode, without --widen\n"); return 2; }
    if (x_play && live) { fprintf(stderr, "ml-link: --view-wide-play is for the bench: with the transmitter off\n"); return 2; }
    if (wide_view && (live || !view_dec || view != 2 || widen_s > 0)) { fprintf(stderr, "ml-link: --view-wide is for the bench: with --view-now --view-decode, the transmitter off\n"); return 2; }
    if (x_ring && !wide_view && (live || (widen_s <= 0 && !mock))) { fprintf(stderr, "ml-link: --view-wide-ring needs --view-wide, or --widen with the transmitter off\n"); return 2; }
    if ((mod != 2 && mod != 4 && mod != 6) || !tables || secs < 1u || secs > 3600u ||   /* (up to an hour: the Avatar mod's session) */ ant > 3u || rms <= 0 || rms > 2000 || fabs(carrier) > 2.0e6 ||
        fabs(period_us - 7163.05) > 5.0 || delay_us <= 1000.0 || delay_us >= period_us - 1000.0 || win_us < 5 || win_us > 300 ||
        hear < 1 || lose < 10 || row0_us < 500.0 || row0_us > 2000.0 || (view && (dump || wide_out)) || (view_dec && (!view || !view_dsp)) ||
        fabs(ml_hz) > 8.0e6 || view_delay < 0.0 || view_delay > 60.0 || raw_sweeps < 1 || raw_sweeps > 8 || (raw_out && !view) || (raw_long && (!raw_out || view_dec)) || (cap_out && (!view_dec || raw_out || cap_bank < 0 || cap_bank > 3 || cap_n < 1 || cap_n > 64 || cap_ant < 0 || cap_ant > 4 || cap_ant == 3)) || weigh < 0 || weigh > 6 || ml_ant < 0 || ml_ant > 2 || margin < 0 || margin > 20000 || (rb_out && (!view_dec || rb_row < 4 || rb_row > 46 || (rb_row & 1) || rb_n < 1 || rb_n > 32))) {
        fprintf(stderr, "usage: fpvos_view ml-link --tables=FILE [--seconds=1..120] [--period-us=X] [--delay-us=X] [--win-us=5..300] "
                        "[--hear=N] [--lose=N] [--vtx=HEX4] [--own=HEX7] [--settings=HEX3] [--quality=HEX2] [--carrier-hz=X] [--mhz=N] "
                        "[--ant=0..3] [--rms=X] [--live-tx [--tx-gain=N]] [--dump=FILE [--dump-at=S]] [--view|--view-now [--view-dsp=0|1] [--row0-us=X] [--view-out=FILE] "
                        "[--view-decode [--ml-hz=X]] [--view-delay=S] [--view-raw=FILE [--view-raw-sweeps=1..8] [--view-raw-long]] [--view-bank-capture=FILE [--view-bank=0..3] [--view-bank-n=1..64] [--view-bank-ant=0|1|2]] [--view-ant=0|1|2] [--view-readback=FILE [--view-readback-row=EVEN] [--view-readback-n=N]] [--view-dmem=FILE] [--view-save=FILE] [--view-margin=SAMPLES] [--view-gain-sweep=STEP,STEP,..] [--view-shift-sweep=N,N,..] [--view-skip-banks=MASK] [--view-pool=N]]\n");
        return 2;
    }
    mlk_ctx *c = calloc(1, sizeof *c);
    if (!c) return 1;
    if (mlb_load(&c->tb, tables) != 0) { fprintf(stderr, "ml-link: cannot read the tables %s\n", tables); return 1; }
    mll_init(&c->vrx, own, set, qual);
    c->vrx.top = mod / 2 + 1;                  /* 2 QPSK, 3 16-QAM, 4 64-QAM */
    c->dump_only_at = widen_rec > 0; c->widen_dry = !live;
    c->widen_s = widen_s; c->widen16_s = widen16_s; c->widen_rec = widen_rec;
    if (wide_view) period_us = MLK_T40;
    c->xw = wide_view; c->dsp20 = dsp20 || !view_dec; c->x_threads = x_threads; c->x_save_n = x_save_n;
    if (x_save && !(c->x_save = fopen(x_save, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", x_save); return 1; }
    if (x_raw && !(c->x_raw = fopen(x_raw, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", x_raw); return 1; }
    if (x_ring) {
        FILE *rf = fopen(x_ring, "rb");
        c->x_ring = malloc(716800u);
        c->x_ring_n = rf && c->x_ring ? fread(c->x_ring, 1, 716800u, rf) & ~127u : 0u;
        if (rf) fclose(rf);
        if (!c->x_ring_n) { fprintf(stderr, "ml-link: cannot read %s\n", x_ring); return 1; }
        c->x_rings[0] = c->x_rings[1] = c->x_ring;
        if (x_ring20) {
            FILE *nf = fopen(x_ring20, "rb"); uint8_t *nr = malloc(716800u);
            if (!nf || !nr || (fread(nr, 1, 716800u, nf) & ~127u) != c->x_ring_n) { fprintf(stderr, "ml-link: cannot read %s, or not as long\n", x_ring20); return 1; }
            fclose(nf); c->x_rings[0] = nr; c->x_ring = c->x_rings[c->xw];
        }
    }
    memcpy(c->vtx, vtx, 4);
    c->rd_keep = rd_keep; c->heat_add = live ? 0 : heat_add;
    for (int i = 0; i < MLB_LEN; i++) {
        const double ph = 2.0 * M_PI * carrier * i / MLK_TX_HZ;
        c->co[i] = (float)cos(ph);
        c->si[i] = (float)sin(ph);
    }
    c->rms = rms;
    c->fcc = fcc; c->auto_ch = auto_ch; c->move_slow = move_slow; c->x_spoil[0] = spoil[0]; c->x_spoil[1] = spoil[1]; c->x_spoil[2] = spoil[2]; c->x_spoil[3] = spoil[3]; c->stay = stay;
    c->ctl = ctl; c->lease = lease; c->dec_h = view_size == 720 ? 720 : 1080; c->dec_w = c->dec_h == 720 ? 1280 : 1920; c->level = 0;
    memcpy(c->hunt, hunt, sizeof c->hunt); c->hunt_n = hunt_n; c->hunt_each = hunt_each;
    pthread_mutex_init(&c->vo_mu, NULL); pthread_mutex_init(&c->lat_mu, NULL); pthread_mutex_init(&c->rd_mu, NULL); pthread_cond_init(&c->rd_cv, NULL);
    pthread_mutex_init(&c->osd_mu, NULL);
    c->osd_rows = MLO_ALL;
    c->osd_open = ctl && fpvos_osd_link_open(&c->osd_link, fpvos_run_root()) == 0;
    if (ctl) {
        c->cmd_seq = (uint16_t)(now_us() / 1000u % 50000u + 1u);   /* not the numbers of the run before */
        const int fl = fcntl(0, F_GETFL);
        if (fl < 0 || fcntl(0, F_SETFL, fl | O_NONBLOCK) != 0) { fprintf(stderr, "ml-link: --ctl: no orders can be read\n"); return 1; }
        c->rd_part = 99u;
        FILE *f = mock && bind_play ? fopen(bind_play, "rb") : NULL;
        if (f) {
            fseek(f, 0, SEEK_END); c->rd_play_n = (int)(ftell(f) / (4 * MLR_MOST)); fseek(f, 0, SEEK_SET);
            c->rd_play = malloc((size_t)c->rd_play_n * 4u * MLR_MOST);
            if (!c->rd_play || fread(c->rd_play, 4u * MLR_MOST, (size_t)c->rd_play_n, f) != (size_t)c->rd_play_n) return 1;
            fclose(f);
            if (late_n < c->rd_play_n) { c->late = late; c->late_n = late_n; }
        }
        for (int i = 0; i < 2; i++) if (!(c->rd_iq[i] = malloc(MLK_WIDE_HEAD + MLK_WIDE_PARTS * 61440u))) return 1;
        c->rd_th_on = pthread_create(&c->rd_th, NULL, rd_run, c) == 0;
    }
    c->period = period_us * AR8030_S2_TICKS_PER_US;
    c->vtx_off = (period_us - delay_us) * AR8030_S2_TICKS_PER_US;
    c->win = (int)lround(win_us * ML_RATE / 1e6);
    c->hear = hear;
    c->lose = lose; c->lost_at = lost_at; c->hurt = live ? 0 : leave_hurt; c->leave_us = live || leave_ms <= 0 ? 0u : 1000u * (uint64_t)leave_ms;
    c->last_state = -1;
    c->view = view;
    c->view_dsp = view_dsp;
    c->view_q8 = (uint32_t)llround(row0_us * AR8030_S2_TICKS_PER_US * 256.0);
    c->wide_ok = wide_ok; c->mock = mock; for (int i = 0; i < away_n; i++) { c->away_from[i] = away[2 * i]; c->away_for[i] = away[2 * i + 1]; } c->away_n = away_n; c->quick_ok = quick_ok; c->ear_ok = strcmp(ear_as, "0") != 0; if (c->ear_ok) snprintf(c->ear_as, sizeof c->ear_as, "%s", ear_as); for (int i = 0; i < mk_n; i++) { c->mk[i].at = mk[4 * i]; c->mk[i].hz = mk[4 * i + 1]; c->mk[i].w = mk[4 * i + 2]; c->mk[i].f = mk[4 * i + 3]; } c->mk_n = mk_n; c->fo_off = fo_off; c->drift = drift; mlw_want(&c->w, wide_first);
    if (film && (live || film_read(film) != 0)) { fprintf(stderr, "ml-link: --view-film=%s: %s\n", film, live ? "with the transmitter off only" : "cannot be read"); return 2; }
    if (x_play) {                               /* the right banks of a --view-wide-save file */
        FILE *pf = fopen(x_play, "rb"); uint32_t h[6];
        if (!pf || !(c->x_play = malloc(300u * MLWH_BYTES))) { fprintf(stderr, "ml-link: cannot read %s\n", x_play); return 1; }
        while (c->x_play_n < 300 && fread(h, sizeof h, 1, pf) == 1 && fread(c->x_play + (size_t)c->x_play_n * MLWH_BYTES, MLWH_BYTES, 1, pf) == 1) c->x_play_n += h[4] == 0u;
        fclose(pf);
        if (!c->x_play_n) { fprintf(stderr, "ml-link: no bank in %s\n", x_play); return 1; }
    }
    c->x_row0_q8 = (uint32_t)llround((row0_us + wide_row0) * AR8030_S2_TICKS_PER_US * 256.0);
    c->view_out = view_out;
    c->view_dec = view_dec;
    c->view_delay_us = (uint64_t)(view_delay * 1e6);
    c->rule = rule; c->plan_steps = c->plan_ant = -1;
    if (plan) {
        FILE *f = fopen(plan, "r"); char l[80];
        while (f && c->plan_n < 400 && fgets(l, sizeof l, f)) {
            int ant = -1; const int k = sscanf(l, "%lf %d %d %d %d %d", &c->plan[c->plan_n].at, &c->plan[c->plan_n].steps, &c->plan[c->plan_n].dsp, &c->plan[c->plan_n].rule, &c->plan[c->plan_n].rate, &ant);
            if (k >= 5) c->plan[c->plan_n++].ant = k == 6 && ant >= 0 && ant < 4 ? ant : -1;
        }
        if (f) fclose(f);
        if (!c->plan_n) { fprintf(stderr, "ml-link: no plan in %s\n", plan); return 1; }
    }
    if (joint && !(c->joint = fopen(joint, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", joint); return 1; }
    if (trace && !(c->trace = fopen(trace, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", trace); return 1; }
    c->raw_sweeps = raw_sweeps;
    c->raw_long = raw_long;
    c->weigh = weigh; c->fine = fine; c->part = part; c->cap_n = cap_n; c->cap_bank = cap_bank; c->cap_ant = cap_ant; c->ml_ant = ml_ant; c->margin = margin;
    c->skip = skip; c->pool = pool; c->mod = c->mod_dsp = mod; c->rate_on = (live || (mock && auto_ch)) && !fixed; c->mod_bench = mod_bench; c->busy_us = busy; mlr_want(&c->rate, mod, now_us()); c->agc = agc; c->bench = bench; c->follow = follow; c->four = four; c->noalign = noalign; c->late_make = late_make; c->cap_lost = cap_lost;
    c->shift_n = shift_n; for (int i = 0; i < shift_n; i++) c->shift[i] = shift[i];
    c->sweep_n = sweep_n; for (int i = 0; i < sweep_n; i++) c->sweep[i] = sweep[i] < 0 ? 0 : sweep[i] > 43 ? 43 : sweep[i];
    c->rb_n = rb_n; c->rb_row = rb_row; c->rb_pair = rb_pair;
    if (save_out && !(c->save = fopen(save_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", save_out); return 1; }
    if (c->save) { struct stat fs; c->save_pipe = fstat(fileno(c->save), &fs) == 0 && S_ISFIFO(fs.st_mode); if (c->save_pipe) (void)fcntl(fileno(c->save), F_SETPIPE_SZ, 1 << 20); }
    if (pts_out && !(c->pts = fopen(pts_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", pts_out); return 1; }
    if (dm_out && !(c->dm = fopen(dm_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", dm_out); return 1; }
    if (rb_out && !(c->rb = fopen(rb_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", rb_out); return 1; }
    if (cyc_out && !(c->cyc = fopen(cyc_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", cyc_out); return 1; }
    if (cap_out && !(c->cap = fopen(cap_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", cap_out); return 1; }
    if (raw_out && !(c->raw = fopen(raw_out, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", raw_out); return 1; }
    c->ml_step = (int32_t)llround(ml_hz / 22.4e6 * 4294967296.0);
    c->d_seq = -1;
    if (view_dec && mlp_init(&c->pics, mld_au, c) != 0) return 1;
    c->pics.film = c->x_play != NULL;
    if (view_out && !(c->v_keep = malloc(sizeof *c->v_keep * ML_VIEW_KEEP * ML_VIEW_WORDS))) return 1;
    c->slot_addr[0] = S2_TX_SLOT0;
    c->slot_addr[1] = S2_TX_SLOT1;
    printf("ml-link: own %02x%02x%02x%02x%02x%02x%02x, VTX %02x%02x%02x%02x, period %.3f us, VTX looked for %.2f us after our burst "
           "(+-%.0f), heard after %d, lost after %d; rms %.0f, carrier %+.1f Hz; %s\n",
           own[0], own[1], own[2], own[3], own[4], own[5], own[6], vtx[0], vtx[1], vtx[2], vtx[3], period_us, period_us - delay_us,
           win_us, hear, lose, rms, carrier, live ? "LIVE TRANSMIT" : "DRY RUN (transmitter stays off)");
    if (dump && !(c->dump = fopen(dump, "wb"))) { fprintf(stderr, "ml-link: cannot write %s\n", dump); return 1; }
    if (wide_out) {
        if (wide_n < 1 || wide_n > 72) { fprintf(stderr, "ml-link: --wide-n=1..72 (the file goes to /tmp, 32 MB)\n"); return 2; }
        c->wide_want = wide_n; c->wide_out = wide_out; c->wide_44 = wide_44; c->wide_q = wide_q; c->wide_loud = wide_loud; c->wide_lpf = wide_lpf;
        c->wide_every = wide_every > 0 ? (uint64_t)(wide_every * 1e6) : 0;
        if (!(c->wide = malloc((size_t)wide_n * (MLK_WIDE_HEAD + (MLK_WIDE_BYTES << wide_q))))) return 1;
    }
    if (dump) {
        c->ring = malloc(sizeof *c->ring * (MLK_PRE + MLK_POST));
        c->ringh = malloc(sizeof *c->ringh * (MLK_PRE + MLK_POST));
        if (!c->ring || !c->ringh) return 1;
    }

    size_t ap_len = 0, l1c_len = 0;
    uint8_t *ap = fpvos_load_ap_image(&ap_len), *l1c = fpvos_load_l1c_image(&l1c_len);
    int loaded = 0;
    if (ap && l1c) {
        const s2_load_plan plan = { .ap = ap, .ap_len = ap_len, .l1c = l1c, .l1c_len = l1c_len };
        loaded = fpvos_radio_load(&plan, &g_stop) == 0;
    }
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    int ok = loaded && s2_bridge_tune_5g(mhz, 0x104u, &rst, 5000) == 0 && fpvos_dsp_image_load() == 0;
    if (ok && scan_n) {
        mlk_scan_all(scan, scan_n, ant | S2_STREAM_F_RING | S2_STREAM_F_DDC, c->ch);
        const int at = mlc_at((int)mhz - 3), best = pick_ch ? mlc_best(c->ch, at, fcc, wide_first, MLC_BETTER, now_us()) : -1;
        if (best >= 0 && best != at) {
            printf("ml-link: %d MHz costs %.0f, %d MHz %.0f: calling there\n", (int)mhz - 3, at >= 0 ? mlc_cost(c->ch, at, fcc, wide_first, now_us()) : 999.0, ml_channels[best].mhz, mlc_cost(c->ch, best, fcc, wide_first, now_us()));
            mhz = (uint32_t)ml_channels[best].mhz + 3u;
            chan_set(&c->vrx, best);
            printf("ml-channel mhz=%d picked=1\n", ml_channels[best].mhz);
        }
        ok = s2_bridge_tune_5g(mhz, 0x104u, &rst, 5000) == 0;
    }
    if (ok && view && view_dsp && (!view_dec || mld_image_load(soft(c)) != 0)) {     /* the burst program, which comes in with the DSP's start */
        printf("ml-link: the DSP's burst program could not be staged: the bridge measures the rows itself\n");
        c->view_dsp = c->view_dec = 0;
    }
    if (ok && c->view_dec) printf("ml-link: Moonlight DSP decode staged (%s); the VTX looked for at %+.0f Hz\n", c->xw ? "ml_burst4w.bin, 40 MHz" : soft(c) ? "ml_burst4w.bin, 20 MHz" : "ml_burst4.bin, ml_cells.bin", ml_hz);
    printf("ml-link: radio %s, tuned to %u MHz %s\n", loaded ? "loaded" : "NOT loaded", mhz, ok ? "ok, DSP running" : "FAILED");
    if (ok && view) {   /* before the stream: opening takes a while, and the stream's heartbeat may not wait */
        c->vout = fpvos_video_open(FPVOS_CODEC_HEVC, c->dec_w, c->dec_h, c->lease);
        if (c->vout && follow == 2) fpvos_video_pace(c->vout);
        fpvos_video_show_ui(c->vout, 1);        /* the goggles' UI, and the session's card in it, over the picture: hidden before, so a session looked dead */
        printf("ml-link: HEVC %dx%d decoder and panel %s\n", c->dec_w, c->dec_h, c->vout ? "open (dark until pictures come)" : "NOT open");
        if (c->vout && c->view_dec) {
            pthread_mutex_init(&c->q_mu, NULL); pthread_cond_init(&c->q_cv, NULL);
            c->q_wait_key = 1;                  /* from a keyframe on */
            c->q_on = pthread_create(&c->q_th, NULL, mlq_run, c) == 0;
        }
    }
    const uint32_t sel = ant | S2_STREAM_F_RING | S2_STREAM_F_DDC;
    uint32_t got = 0;
    if (ok && c->view_dec && (soft(c) || c->widen_s > 0 || c->wide_ok)) {      /* the threads that correct: ahead of ordinary ones, behind the link */
        if (mlwh_start(&c->xp, c->x_threads, x_passes, 1) != 0) {     /* (then 20 MHz on the DSP) */
            printf("ml-link: no threads to correct with\n");
            if (c->wide_ok) c->wide_ok = 0, mlw_want(&c->w, 0);
            if (c->xw || c->widen_s > 0) ok = 0; else if (soft(c)) c->dsp20 = 1, ok = mld_image_load(0) == 0;
        }
        else c->xp.only = x_only, c->xp.plainly = x_plain, printf("ml-link: %d threads correct%s\n", c->xp.n, c->xp.plain ? ", at ordinary priority" : "");
    }

    if (ok && hunt_n) {
        c->hunting = 1; c->hunt_i = 0; c->hunt_left = 2 * hunt_n; c->hunt_view = c->view; if (c->view) c->view = 1;   /* (no Moonlight mode before it is found) */
        ok = hunt[0] == mhz;
    }
    if (ok && usb_test > 0) {                   /* what the USB link carries: the radio's raw stream, a slot of 65,536 bytes a millisecond, transmitter off */
        mlk_usb u; memset(&u, 0, sizeof u);
        const uint64_t t = now_us();
        const int sr = s2_bridge_stream_fiq_cb(ant, (uint32_t)usb_test * 1000u, mlk_usb_cb, &u, &g_stop, &got, 5000);
        const double sec = (double)(now_us() - t) / 1e6;
        printf("ml-usb: %u slots in %.3f s (%d): %.1f MB/s; %u missing, %u torn, longest wait %.1f ms\n", u.n, sec, sr, u.n * 65536.0 / sec / 1e6, u.gaps, u.torn, u.most / 1e3);
        ok = 0;
    }
again:
    if (c->hunting) { printf("ml-hunt mhz=%u\n", c->hunt[c->hunt_i]); fflush(stdout); }
    /* 1. half a second of listening: the stream's clock, and whether the VTX is sending already */
    c->t0_us = now_us();
    while (ok && !g_stop && now_us() - c->t0_us < (c->swap_t0 ? 100000u : 500000u))
        if (s2_bridge_stream_duplex(sel, 100u, mlk_slot_cb, c, mlk_pull_one, c, &g_stop, &got, 3000) != 0 && got == 0) break;
    ok = ok && c->have_slot;
    printf("ml-link: listened %u slots (missed %u): %u long bursts before our beacon\n", c->slots_seen, c->slots_missed, c->any);
    c->any_s = 0;

    /* 2. the schedule, on our own clock */
    if (ok) {
        s2_sched_cfg sc;
        memset(&sc, 0, sizeof sc);
        c->period_q8 = (uint32_t)llround(c->period * 256.0);
        sc.period_q8 = c->period_q8;
        sc.lat_total = (uint32_t)((int32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS + (int32_t)AR8030_S2_PRE_SLOT_ADVANCE);
        sc.burst_ticks = ar8030_s2_txdfe_burst_ticks_at(MLK_N, MLK_TX_HZ);
        sc.slot_addr[0] = c->slot_addr[0];
        sc.slot_addr[1] = c->slot_addr[1];
        sc.slot_nsamp[0] = sc.slot_nsamp[1] = MLK_N;
        static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
        static const uint32_t k_noop_desc[7] = { 0x383c0028u, 0x00000027u, 0x90000000u, 0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u };
        ar8030_s2_rfc_tx_prog prog;
        uint32_t td[2][AR8030_S2_TXDFE_DESC_WORDS];
        if (live) {
            ar8030_s2_rfc_tx_fe_opts fe;
            memset(&fe, 0, sizeof fe);
            fe.fem_bank1_en = 1u; fe.fem_bank1_tx = 0x57u; fe.fem_bank1_rx = 0x4bu;   /* as fpvos_join.c and ml-reply */
            fe.fem_bank2_en = 0u;
            fe.rx_mute = no_mute ? 0u : 1u;
            ok = ar8030_s2_build_rfc_tx_prog_ex(AR8030_S2_TX_5G_SPI_PORT, 1u, gain, 0x20u, sc.burst_ticks, &fe, &prog) == 0 &&
                 ar8030_s2_build_txdfe_desc(c->slot_addr[0], MLK_N, 0x50u, td[0]) == 0 &&
                 ar8030_s2_build_txdfe_desc(c->slot_addr[1], MLK_N, 0x51u, td[1]) == 0 &&
                 ar8030_s2_txdfe_rate(td[0], MLK_TX_HZ) == 0 && ar8030_s2_txdfe_rate(td[1], MLK_TX_HZ) == 0;
            sc.flags = S2_SCHED_F_LIVE | S2_SCHED_F_WAIT;
            sc.spi_words = prog.spi_words; sc.spi_cnt = prog.spi_count;
            sc.desc_words = prog.desc_words; sc.desc_cnt = prog.desc_count;
            sc.txdfe[0] = td[0]; sc.txdfe[1] = td[1];
        } else {
            sc.flags = act ? S2_SCHED_F_ACT : 0u;
            sc.spi_words = k_noop_spi; sc.spi_cnt = 2u;
            sc.desc_words = k_noop_desc; sc.desc_cnt = 7u;
        }
        s2_sched_tlm t;
        ok = ok && s2_bridge_sched_config(&sc, &t, 3000) == 0;
        /* What the listening read back is the last channel's schedule (--hunt), which the bridge has cleared only now: with it, burst 2
         * went over burst 0 before that was on air, and nothing was called on every second channel */
        memset(&c->tlm, 0, sizeof c->tlm);
        c->tlm_ok = 0;
        s2_tx_info txi;
        ok = ok && s2_bridge_tx_info(&txi, 2000) == 0;
        if (ok) {   /* the first two are made with a guess of their time (only their clock field uses it) */
            c->anchor = ar8030_unwrap_lin(ar8030_bb28_to_ticks(txi.bb_now), c->tick, 0) + (int64_t)llround(MLK_LEAD_US * AR8030_S2_TICKS_PER_US);
            for (uint32_t s = 0; ok && s < 2u; s++) {
                mlk_make(c, s);
                ok = s2_bridge_tx_stage_at(c->slot_addr[s], c->iq[s], MLK_N * 4u, 3000) == 0 && s2_bridge_sched_ready(s, s, NULL, 2000) == 0;
            }
            c->next_seq = 2u;
            ok = ok && s2_bridge_tx_info(&txi, 2000) == 0;   /* seq 0 goes on air MLK_LEAD_US from now */
            c->anchor = ar8030_unwrap_lin(ar8030_bb28_to_ticks(txi.bb_now), c->tick, 0) + (int64_t)llround(MLK_LEAD_US * AR8030_S2_TICKS_PER_US);
            if (c->mv.step == 2 && c->mv.keep) {     /* moved together: our calls go on in step. The radio's time is counted from anew with each stream, and wraps: which turn it is says the CPU's */
                const double est = (double)c->mv.tick + (double)(now_us() - c->mv.tick_us) * AR8030_S2_TICKS_PER_US;
                const int64_t bb = c->anchor - (int64_t)llround(MLK_LEAD_US * AR8030_S2_TICKS_PER_US), k = llround((est - (double)bb) / (double)MLK_WRAP), was = c->mv.anchor - k * MLK_WRAP;
                const double n = ceil((double)(c->anchor - was) / c->period);
                printf("ml-link: %6.2f s  our calls go on in step, %.0f cycles left out (the two clocks differ by %.2f ms)\n", mlk_secs(c), n - (double)(c->mv.seq), (est - (double)(bb + k * MLK_WRAP)) / AR8030_S2_TICKS_PER_US / 1e3);
                c->anchor = was + (int64_t)llround(n * c->period);
            }
            int64_t w = c->anchor % MLK_WRAP;
            if (w < 0) w += MLK_WRAP;
            ok = ok && s2_bridge_sched_start((uint32_t)w, fpvos_sched_anchor_word(0u, c->period_q8), 0u, &t, 2000) == 0;
        }
        c->chk = 0;   /* seq 0 is still to come */
        printf("ml-link: schedule %s: T=%.3f us, burst %u ticks; beacon from now, the VTX looked for in every cycle\n", ok ? "running" : "FAILED",
               period_us, sc.burst_ticks);
        c->started = ok;
        if (c->mv.step == 2) { c->mv.step = 3; c->mv.at = c->mv.there = now_us(); }
    }

    /* 3. run: one continuous stream (a heartbeat at least every 200 ms, or the L1C stops), ahead of ordinary threads */
    if (ok) {
        c->t0_us = now_us();
        c->next_print = c->t0_us + 1000000u;
        c->end_us = c->t0_us + (uint64_t)secs * 1000000u;
        c->dump_from = dump_at > 0 ? c->t0_us + (uint64_t)(dump_at * 1e6) : 0;
        c->wide_from = wide_out && wide_at > 0 ? c->t0_us + (uint64_t)(wide_at * 1e6) : 0;
        if (c->swap_t0) {                           /* the run's clock goes on */
            const uint64_t rec = c->t0_us + (uint64_t)(c->widen_rec * 1e6);
            c->t0_us = c->swap_t0; c->end_us = c->swap_end; c->dump_from = c->swap_df; c->wide_from = c->swap_wf; c->swap_t0 = 0;
            if (c->wide_on && c->widen_rec > 0) { if (c->wide) c->wide_from = rec; if (c->dump) c->dump_from = rec; }
            c->next_print = now_us() + 1000000u;
        }
        c->hop = 0; c->hunt_until = c->t0_us + (uint64_t)(c->hunt_each * 1e6); c->hunt_most = c->t0_us + 15000000u;
        struct sched_param rt = { .sched_priority = 3 };        /* the radio first; then the pictures' way through the decoder (2, video_out.c), then the error correction (1) */
        if (sched_setscheduler(0, SCHED_FIFO, &rt) != 0) (void)setpriority(PRIO_PROCESS, 0, -10);
        s2_stream_wait_ms = soft(c) ? 1 : 2;
        s2_stream_wake_fd = soft(c) && c->xp.jobs ? c->xp.wake : -1;
        int sr = s2_bridge_stream_duplex(sel, S2_DUPLEX_CONTINUOUS, mlk_slot_cb, c, mlk_pull_one, c, &g_stop, &got, 5000);
        rt.sched_priority = 0;
        (void)sched_setscheduler(0, SCHED_OTHER, &rt);
        if (c->hop && !g_stop) {                    /* --hunt: the next channel. The radio stays loaded, the panel open */
            s2_sched_tlm h;
            memset(&h, 0, sizeof h);
            const uint64_t t = now_us();
            const int stopped = s2_bridge_sched_stop(&h, 2000);
            usleep(5000);                           /* a beacon still on air ends on its own channel */
            c->hunt_left--;
            c->hunt_i = c->hunt_left ? (c->hunt_i + 1) % c->hunt_n : 0;
            hunt_fresh(c);
            ok = stopped == 0 && s2_bridge_tune_5g(c->hunt[c->hunt_i], 0x104u, &rst, 5000) == 0;
            printf("ml-link: not here (called %u times, missed %u, late %u); tuned to %u MHz %s after %u ms\n", h.fires, h.misses, h.late, c->hunt[c->hunt_i], ok ? "ok" : "FAILED", (unsigned)((now_us() - t) / 1000u));
            if (ok) goto again;
        }
        if (c->swap > 0 && !g_stop) {               /* --widen: the same channel, the other width's cycle */
            s2_sched_tlm h;
            memset(&h, 0, sizeof h);
            const uint64_t t = now_us(), t0 = c->t0_us, end = c->end_us, df = c->dump_from, wf = c->wide_from;
            c->mv.anchor = c->anchor + (int64_t)c->ear_lead * 4 * 96 / 35; if (!c->mv.tick_us) c->mv.tick_us = t, c->mv.tick = c->tick;
            const int stopped = s2_bridge_sched_stop(&h, 2000);
            usleep(5000);
            c->mv.seq = (double)h.fires + h.misses;
            period_us = c->swap;
            const int clk = c->clk_have;
            mlk_fresh(c);
            if (c->mv.step == 2 && c->mv.keep) {
                c->vrx.since = c->mv.since;                         /* still linked, unless it does not come */
                c->clk_have = clk;                                  /* the VTX's clock is still set by the calls before the move, and the radio's went on: the delay is measured on */
            }
            c->swap = 0; c->wide_on = period_us < 7000.0; c->mk_sum = 0;
            if (c->dist_n) c->dist_base = c->dist_m;            /* the place is another one at the other width or after a move: from there on as far as it was */
            c->dist_n = 0; c->dist_on_us = 0; c->x_right_us = c->v20_right_us = 0;
            memset(c->x_cyc, 0, sizeof c->x_cyc);
            c->period = period_us * AR8030_S2_TICKS_PER_US;     /* (from our call to its burst it is the same time at both) */
            c->swap_t0 = t0; c->swap_end = end; c->swap_df = df; c->swap_wf = wf;
            printf("ml-link: %6.2f s  the cycle is %.2f us from here (called %u times until now, missed %u, late %u)\n", (double)(t - t0) / 1e6, period_us, h.fires, h.misses, h.late);
            ok = stopped == 0;
            if (ok && c->mv.step == 2) {
                mhz = (uint32_t)ml_channels[c->mv.to].mhz + 3u;
                ok = s2_bridge_tune_5g(mhz, 0x104u, &rst, 5000) == 0;
                printf("ml-link: tuned to %u MHz %s, %.0f ms after the stream's end\n", mhz, ok ? "ok" : "FAILED", (double)(now_us() - t) / 1e3);
            }
            if (ok && c->view_dec) {                /* Moonlight mode is asked for anew once linked, with the other width's program */
                c->xw = c->wide_on; c->xw_sent = 0; if (c->x_ring) c->x_ring = c->x_rings[c->xw];
                c->view = c->widen_dry && !c->mock ? 2 : 1; c->view_asked = c->view_on = c->x_on = c->step_sent = c->four_sent = c->view_back = 0;
                c->mod_sent = 0; c->x_none = c->x_seek = c->x_read = 0; c->x_dead = c->x_like = 0u; c->x_ok = c->d_ok; c->x_ring_at = 0; c->v_cycles = 0; c->block_us = 0; c->ml_us = 0;
                if (c->widen_s > 0) { if (c->xw) { c->vrx.top = 4; c->mod = 6; } }
                else {                                  /* the full rate; after a loss for the signal's sake one less first */
                    if (c->mv.step == 2 && c->mv.keep) mlr_moved(&c->rate, MLR_SETTLE_MOVE, now_us()); else { mlr_want(&c->rate, c->rate.want, now_us()); c->slow_first = c->xw && c->again; }   /* (moved and still linked: the VTX sends as it did until it hears of another) */
                    if (!c->xw && c->w.weak && c->rate.want == 6) mlr_to(&c->rate, 4, now_us());
                    c->mod = c->rate.now; c->vrx.top = c->mod / 2 + 1;
                }
                if (soft(c)) c->rate.settle = MLR_SETTLE_NEW;         /* gains and the rows' place are found first: not the rate's fault */
                c->mod_mark = 0; c->mod_dsp = c->mod; mdt_new(&c->dt); c->rd_on = 0;
                mlp_reset(&c->pics);                                /* its pictures begin anew */
                const int rc = mld_image_load(soft(c));
                printf("ml-link: %6.2f s  the DSP's program for %d MHz %s, %.0f ms after the stream's end\n", (double)(now_us() - t0) / 1e6, c->xw ? 40 : 20, rc == 0 ? "staged" : "NOT staged", (double)(now_us() - t) / 1e3);
                ok = rc == 0;
            }
            if (ok) goto again;
        }
        if (now_us() < c->end_us && !g_stop) { fprintf(stderr, "ml-link: stream ended early (%d, %u slots)\n", sr, got); ok = 0;
            s2_l1c_stat why;                        /* 1 all sent, 2 told to, 3 no samples for 250 ms, 4 USB gone, 5 a slot not taken, 6 not started */
            if (s2_bridge_l1c_stat(&why, 1000) == 0) printf("ml-link: the bridge ended the stream because of %u (errors %u)\n", why.ap_tx_err >> 28, why.ap_tx_err & 0xfffffu);
            else printf("ml-link: the bridge does not answer\n"); }
        s2_l1c_stat st;
        if (s2_bridge_l1c_stat(&st, 1000) == 0 && (st.ap_tx_err >> 20 & 255u)) printf("ml-link: captures that gave nothing and were set going again: %u\n", st.ap_tx_err >> 20 & 255u);
        if (c->view_on) mlv_status(c); else mlk_status(c);
        if (c->view) printf("ml-view: Moonlight mode %s: %u cycles came, %u missing in between, %u left out by the bridge, %u resnapped; %u rows late in all\n",
                            c->view_on ? "ran" : c->view_asked ? "asked for, NO slot came" : "not asked for", c->v_cycles, c->v_gaps, c->v_skipped, c->v_resnaps, c->v_late);
        printf("ml-link: VTX seen in %u of %u cycles looked at; ended %s\n", c->seen, c->looked,
               c->vrx.since == -2 ? "waiting" : mll_state(&c->vrx) == 4 ? "in state 04 (linked)" : "while linking");
    }
    s2_sched_tlm t;
    uint32_t miss[3] = { 0u };
    if (c->started && s2_bridge_read_shm(FPVOS_SCHED_BASE + (uint32_t)offsetof(struct fpvos_sched, miss_slot), miss, sizeof miss, 1000) == 0 && (miss[0] | miss[1] | miss[2] >> 16))
        printf("ml-link: beacons left out because none was ready: %u (the one before still going out: %u), another was there: %u, too late for the request: %u\n", miss[0] & 0xffffu, miss[0] >> 16, miss[1], miss[2] >> 16);
    if (c->started) s2_bridge_sched_stop(&t, 2000);
    if (c->started) printf("ml-link: stopped: fired %u, missed %u, late %u, done %u; radio took %u writes, refused %u, held %u, heartbeat %u\n",
                           t.fires, t.misses, t.late, t.done, t.duplex_writes, t.duplex_rejects, t.txdfe_hold, t.heartbeat);
    mlk_write_dump(c);
    if (c->q_on) {
        pthread_mutex_lock(&c->q_mu); c->q_stop = 1; pthread_cond_signal(&c->q_cv); pthread_mutex_unlock(&c->q_mu);
        pthread_join(c->q_th, NULL);
        c->q_on = 0;
    }
    s2_stream_wake_fd = -1;
    mlwh_stop(&c->xp);
    if (c->x_raw) { fclose(c->x_raw); printf("ml-wide: %d slots written as they came\n", c->x_raw_n); }
    if (c->x_save) { fclose(c->x_save); printf("ml-wide: %d banks written\n", c->x_saved); }
    if (c->rd_th_on) {
        pthread_mutex_lock(&c->rd_mu); c->rd_stop = 1; pthread_cond_signal(&c->rd_cv); pthread_mutex_unlock(&c->rd_mu);
        pthread_join(c->rd_th, NULL);
    }
    if (c->view_dec) {
        for (int k = 0; k < 4; k++)
            printf("ml-decode: bank %d of the cycle: sent %u, unpacked %u, corrected %u, words failing %.1f a bank\n", k, c->d_kin[k], c->d_kseen[k], c->d_kok[k], c->d_kseen[k] ? (double)c->d_kbad[k] / c->d_kseen[k] : 0.0);
        printf("ml-decode: banks %u, corrected %u, video %u bytes, %u pictures made, %u dropped, %u slow at the panel, %u gaps in the bank numbers\n",
               c->d_banks, c->d_ok, c->d_video, c->d_pics, c->q_dropped, c->q_slow, c->d_gaps);
        printf("ml-still: over 60 ms without a new picture: %u times, %.2f s in all, the longest %.2f s\n", c->still_many, c->still_all, c->still_most);
        printf("ml-pics: blocks that came again and were missing, by how many behind the newest:"); for (int i = 0; i < 17; i++) if (c->pics.behind[i]) printf(" %d%s: %u", i, i == 16 ? " or more" : "", c->pics.behind[i]);
        printf("\n");
        printf("ml-pics: blocks %u, sent again %u (in time for a hole %u, too late %u), lost %u, used in part %u | pictures %u (%u key, %u of them mended), strips filled %u, not started %u, odd units %u\n", c->pics.blocks, c->pics.doubles, c->pics.mended, c->pics.late, c->pics.lost, c->pics.parts,
               c->pics.pictures, c->pics.keys, c->pics.keys_mended, c->pics.rows_filled, c->pics.waiting, c->pics.odd);
        printf("ml-lost: %u bursts not readable; in a row: 1 %u, 2 %u, 3 %u, 4 %u, more %u\n", c->lost_n, c->lost_runs[1], c->lost_runs[2], c->lost_runs[3], c->lost_runs[4], c->lost_runs[5]);
        mlp_free(&c->pics);
    }
    if (c->save) { fclose(c->save); printf("ml-decode: %u pictures saved\n", c->saved); }
    if (c->pts) { fclose(c->pts); printf("ml-points: %u banks written\n", c->pts_got); }
    if (c->dm) { fclose(c->dm); printf("ml-dmem: %u dumps written\n", c->dm_got); }
    if (c->rb) { fclose(c->rb); printf("ml-readback: %u written\n", c->rb_got); }
    if (c->cyc) fclose(c->cyc);
    if (c->joint) fclose(c->joint);
    if (c->trace) fclose(c->trace);
    if (c->cap) { fclose(c->cap); printf("ml-capture: %u banks written\n", c->cap_got); }
    if (c->raw) { fclose(c->raw); printf("ml-view: %u raw windows written (%u too late to copy)\n", c->raw_n, c->raw_late); }
    if (c->osd_open) fpvos_osd_link_close(&c->osd_link);
    if (c->vout) fpvos_video_close(c->vout);
    if (c->v_keep && c->view_out) {
        FILE *vf = fopen(c->view_out, "wb");
        const size_t okw = vf ? fwrite(c->v_keep, sizeof *c->v_keep * ML_VIEW_WORDS, c->v_kept, vf) : 0;
        if (vf) fclose(vf);
        printf("ml-view: %u cycles' numbers written to %s%s\n", c->v_kept, c->view_out, okw == c->v_kept ? "" : " FAILED");
    }
    if (c->wide && c->wide_got && !c->wide_every) {
        FILE *wf = fopen(c->wide_out, "wb");
        int whole = 0;
        if (wf) { whole = (int)fwrite(c->wide, MLK_WIDE_HEAD + (MLK_WIDE_BYTES << c->wide_q), (size_t)c->wide_got, wf); if (fclose(wf) != 0) whole = -1; }
        printf("ml-link: %d of %d snapshots written to %s%s\n", whole, c->wide_got, c->wide_out, whole == c->wide_got ? "" : " FAILED (memory full?)");
    } else if (c->wide) printf("ml-link: no snapshot came (asked %d, back %d)\n", c->wide_asked, c->wide_back);
    if (c->dump) fclose(c->dump);
    if (loaded) printf("ml-link: DJI's radio %s\n", fpvos_radio_stock() == 0 ? "restored" : "NOT restored");
    return ok && c->no_start < 3 ? 0 : 1;
}
