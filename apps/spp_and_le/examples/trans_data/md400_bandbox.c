/* SPDX-License-Identifier: Apache-2.0 */
/*
 * BandBox mode for the Nexfoot: drive a JBL BandBox Trio/Solo over BLE with
 * the amp's control frames (ported from bandbox-midi-bridge, bandbox.h and
 * effects.h).
 *
 * Pages (edit key short = next page: PRESET, FX 1, FX 2, LOOPER; edit key
 * double = leave the mode, only when not built BandBox-only):
 *   PRESET: prev, next, switch 3 short = tuner on/off, long = LOOPER,
 *           switch 4 short = FX 1, long = FX 2 (switches 3/4 act on release,
 *           long = held BB_LONG_MS); expression = guitar level
 *   FX 1: COM, MOD, DLY on/off (current preset), switch 4 = PRESET
 *   FX 2: GATE, WAH, REVERB on/off, switch 4 = PRESET
 *   LOOPER: rec/stop, play/pause, undo (twice within 700 ms = clear), switch 4 = PRESET
 * PRESET and the tuner draw on the DAW canvas (big preset name, big note and
 * cents meter); EFFECTS and LOOPER use the DAW cards.
 */
#include "system/includes.h"
#include "md400_bandbox.h"
#include "md400_display.h"

/* critical section shared with the BLE task (nests in the JL system lib) */
#define BB_LOCK()             local_irq_disable()
#define BB_UNLOCK()           local_irq_enable()

#define BB_PRESETS            27
#define BB_CHANNEL_TRIO       3
#define BB_CHANNEL_SOLO       1
#define BB_INPUT_GUITAR       2
#define BB_LEVEL_STEPS        32

#define F_HEARTBEAT           0x0002
#define F_TUNER               0x3100
#define F_TUNER_MEASURE       0x3106
#define F_LOOPER_CTRL         0x3140   /* 01 rec, 00 stop, 04 undo, 05 clear */
#define F_LOOPER_PLAY         0x3145   /* 03 play, 02 pause */
#define F_LOOPER_LAYERS       0x3148
#define F_MIXER_LEVEL         0x3406   /* channel, input type, level 0..32 */
#define F_PRESET_QUERY        0x3441
#define F_PRESET              0x3442   /* channel, preset 1..27 */
#define F_FX_DETAIL_QUERY     0x3443   /* preset -> amp answers 0x3444 */
#define F_FX_DETAIL           0x3444   /* saved preset detail (effect chain) */
#define F_FX_EFFECT           0x3445   /* effect change / report */
#define F_PAGE_IN_USE         0x3804   /* page, state: page 1 tuner, state 2 app */

#define BB_TX_SLOTS           12
#define BB_TX_MAX             20       /* fits ATT_MTU 23 (payload 20) */
#define BB_BIG_MAX            64       /* effect frames: needs a larger ATT MTU */
#define BB_TICK_MS            20
#define BB_EXPR_INTERVAL_MS   60
#define BB_ECHO_MASK_MS       600      /* ignore amp echoes right after our own change */
#define BB_CLEAR_WINDOW_MS    700      /* as the bridge: second undo press = clear */
#define BB_LONG_MS            600      /* switch 4 long press on PRESET = LOOPER */
#ifndef BB_USE_CANVAS
#define BB_USE_CANVAS         1   /* PRESET canvas; 0 = cards view (see bandbox/NOTES.md) */
#endif
#define BB_LINK_SETTLE_MS     2500     /* no canvas redraw right after the link (dev3-dev6 reboots) */

#define BB_FX_SLOTS           6        /* page 1: COM MOD DLY, page 2: GAT WAH RVB */
#define BB_FX_PER_PAGE        3
#define BB_FX_MAX_PARAMS      8
#define BB_NAME_MAX           24

#define C_BLACK   0x0000
#define C_WHITE   0xffff
#define C_GREY    0x8410
#define C_DARK    0x2104
#define C_ORANGE  0xfd20
#define C_GREEN   0x07e0
#define C_YELLOW  0xffe0
#define C_RED     0xf800
#define C_CYAN    0x07ff

enum { BB_PAGE_PRESET = 0, BB_PAGE_FX, BB_PAGE_LOOPER, BB_PAGE_COUNT };
enum { BB_VIEW_NONE = 0, BB_VIEW_CARDS, BB_VIEW_CANVAS };

const u8 md400_bb_service_uuid128[16] = {0x65, 0x78, 0x63, 0x65, 0x6c, 0x70, 0x6f, 0x69,
                                         0x6e, 0x74, 0x2e, 0x63, 0x6f, 0x6d, 0x00, 0x00};
const u8 md400_bb_write_uuid128[16]   = {0x65, 0x78, 0x63, 0x65, 0x6c, 0x70, 0x6f, 0x69,
                                         0x6e, 0x74, 0x2e, 0x63, 0x6f, 0x6d, 0x00, 0x02};
const u8 md400_bb_notify_uuid128[16]  = {0x65, 0x78, 0x63, 0x65, 0x6c, 0x70, 0x6f, 0x69,
                                         0x6e, 0x74, 0x2e, 0x63, 0x6f, 0x6d, 0x00, 0x01};

struct bb_tx {
    u8 len;
    u8 delay_ticks;   /* wait before sending this frame */
    u8 data[BB_TX_MAX];
};

static struct bb_tx bb_txq[BB_TX_SLOTS];
static u8 bb_tx_rp, bb_tx_wp, bb_tx_count;
static u8 bb_big[BB_BIG_MAX], bb_big_len;

static u8 bb_active, bb_linked, bb_bt_on = 1;
static u8 bb_page;
static u8 bb_channel = BB_CHANNEL_TRIO;
static char bb_amp_name[21];
static u8 bb_preset = 1;
static u8 bb_tuner_on;
static u8 bb_loop_rec, bb_loop_play;
static u32 bb_loop_act_ms, bb_undo_ms;
/* PRESET page: C and D are decided on release (short) or after BB_LONG_MS */
static u8 bb_hold_sw = 0xff, bb_hold_long;
static u32 bb_hold_ms;
static int bb_expr_level = -1, bb_expr_sent = -1;
static u32 bb_expr_ms;
static int bb_tuner_cents = 0x7fff;
static u8 bb_tuner_string;
static u16 bb_timer;
static u8 bb_dirty;
static u32 bb_link_ms;

/* effects of the current preset (slots COM, MOD, DLY), from 0x3444 */
struct bb_fx_slot {
    u8 present, algo, config, bypass, count;   /* bypass: 0 active, 1 bypassed */
    u8 params[BB_FX_MAX_PARAMS * 5];           /* id, f32 LE */
};
static const u8 bb_fx_ids[BB_FX_SLOTS] = {1, 5, 6, 0, 2, 7};
static u8 bb_fx_bank;                          /* effects page shown: 0 or 1 */
static struct bb_fx_slot bb_fx[BB_FX_SLOTS];
static u8 bb_fx_valid, bb_fx_preset_id, bb_fx_err;
static u8 bb_fx_req;
static u32 bb_fx_req_ms;
static char bb_preset_name[BB_NAME_MAX];       /* "" = unknown */

/* streaming parser of the (possibly fragmented) 0x3444 read reply */
enum { P_IDLE = 0, P_HDR, P_PID, P_GENRE, P_NLEN, P_NAME, P_SCOUNT, P_SHDR, P_PARAMS };
static struct {
    u8 st, i, nlen, slots_left;
    s8 store;
    u8 hdr[6];
    u8 sh[5];
    u16 rem, plen, pi;
    char name[BB_NAME_MAX];
} bbp;

/* canvas state: what is on screen */
static u8 bb_view;
static struct {
    u8 valid, tuner;
    char top[40];
    char body[BB_NAME_MAX + 4];
    s8 level;
    int needle_x;      /* tuner indicator, -1 = none */
    char cents[8];
    u8 foot;
} bb_cv;

/* ---- frames ------------------------------------------------------------------------- */

static u8 bb_frame_cmd(u8 *out, u8 cmd, u16 feature, const u8 *value, u16 vlen)
{
    u8 n = 0;
    u16 len = 4 + vlen;
    u16 i;

    out[n++] = 0x00; out[n++] = 0xDD;
    out[n++] = cmd;  out[n++] = 0x00;
    out[n++] = 0x01;                 /* count */
    out[n++] = 0x00;                 /* index */
    out[n++] = len & 0xff; out[n++] = len >> 8;
    out[n++] = feature & 0xff; out[n++] = feature >> 8;
    out[n++] = vlen & 0xff; out[n++] = vlen >> 8;
    for (i = 0; i < vlen; i++) {
        out[n++] = value[i];
    }
    return n;
}

static void bb_queue(u8 delay_ms, const u8 *data, u8 len)
{
    struct bb_tx *slot;

    if (!bb_linked || (len > BB_TX_MAX) || (bb_tx_count >= BB_TX_SLOTS)) {
        return;
    }
    slot = &bb_txq[bb_tx_wp];
    slot->len = len;
    slot->delay_ticks = (delay_ms + BB_TICK_MS - 1) / BB_TICK_MS;
    memcpy(slot->data, data, len);
    bb_tx_wp = (bb_tx_wp + 1) % BB_TX_SLOTS;
    bb_tx_count++;
}

static void bb_set(u8 delay_ms, u16 feature, const u8 *value, u8 vlen)
{
    u8 f[BB_TX_MAX];
    bb_queue(delay_ms, f, bb_frame_cmd(f, 0x02, feature, value, vlen));
}

static void bb_set1(u8 delay_ms, u16 feature, u8 v)
{
    bb_set(delay_ms, feature, &v, 1);
}

static void bb_read(u8 delay_ms, u16 feature)
{
    const u8 f[10] = {0x00, 0xDD, 0x01, 0x00, 0x01, 0x00, 0x02, 0x00,
                      (u8)(feature & 0xff), (u8)(feature >> 8)};
    bb_queue(delay_ms, f, sizeof(f));
}

static u8 bb_tx_gen;   /* bumped by bb_tx_flush: a send in flight is stale */

static void bb_tx_flush(void)
{
    bb_tx_rp = bb_tx_wp = bb_tx_count = 0;
    bb_big_len = 0;
    bb_tx_gen++;
}

/* Called unlocked from bb_tick: the frame is sent outside the lock (the BLE
 * stack may block) and dequeued only if no flush happened meanwhile. Slots
 * are not reused while queued (bb_queue refuses when full). */
static void bb_tx_pump(void)
{
    const u8 *data;
    u8 len, big, gen, rp;

    BB_LOCK();
    if (!bb_linked || (!bb_big_len && !bb_tx_count)) {
        BB_UNLOCK();
        return;
    }
    big = bb_big_len != 0;    /* a user effect change goes first */
    rp = bb_tx_rp;
    if (!big && bb_txq[rp].delay_ticks) {
        bb_txq[rp].delay_ticks--;
        BB_UNLOCK();
        return;
    }
    data = big ? bb_big : bb_txq[rp].data;
    len = big ? bb_big_len : bb_txq[rp].len;
    gen = bb_tx_gen;
    BB_UNLOCK();
    if (trans_bb_client_send(data, len) != 0) {
        return;          /* stack busy: retry next tick */
    }
    BB_LOCK();
    if (gen == bb_tx_gen) {
        if (big) {
            bb_big_len = 0;
        } else if (bb_tx_count && (bb_tx_rp == rp)) {
            bb_tx_rp = (bb_tx_rp + 1) % BB_TX_SLOTS;
            bb_tx_count--;
        }
    }
    BB_UNLOCK();
}

/* ---- effects ------------------------------------------------------------------------- */

static s8 bb_fx_index(u8 slot_id)
{
    u8 i;

    for (i = 0; i < BB_FX_SLOTS; i++) {
        if (bb_fx_ids[i] == slot_id) {
            return (s8)i;
        }
    }
    return -1;
}

static void bb_fx_request(u16 delay_ms)
{
    bb_fx_req = 1;
    bb_fx_req_ms = sys_timer_get_ms() + delay_ms;
}

static void bb_fx_invalidate(void)
{
    bb_fx_valid = 0;
    bb_fx_err = 0;
    bb_preset_name[0] = 0;
    bbp.st = P_IDLE;
}

static void bbp_begin_value(u16 vlen)
{
    bbp.rem = vlen;
    bbp.st = P_PID;
    bb_fx_valid = 0;
    memset(bb_fx, 0, sizeof(bb_fx));
}

static void bbp_next_slot(void)
{
    bbp.i = 0;
    bbp.st = P_SHDR;
    if (bbp.slots_left) {
        bbp.slots_left--;
    }
    if (!bbp.slots_left) {
        bbp.st = P_IDLE;
        if (!bbp.rem) {   /* exact length, as the bridge's parser */
            memcpy(bb_preset_name, bbp.name, sizeof(bb_preset_name));
            bb_fx_valid = 1;
            bb_dirty = 1;
        }
    }
}

static void bbp_feed(const u8 *p, u16 n)
{
    while (n--) {
        u8 b = *p++;

        if (bbp.st == P_IDLE) {
            return;
        }
        if (bbp.st == P_HDR) {   /* status:2 feature:2 vlen:2 */
            bbp.hdr[bbp.i++] = b;
            if (bbp.i == 6) {
                u16 feat = bbp.hdr[2] | (bbp.hdr[3] << 8);
                u16 vl = bbp.hdr[4] | (bbp.hdr[5] << 8);

                if ((feat != F_FX_DETAIL) || (vl < 4)) {
                    bbp.st = P_IDLE;
                    return;
                }
                bbp_begin_value(vl);
            }
            continue;
        }
        if (!bbp.rem) {          /* trailing bytes: not the layout we know */
            bbp.st = P_IDLE;
            return;
        }
        bbp.rem--;
        switch (bbp.st) {
        case P_PID:
            bb_fx_preset_id = b;
            bbp.st = P_GENRE;
            break;
        case P_GENRE:
            bbp.st = P_NLEN;
            break;
        case P_NLEN:
            bbp.nlen = b;
            bbp.i = 0;
            bbp.name[0] = 0;
            bbp.st = b ? P_NAME : P_SCOUNT;
            break;
        case P_NAME:
            if (bbp.i < BB_NAME_MAX - 1) {
                bbp.name[bbp.i] = ((b >= 0x20) && (b < 0x7f)) ? (char)b : '?';
                bbp.name[bbp.i + 1] = 0;
            }
            if (++bbp.i == bbp.nlen) {
                bbp.st = P_SCOUNT;
            }
            break;
        case P_SCOUNT:
            bbp.slots_left = b + 1;   /* bbp_next_slot() takes one */
            bbp_next_slot();
            break;
        case P_SHDR:
            bbp.sh[bbp.i++] = b;
            if (bbp.i == 5) {
                if (bbp.sh[4] > BB_FX_MAX_PARAMS) {
                    bbp.st = P_IDLE;
                    return;
                }
                bbp.store = bb_fx_index(bbp.sh[0]);
                if (bbp.store >= 0) {
                    struct bb_fx_slot *s = &bb_fx[bbp.store];

                    s->present = 1;
                    s->algo = bbp.sh[1];
                    s->config = bbp.sh[2];
                    s->bypass = bbp.sh[3];
                    s->count = bbp.sh[4];
                }
                bbp.plen = bbp.sh[4] * 5;
                bbp.pi = 0;
                if (bbp.plen) {
                    bbp.st = P_PARAMS;
                } else {
                    bbp_next_slot();
                }
            }
            break;
        case P_PARAMS:
            if (bbp.store >= 0) {
                bb_fx[bbp.store].params[bbp.pi] = b;
            }
            if (++bbp.pi == bbp.plen) {
                bbp_next_slot();
            }
            break;
        default:
            bbp.st = P_IDLE;
            return;
        }
    }
}

/* Amp-side 0x3445 report (or the echo of ours): channel, preset, change, slot,
 * algo, config, bypass, count, count * (id, f32). */
static void bb_fx_report(const u8 *v, u16 vl)
{
    s8 si;
    struct bb_fx_slot *s;
    u8 cnt;
    u8 i;
    u8 k;

    if ((vl < 8) || (v[0] != bb_channel) || !bb_fx_valid || (v[1] != bb_fx_preset_id)) {
        return;
    }
    si = bb_fx_index(v[3]);
    if ((si < 0) || !bb_fx[si].present) {
        return;
    }
    s = &bb_fx[si];
    if ((v[4] != 255) && ((v[4] != s->algo) || (v[5] != s->config))) {
        bb_fx_request(200);    /* model changed: the snapshot is stale */
        return;
    }
    if ((v[6] <= 1) && (s->bypass != v[6])) {
        s->bypass = v[6];
        bb_dirty = 1;
    }
    cnt = v[7];
    if (vl < 8 + (u16)cnt * 5) {
        return;
    }
    for (i = 0; i < cnt; i++) {
        const u8 *pv = v + 8 + i * 5;

        for (k = 0; k < s->count; k++) {
            if (s->params[k * 5] == pv[0]) {
                memcpy(&s->params[k * 5 + 1], pv + 1, 4);
            }
        }
    }
}

/* Toggle one effect: the app resends the slot with its full parameter list. */
static void bb_fx_toggle(u8 si)
{
    struct bb_fx_slot *s = &bb_fx[si];
    u8 v[8 + BB_FX_MAX_PARAMS * 5];
    u8 bypass;
    u8 cnt;
    u8 n;

    if (!bb_fx_valid) {
        bb_fx_request(50);
        return;
    }
    if (!s->present || bb_big_len) {
        return;
    }
    bypass = s->bypass ? 0 : 1;
    cnt = s->count;
    if (12 + 8 + cnt * 5 > trans_bb_client_payload()) {
        cnt = 0;   /* compact: bypass only, 20 bytes (amp acceptance unverified) */
    }
    v[0] = bb_channel;
    v[1] = bb_fx_preset_id;
    v[2] = 1;                  /* change: bypass */
    v[3] = bb_fx_ids[si];
    v[4] = s->algo;
    v[5] = s->config;
    v[6] = bypass;
    v[7] = cnt;
    memcpy(v + 8, s->params, cnt * 5);
    n = bb_frame_cmd(bb_big, 0x02, F_FX_EFFECT, v, 8 + cnt * 5);
    if (n > trans_bb_client_payload()) {
        bb_fx_err = 1;         /* ATT MTU too small for this frame */
        return;
    }
    bb_big_len = n;
    s->bypass = bypass;
}

/* ---- screen: cards ------------------------------------------------------------------- */

static void bb_text(u8 field, const char *s)
{
    md400_display_daw_set_text(field, (const u8 *)s, strlen(s));
}

static void bb_card(u8 card, const char *label, const char *value, u16 color, u8 lit, u8 meter)
{
    bb_text(MD400_DISPLAY_DAW_FIELD_LABEL1 + card - 1, label);
    bb_text(MD400_DISPLAY_DAW_FIELD_VALUE1 + card - 1, value);
    md400_display_daw_set_card(card, meter, color,
                               (lit ? MD400_DISPLAY_DAW_FLAG_LIT : 0) |
                               (meter ? MD400_DISPLAY_DAW_FLAG_METER : 0));
}

static void bb_use_view(u8 view)
{
    if (bb_view == view) {
        return;
    }
    md400_display_daw_reset();          /* also leaves canvas mode */
    md400_display_daw_app_name("BandBox");
    md400_display_daw_set_accent(C_ORANGE);
    bb_view = view;
    bb_cv.valid = 0;
}

static const char *bb_status(void)
{
    if (!bb_bt_on) {
        return "BT OFF";
    }
    if (!bb_linked) {
        return "SCAN";
    }
    if (bb_tuner_on) {
        return "TUNER";
    }
    if (bb_fx_err && (bb_page == BB_PAGE_FX)) {
        return "MTU ERR";
    }
    return (bb_page == BB_PAGE_PRESET) ? "PRESET" :
           (bb_page == BB_PAGE_FX) ? (bb_fx_bank ? "FX 2" : "FX 1") : "LOOPER";
}

static void bb_draw_cards(void)
{
    static const char *const fx_names[BB_FX_SLOTS] = {"COMP", "MOD", "DELAY", "GATE", "WAH", "REV"};
    static const u16 fx_colors[BB_FX_SLOTS] = {C_CYAN, 0xf81f, C_GREEN, C_GREY, C_YELLOW, 0x5d1f};
    u8 i;

    bb_use_view(BB_VIEW_CARDS);
    if ((bb_page != BB_PAGE_LOOPER) && bb_preset_name[0]) {
        bb_text(MD400_DISPLAY_DAW_FIELD_TITLE, bb_preset_name);
    } else {
        bb_text(MD400_DISPLAY_DAW_FIELD_TITLE, bb_linked ? bb_amp_name : "BandBox");
    }
    bb_text(MD400_DISPLAY_DAW_FIELD_STATUS, bb_status());
    if (bb_page == BB_PAGE_PRESET) {
        static const char notes[7] = {'-', 'E', 'B', 'G', 'D', 'A', 'E'};
        u8 prev = (bb_preset <= 1) ? BB_PRESETS : bb_preset - 1;
        u8 next = (bb_preset >= BB_PRESETS) ? 1 : bb_preset + 1;
        int c = bb_tuner_cents;
        int a = (c < 0) ? -c : c;
        char v[12];

        sprintf(v, "%u", prev);
        bb_card(1, "PREV", v, 0x39e7, 0, 0);
        sprintf(v, "%u", next);
        bb_card(2, "NEXT", v, 0x39e7, 0, 0);
        if (bb_tuner_on && (c != 0x7fff) && (bb_tuner_string >= 1) && (bb_tuner_string <= 6)) {
            /* sign by hand: the vendor printf may not support "%+d" */
            sprintf(v, "%c %c%d", notes[bb_tuner_string], (c < 0) ? '-' : '+', a);
            bb_card(3, "TUN/LP", v, (a < 5) ? C_GREEN : (a < 15) ? C_YELLOW : C_RED, 1, 0);
        } else if (bb_tuner_on) {
            bb_card(3, "TUN/LP", "--", C_CYAN, 1, 0);
        } else {
            sprintf(v, "P%u", bb_preset);
            bb_card(3, "TUN/LP", v, C_CYAN, 0, 0);
        }
        if (bb_expr_level >= 0) {
            sprintf(v, "%d", bb_expr_level);
        } else {
            strcpy(v, "-");
        }
        bb_card(4, "FX1/2", v, C_ORANGE, 0,
                (bb_expr_level >= 0) ? (u8)(bb_expr_level * 127 / BB_LEVEL_STEPS) : 0);
        return;
    }
    if (bb_page == BB_PAGE_FX) {
        for (i = 0; i < BB_FX_PER_PAGE; i++) {
            u8 k = bb_fx_bank * BB_FX_PER_PAGE + i;
            const char *v;
            u8 on = 0;

            if (!bb_fx_valid) {
                v = "...";
            } else if (!bb_fx[k].present) {
                v = "-";
            } else {
                on = !bb_fx[k].bypass;
                v = on ? "ON" : "OFF";
            }
            bb_card(i + 1, fx_names[k], v, fx_colors[k], on, 0);
        }
    } else {
        bb_card(1, "REC", bb_loop_rec ? "REC" : "STOP", C_RED, bb_loop_rec, 0);
        bb_card(2, "PLAY", bb_loop_play ? "PLAY" : "PAUSE", C_GREEN, bb_loop_play, 0);
        bb_card(3, "UNDO", "x2 CLR", C_YELLOW, 0, 0);
    }
    bb_card(4, "PRESET", "", 0x39e7, 0, 0);
}

/* ---- screen: canvas (DAW_DRAW ops, 320 x 176) ----------------------------------------- */
/* Disabled: with the amp linked, canvas drawing rebooted the pedal at random
 * (dev3-dev8: after the link, after preset changes, on FX -> PRESET), while
 * the card view (dev1) is stable. Kept for a later look with a serial log. */
#if BB_USE_CANVAS

static u8 bb_ops[64];   /* one ring record; the drain buffer is 64 bytes */
static u8 bb_ops_n;

static void bb_ops_flush(void)
{
    if (bb_ops_n) {
        if (!md400_display_daw_draw_push(bb_ops, bb_ops_n)) {
            bb_cv.valid = 0;   /* ring full: repaint everything later */
        }
        bb_ops_n = 0;
    }
}

static u8 *bb_ops_room(u8 need)
{
    u8 *p;

    if (bb_ops_n + need > sizeof(bb_ops)) {
        bb_ops_flush();
    }
    p = bb_ops + bb_ops_n;
    bb_ops_n += need;
    return p;
}

static void bb_u14(u8 *p, int v)
{
    if (v < 0) {
        v = 0;
    }
    p[0] = (v >> 7) & 0x7f;
    p[1] = v & 0x7f;
}

static void bb_rgb(u8 *p, u16 c)
{
    p[0] = c >> 11;
    p[1] = (c >> 5) & 0x3f;
    p[2] = c & 0x1f;
}

static void bb_op_rect(int x, int y, int w, int h, u16 c)
{
    u8 *p = bb_ops_room(12);

    p[0] = 0x11;
    bb_u14(p + 1, x);
    bb_u14(p + 3, y);
    bb_u14(p + 5, w);
    bb_u14(p + 7, h);
    bb_rgb(p + 9, c);
}

static void bb_op_text(int x, int y, u8 scale, u16 fg, u16 bg, const char *t)
{
    u8 n = strlen(t);
    u8 *p;

    if (n > 40) {
        n = 40;
    }
    p = bb_ops_room(13 + n);
    p[0] = 0x12;
    bb_u14(p + 1, x);
    bb_u14(p + 3, y);
    p[5] = scale;
    bb_rgb(p + 6, fg);
    bb_rgb(p + 9, bg);
    p[12] = n;
    memcpy(p + 13, t, n);
}

/* dst = a + sep + b, truncated to size (no snprintf in the vendor libc) */
static void bb_join(char *dst, u8 size, const char *a, char sep, const char *b)
{
    u8 n = 0;

    while (*a && (n + 1 < size)) {
        dst[n++] = *a++;
    }
    if (sep && (n + 1 < size)) {
        dst[n++] = sep;
    }
    while (b && *b && (n + 1 < size)) {
        dst[n++] = *b++;
    }
    dst[n] = 0;
}

static int bb_text_w(const char *t, u8 scale)
{
    int n = strlen(t);

    return n ? n * 6 * scale - scale : 0;
}

static void bb_op_text_c(int y, u8 scale, u16 fg, u16 bg, const char *t)
{
    bb_op_text((320 - bb_text_w(t, scale)) / 2, y, scale, fg, bg, t);
}

static void bb_cv_top(void)
{
    char t[40];
    const char *title = bb_linked ? bb_amp_name : "BandBox";
    const char *st = bb_status();

    bb_join(t, sizeof(t), title, '|', st);
    if (bb_cv.valid && !strcmp(t, bb_cv.top)) {
        return;
    }
    strcpy(bb_cv.top, t);
    bb_op_rect(0, 0, 320, 28, C_DARK);
    bb_join(t, 15, title, 0, NULL);
    bb_op_text(8, 7, 2, C_WHITE, C_DARK, t);
    bb_op_text(312 - bb_text_w(st, 2), 7, 2, C_ORANGE, C_DARK, st);
    bb_ops_flush();
}

static void bb_cv_foot(void)
{
    static const char *const labels[4] = {"PREV", "NEXT", "TUN/LP", "FX1/2"};
    u8 foot = bb_tuner_on ? 1 : 0;
    u8 i;

    if (bb_cv.valid && (bb_cv.foot == foot)) {
        return;
    }
    bb_cv.foot = foot;
    bb_op_rect(0, 140, 320, 36, C_BLACK);
    bb_op_rect(0, 140, 320, 1, C_DARK);
    for (i = 0; i < 4; i++) {
        u16 fg = ((i == 2) && foot) ? C_GREEN : C_GREY;

        bb_op_text(i * 80 + (80 - bb_text_w(labels[i], 2)) / 2, 152, 2, fg, C_BLACK, labels[i]);
        if (i == 1) {
            bb_ops_flush();
        }
    }
    bb_ops_flush();
}

static void bb_cv_preset(void)
{
    char t[BB_NAME_MAX + 4];
    char num[4];
    const char *name;
    u8 scale;
    s8 level = (s8)bb_expr_level;
    int w;

    /* body: preset number and name */
    sprintf(num, "%u", (unsigned)bb_preset);
    bb_join(t, sizeof(t), num, '|', bb_preset_name);
    if (!bb_cv.valid || strcmp(t, bb_cv.body)) {
        strcpy(bb_cv.body, t);
        bb_op_rect(0, 30, 320, 40, C_BLACK);
        bb_ops_flush();
        bb_op_rect(0, 70, 320, 40, C_BLACK);
        bb_ops_flush();
        /* one line "N - Name": scale 3 when it fits the 312 px, else scale 2
         * truncated to 26 chars (the dev3-dev8 reboots were the task race) */
        bb_join(t, sizeof(t), num, ' ', bb_preset_name[0] ? "- " : "- ...");
        bb_join(t, sizeof(t), t, 0, bb_preset_name);
        scale = (bb_text_w(t, 3) <= 312) ? 3 : 2;
        if (bb_text_w(t, scale) > 312) {
            t[26] = 0;
        }
        name = t;
        bb_op_text_c(70 - (7 * scale) / 2, scale, bb_preset_name[0] ? C_WHITE : C_GREY, C_BLACK, name);
        bb_ops_flush();
    }
    /* expression level bar */
    if (!bb_cv.valid || (bb_cv.level != level)) {
        bb_cv.level = level;
        bb_op_rect(0, 112, 320, 26, C_BLACK);
        bb_op_text(8, 116, 2, C_GREY, C_BLACK, "VOL");
        w = (level > 0) ? (level * 256) / BB_LEVEL_STEPS : 0;
        bb_op_rect(56, 118, 256, 10, C_DARK);
        if (w) {
            bb_op_rect(56, 118, w, 10, C_ORANGE);
        }
        bb_ops_flush();
    }
}

static void bb_cv_tuner(void)
{
    static const char notes[7] = {'-', 'E', 'B', 'G', 'D', 'A', 'E'};
    char t[8];
    u8 sig = (bb_tuner_cents != 0x7fff) && (bb_tuner_string >= 1) && (bb_tuner_string <= 6);
    int c = bb_tuner_cents;
    int a = (c < 0) ? -c : c;
    u16 col = !sig ? C_GREY : (a < 5) ? C_GREEN : (a < 15) ? C_YELLOW : C_RED;
    int x;

    if (!bb_cv.valid) {
        bb_op_rect(10, 104, 300, 12, C_DARK);
        bb_op_rect(159, 98, 2, 24, C_WHITE);
        bb_ops_flush();
        bb_cv.needle_x = -1;
        bb_cv.cents[0] = 0;
        bb_cv.body[0] = 0;
    }
    /* body: note letter and string number */
    t[0] = notes[sig ? bb_tuner_string : 0];
    t[1] = '0' + (sig ? bb_tuner_string : 0);
    t[2] = !sig ? 'n' : (a < 5) ? 'g' : (a < 15) ? 'y' : 'r';   /* colour in the cache key */
    t[3] = 0;
    if (strcmp(t, bb_cv.body)) {
        strcpy(bb_cv.body, t);
        bb_op_rect(0, 30, 320, 66, C_BLACK);
        t[1] = 0;
        bb_op_text(140, 36, 8, col, C_BLACK, t);
        if (sig) {
            t[0] = '0' + bb_tuner_string;
            bb_op_text(200, 72, 3, C_GREY, C_BLACK, t);
        }
        bb_ops_flush();
    }
    /* needle */
    if (c > 50) {
        c = 50;
    } else if (c < -50) {
        c = -50;
    }
    x = sig ? 160 + c * 3 : -1;
    if (x != bb_cv.needle_x) {
        if (bb_cv.needle_x >= 0) {   /* erase the old one */
            bb_op_rect(bb_cv.needle_x - 4, 98, 8, 24, C_BLACK);
            bb_op_rect(bb_cv.needle_x - 4, 104, 8, 12, C_DARK);
            bb_op_rect(159, 98, 2, 24, C_WHITE);
        }
        if (x >= 0) {
            bb_op_rect(x - 4, 98, 8, 24, col);
        }
        bb_cv.needle_x = x;
        bb_ops_flush();
    }
    /* cents text, fixed width so the background paints over the old one */
    if (!sig) {
        strcpy(t, "     ");
    } else if (a < 5) {
        strcpy(t, " OK  ");
    } else {
        u8 v = (a > 50) ? 50 : (u8)a;

        strcpy(t, "     ");
        t[0] = (bb_tuner_cents < 0) ? '-' : '+';
        if (v >= 10) {
            t[1] = '0' + v / 10;
            t[2] = '0' + v % 10;
        } else {
            t[1] = '0' + v;
        }
    }
    if (strcmp(t, bb_cv.cents)) {
        strcpy(bb_cv.cents, t);
        bb_op_text_c(124, 2, col, C_BLACK, t);
        bb_ops_flush();
    }
}

static void bb_draw_canvas(void)
{
    u8 tuner = bb_tuner_on;

    bb_use_view(BB_VIEW_CANVAS);
    if (bb_cv.valid && (bb_cv.tuner != tuner)) {
        bb_cv.valid = 0;
    }
    if (!bb_cv.valid) {
        int y;

        /* full clear in strips: one short record per ring entry, so the
         * drain can stop between them (a single 320x176 fill blocks long) */
        for (y = 0; y < 176; y += 44) {
            bb_op_rect(0, y, 320, 44, C_BLACK);
            bb_ops_flush();
        }
    }
    bb_cv.tuner = tuner;
    bb_cv_top();
    if (tuner) {
        bb_cv_tuner();
    } else {
        bb_cv_preset();
    }
    bb_cv_foot();
    bb_cv.valid = 1;
    bb_ops_flush();
}

#endif /* BB_USE_CANVAS */

static void bb_draw(void)
{
    bb_dirty = 0;
    if (!bb_active) {
        return;
    }
#if BB_USE_CANVAS
    if (bb_page == BB_PAGE_PRESET) {
        bb_draw_canvas();
        return;
    }
#endif
    bb_draw_cards();
}

/* ---- actions ------------------------------------------------------------------------- */

static void bb_select_preset(u8 preset)
{
    u8 v[2];

    bb_preset = preset;
    v[0] = bb_channel;
    v[1] = preset;
    bb_set(0, F_PRESET, v, 2);
    bb_fx_invalidate();
    bb_fx_request(800);
}

static void bb_tuner(u8 on)
{
    u8 v[2] = {1, 0};

    bb_tuner_on = on;
    bb_tuner_cents = 0x7fff;
    if (on) {   /* same order as the JBL One app: claim the page, then start */
        v[1] = 2;
        bb_set(0, F_PAGE_IN_USE, v, 2);
        /* the app reads instrument, mode, string and reference before starting */
        bb_read(150, 0x3102);
        bb_read(100, 0x3101);
        bb_read(100, 0x3104);
        bb_read(100, 0x3103);
        bb_set1(100, F_TUNER, 1);
    } else {
        bb_set1(0, F_TUNER, 0);
        bb_set(150, F_PAGE_IN_USE, v, 2);
    }
}

static void bb_set_page(u8 page)
{
    if (bb_tuner_on) {
        bb_tuner(0);
    }
    bb_page = page;
    if ((page == BB_PAGE_FX) && !bb_fx_valid) {
        bb_fx_request(50);
    }
    bb_dirty = 1;
}

static void md400_bb_switch_press_l(u8 sw)
{
    if (!bb_active) {
        return;
    }
    if ((bb_page == BB_PAGE_PRESET) && (sw >= 2)) {
        /* C: short tuner, long LOOPER. D: short FX 1, long FX 2 */
        bb_hold_sw = sw;
        bb_hold_long = 0;
        bb_hold_ms = sys_timer_get_ms();
        return;
    }
    if (sw == 3) {
        bb_set_page(BB_PAGE_PRESET);
        return;
    }
    if (!bb_linked) {
        return;
    }
    if (bb_page == BB_PAGE_PRESET) {
        switch (sw) {
        case 0: bb_select_preset((bb_preset <= 1) ? BB_PRESETS : bb_preset - 1); break;
        case 1: bb_select_preset((bb_preset >= BB_PRESETS) ? 1 : bb_preset + 1); break;
        default: break;
        }
    } else if (bb_page == BB_PAGE_FX) {
        bb_fx_toggle(bb_fx_bank * BB_FX_PER_PAGE + sw);
    } else {
        bb_loop_act_ms = sys_timer_get_ms();
        switch (sw) {
        case 0:
            bb_loop_rec = !bb_loop_rec;
            if (!bb_loop_rec) {      /* first take closed: the loop plays */
                bb_loop_play = 1;
            }
            bb_set1(0, F_LOOPER_CTRL, bb_loop_rec ? 0x01 : 0x00);
            break;
        case 1:
            bb_loop_play = !bb_loop_play;
            bb_set1(0, F_LOOPER_PLAY, bb_loop_play ? 0x03 : 0x02);
            break;
        case 2:
            if (bb_undo_ms && ((u32)(bb_loop_act_ms - bb_undo_ms) < BB_CLEAR_WINDOW_MS)) {
                bb_undo_ms = 0;
                bb_loop_rec = bb_loop_play = 0;
                bb_set1(0, F_LOOPER_CTRL, 0x05);
            } else {
                bb_undo_ms = bb_loop_act_ms ? bb_loop_act_ms : 1;
                bb_set1(0, F_LOOPER_CTRL, 0x04);
            }
            break;
        default:
            break;
        }
    }
    bb_dirty = 1;
}

static void md400_bb_switch_release_l(u8 sw)
{
    u8 long_done = bb_hold_long;

    if (!bb_active || (sw != bb_hold_sw)) {
        return;
    }
    bb_hold_sw = 0xff;
    if (long_done || (bb_page != BB_PAGE_PRESET)) {
        return;
    }
    if (sw == 3) {
        bb_fx_bank = 0;
        bb_set_page(BB_PAGE_FX);
    } else if (bb_linked) {
        bb_tuner(!bb_tuner_on);
        bb_dirty = 1;
    }
}

static void md400_bb_edit_short_l(void)
{
    if (!bb_active) {
        return;
    }
    bb_hold_sw = 0xff;
    /* PRESET -> FX 1 -> FX 2 -> LOOPER -> PRESET */
    if ((bb_page == BB_PAGE_FX) && !bb_fx_bank) {
        bb_fx_bank = 1;
        bb_dirty = 1;
        return;
    }
    if (bb_page == BB_PAGE_PRESET) {
        bb_fx_bank = 0;
    }
    bb_set_page((bb_page + 1) % BB_PAGE_COUNT);
}

static void md400_bb_expression_l(u8 value7)
{
    if (!bb_active) {
        return;
    }
    bb_expr_level = (value7 > 127 ? 127 : value7) * BB_LEVEL_STEPS / 127;
}

u8 md400_bb_led_mask(void)
{
    u8 i;
    u8 m = 0;

    if (!bb_active || !bb_linked) {
        return 0;
    }
    if (bb_page == BB_PAGE_PRESET) {
        return bb_tuner_on ? BIT(2) : 0;
    }
    if (bb_page == BB_PAGE_FX) {
        for (i = 0; bb_fx_valid && (i < BB_FX_PER_PAGE); i++) {
            const struct bb_fx_slot *f = &bb_fx[bb_fx_bank * BB_FX_PER_PAGE + i];

            if (f->present && !f->bypass) {
                m |= BIT(i);
            }
        }
        return m;
    }
    return (bb_loop_rec ? BIT(0) : 0) | (bb_loop_play ? BIT(1) : 0);
}

/* ---- notifications -------------------------------------------------------------------- */

/* Standard tuning, string 1 (high E) .. 6 (low E), in 0.1 Hz. */
static const u16 bb_string_hz10[7] = {0, 3296, 2469, 1960, 1468, 1100, 824};

static void bb_tuner_measure(const u8 *v)
{
    float hz;
    float target;

    memcpy(&hz, v, 4);
    bb_tuner_string = v[4];
    if (!v[9] || (bb_tuner_string < 1) || (bb_tuner_string > 6) || (hz <= 0.0f)) {
        bb_tuner_cents = 0x7fff;
        return;
    }
    target = bb_string_hz10[bb_tuner_string] / 10.0f;
    /* cents ~ 3462.5 * (f - t) / (f + t), close enough within a semitone */
    bb_tuner_cents = (int)(3462.5f * (hz - target) / (hz + target));
    if (bb_tuner_cents > 99) {
        bb_tuner_cents = 99;
    } else if (bb_tuner_cents < -99) {
        bb_tuner_cents = -99;
    }
}

static void bb_handle_notify(const u8 *d, u16 n)
{
    u16 cmd;
    u16 o;
    u8 quiet;

    if ((n < 8) || (d[0] != 0x00) || (d[1] != 0xDD)) {
        return;
    }
    cmd = d[2] | (d[3] << 8);
    if (cmd == 4) {
        return;
    }
    /* fragmented reply (count > 1): header, then raw chunks of
     * status:2 feature:2 vlen:2 value. Only the preset detail is that long. */
    if (((cmd == 1) || (cmd == 3)) && (d[4] > 1)) {
        if (d[5] == 0) {
            bbp.st = P_HDR;
            bbp.i = 0;
        }
        bbp_feed(d + 8, n - 8);
        return;
    }
    quiet = (u32)(sys_timer_get_ms() - bb_loop_act_ms) < BB_ECHO_MASK_MS;
    /* payload after header(8) + status(2): repeated feature:2 vlen:2 value */
    for (o = 10; o + 4 <= n;) {
        u16 feat = d[o] | (d[o + 1] << 8);
        u16 vl = d[o + 2] | (d[o + 3] << 8);
        const u8 *v = d + o + 4;

        if (o + 4 + vl > n) {
            break;
        }
        if ((feat == F_HEARTBEAT) && (cmd == 3)) {
            u8 f[BB_TX_MAX];
            bb_queue(0, f, bb_frame_cmd(f, 0x04, F_HEARTBEAT, NULL, 0));
        } else if ((feat == F_PRESET) && (vl >= 2) && (v[0] == bb_channel) &&
                   (v[1] >= 1) && (v[1] <= BB_PRESETS)) {
            if ((bb_preset != v[1]) || (!bb_fx_valid && !bb_fx_req)) {
                bb_preset = v[1];
                bb_fx_invalidate();
                bb_fx_request(300);
                bb_dirty = 1;
            }
        } else if (((cmd == 1) || (cmd == 3)) && (feat == F_FX_DETAIL) && (vl >= 4)) {
            bbp_begin_value(vl);
            bbp_feed(v, vl);
        } else if (((cmd == 1) || (cmd == 3)) && (feat == F_FX_EFFECT)) {
            bb_fx_report(v, vl);
        } else if ((feat == F_TUNER_MEASURE) && (vl == 10)) {
            bb_tuner_measure(v);
            bb_dirty = 1;
        } else if ((feat == F_PAGE_IN_USE) && (vl >= 2) && (v[0] == 1) && (v[1] != 2) && bb_tuner_on) {
            bb_tuner_on = 0;      /* tuner closed on the amp */
            bb_dirty = 1;
        } else if (((cmd == 1) || (cmd == 3)) && (vl >= 1) && !quiet &&
                   ((feat == F_LOOPER_CTRL) || (feat == F_LOOPER_PLAY))) {
            if ((feat == F_LOOPER_CTRL) && (v[0] <= 3)) {
                bb_loop_rec = v[0] != 0;
            } else if ((feat == F_LOOPER_PLAY) && (v[0] <= 3)) {
                bb_loop_play = (v[0] == 1) || (v[0] == 3);
            }
            bb_dirty = 1;
        }
        o += 4 + vl;
    }
}

/* ---- link and mode ------------------------------------------------------------------- */

u8 md400_bb_adv_match(const u8 *adv, u8 len)
{
    u8 i = 0;
    u8 k;
    const u8 match_len = sizeof(MD400_BB_NAME_MATCH) - 1;

    while ((i + 1) < len) {
        u8 field_len = adv[i];
        u8 type;

        if (!field_len || (i + field_len) >= len) {
            break;
        }
        type = adv[i + 1];
        if (((type == 0x09) || (type == 0x08)) && (field_len - 1 >= match_len)) {
            const u8 *name = &adv[i + 2];
            u8 name_len = field_len - 1;

            for (k = 0; k + match_len <= name_len; k++) {
                if (!memcmp(name + k, MD400_BB_NAME_MATCH, match_len)) {
                    u8 copy = name_len < sizeof(bb_amp_name) - 1 ? name_len : sizeof(bb_amp_name) - 1;
                    memcpy(bb_amp_name, name, copy);
                    bb_amp_name[copy] = 0;
                    bb_channel = BB_CHANNEL_TRIO;
                    for (k = 0; k + 4 <= name_len; k++) {
                        if (!memcmp(name + k, "Solo", 4)) {
                            bb_channel = BB_CHANNEL_SOLO;
                        }
                    }
                    return 1;
                }
            }
        }
        i += field_len + 1;
    }
    return 0;
}

static void bb_do_link_up(void)
{
    if (!bb_amp_name[0]) {
        strcpy(bb_amp_name, "BandBox");
    }
    bb_linked = 1;
    bb_link_ms = sys_timer_get_ms();
    bb_tx_flush();
    bb_tuner_on = 0;
    bb_expr_sent = -1;
    bb_fx_invalidate();
    bb_fx_req = 0;
    bb_set1(200, F_PRESET_QUERY, bb_channel);     /* amp reports 0x3442 -> detail read */
    bb_read(150, F_LOOPER_CTRL);
    bb_read(100, F_LOOPER_PLAY);
    bb_dirty = 1;
}

static void bb_do_link_down(void)
{
    if (!bb_linked) {
        return;
    }
    bb_linked = 0;
    bb_tx_flush();
    bb_tuner_on = 0;
    bb_fx_invalidate();
    bb_fx_req = 0;
    bb_dirty = 1;
}

/* ---- BLE task entry points -----------------------------------------------------------
 * Notifications and link events arrive in the BLE stack's task, while the
 * timer and the footswitches run in app_core. Both sides touch the tx queue,
 * the detail parser and the preset state only inside BB_LOCK (no extra RAM:
 * a copy ring cost too much heap in dev11). Nothing in a locked section
 * calls the BLE stack or printf. */
void md400_bb_on_notify(const u8 *d, u16 n)
{
    BB_LOCK();
    if (bb_active) {
        bb_handle_notify(d, n);
    }
    BB_UNLOCK();
}

void md400_bb_link_up(void)
{
    BB_LOCK();
    bb_do_link_up();
    BB_UNLOCK();
}

void md400_bb_link_down(void)
{
    BB_LOCK();
    bb_do_link_down();
    BB_UNLOCK();
}

static void bb_tick(void *priv)
{
    u32 now;

    (void)priv;
    if (!bb_active) {
        return;
    }
    BB_LOCK();
    now = sys_timer_get_ms();
    if ((bb_hold_sw != 0xff) && !bb_hold_long && ((u32)(now - bb_hold_ms) >= BB_LONG_MS)) {
        bb_hold_long = 1;
        if (bb_page == BB_PAGE_PRESET) {
            if (bb_hold_sw == 3) {
                bb_fx_bank = 1;
                bb_set_page(BB_PAGE_FX);
            } else {
                bb_set_page(BB_PAGE_LOOPER);
            }
        }
    }
    /* preset detail (name + effects) on every page: the dev3-dev8 reboots
     * came from the canvas view, not from this read */
    if (bb_linked && bb_fx_req && !bb_tuner_on &&
        ((s32)(now - bb_fx_req_ms) >= 0) &&
        (bb_tx_count < BB_TX_SLOTS)) {
        bb_fx_req = 0;
        bbp.st = P_IDLE;
        bb_set1(0, F_FX_DETAIL_QUERY, bb_preset);
    }
    if (bb_linked && (bb_expr_level >= 0) && (bb_expr_level != bb_expr_sent) &&
        ((u32)(now - bb_expr_ms) >= BB_EXPR_INTERVAL_MS) && (bb_tx_count < 2)) {
        u8 v[3] = {bb_channel, BB_INPUT_GUITAR, (u8)bb_expr_level};
        bb_set(0, F_MIXER_LEVEL, v, 3);
        bb_expr_sent = bb_expr_level;
        bb_expr_ms = now;
        bb_dirty = 1;
    }
    BB_UNLOCK();
    bb_tx_pump();
    if (bb_dirty && !(BB_USE_CANVAS && (bb_page == BB_PAGE_PRESET) && bb_linked &&
                      ((u32)(now - bb_link_ms) < BB_LINK_SETTLE_MS))) {
        bb_draw();
    }
}

u8 md400_bb_is_active(void)
{
    return bb_active;
}

static void md400_bb_bt_state_l(u8 enabled)
{
    bb_bt_on = !!enabled;
    bb_dirty = 1;
}

void md400_bb_enter(void)
{
    if (bb_active) {
        return;
    }
    bb_active = 1;
    bb_page = BB_PAGE_PRESET;
    bb_expr_level = -1;
    bb_hold_sw = 0xff;
    bb_fx_bank = 0;
    bb_view = BB_VIEW_NONE;
    md400_display_daw_reset();
    md400_display_daw_app_name("BandBox");
    md400_display_daw_set_accent(C_ORANGE);
    md400_display_daw_set_active(1);
    if (!bb_timer) {
        bb_timer = sys_timer_add(NULL, bb_tick, BB_TICK_MS);
    }
    bb_draw();
    trans_bb_mode_changed();
    printf("[MD400_BB] enter\r\n");
}

void md400_bb_leave(void)
{
    if (!bb_active) {
        return;
    }
    if (bb_linked && bb_tuner_on) {   /* best effort, sent now: the link drops right after */
        u8 f[BB_TX_MAX];
        u8 v[2] = {1, 0};
        trans_bb_client_send(f, bb_frame_cmd(f, 0x02, F_TUNER, v + 1, 1));
        trans_bb_client_send(f, bb_frame_cmd(f, 0x02, F_PAGE_IN_USE, v, 2));
        bb_tuner_on = 0;
    }
    bb_active = 0;
    if (bb_timer) {
        sys_timer_del(bb_timer);
        bb_timer = 0;
    }
    md400_display_daw_set_active(0);
    bb_view = BB_VIEW_NONE;
    trans_bb_mode_changed();
    printf("[MD400_BB] leave\r\n");
}

/* app_core entry points: same lock as the BLE task */
void md400_bb_switch_press(u8 sw)
{
    BB_LOCK();
    md400_bb_switch_press_l(sw);
    BB_UNLOCK();
}

void md400_bb_switch_release(u8 sw)
{
    BB_LOCK();
    md400_bb_switch_release_l(sw);
    BB_UNLOCK();
}

void md400_bb_edit_short(void)
{
    BB_LOCK();
    md400_bb_edit_short_l();
    BB_UNLOCK();
}

void md400_bb_expression(u8 value7)
{
    BB_LOCK();
    md400_bb_expression_l(value7);
    BB_UNLOCK();
}

void md400_bb_bt_state(u8 enabled)
{
    BB_LOCK();
    md400_bb_bt_state_l(enabled);
    BB_UNLOCK();
}
