#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include <algorithm>
extern "C" {
#include "typedef.h"
#include "md400_bandbox.h"
#include "md400_display.h"
}
#include "bandbox.h"
static std::vector<std::vector<u8>> sent; static u32 now_ms = 1000; static void (*tickf)(void *);
static std::string fields[10]; static u16 payload = 125;
extern "C" {
u32 sys_timer_get_ms(void) { return now_ms; }
u16 sys_timer_add(void *, void (*f)(void *), u32) { tickf = f; return 1; }
void sys_timer_del(u16) { tickf = 0; }
int trans_bb_client_send(const u8 *d, u16 n) { sent.push_back(std::vector<u8>(d, d + n)); return 0; }
u8 trans_bb_client_ready(void) { return 1; }
void trans_bb_mode_changed(void) {}
void md400_display_daw_reset(void) {}
void md400_display_daw_app_name(const char *) {}
void md400_display_daw_set_accent(u16) {}
void md400_display_daw_set_active(u8) {}
u8 md400_display_daw_set_text(u8 f, const u8 *t, u8 l) { fields[f].assign((const char *)t, l); return 1; }
u8 md400_display_daw_set_card(u8, u8, u16, u8) { return 1; }
u16 trans_bb_client_payload(void) { return payload; }
static std::string canvas_text; static int bad_ops = 0;
u8 md400_display_daw_draw_push(const u8 *p, u8 len) {
  if (len > 64) bad_ops++;
  for (u8 i = 0; i < len;) {   /* walk the ops like md400_daw_canvas_run */
    u8 op = p[i++];
    if (op == 0x10) i += 3; else if (op == 0x11) i += 11;
    else if (op == 0x12) { u8 n = p[i + 11]; canvas_text += std::string((const char *)p + i + 12, n) + "|"; i += 12 + n; }
    else { bad_ops++; break; }
    if (i > len) { bad_ops++; break; }
  }
  return 1;
}
}
#include "effects.h"
static int fails = 0;
static void run(int ms) { for (int i = 0; i < ms / 20; i++) { now_ms += 20; if (tickf) tickf(0); } }
static void expect(const char *what, const uint8_t *f, size_t n) {
  for (auto &s : sent) if (s.size() == n && !memcmp(s.data(), f, n)) { printf("ok   %s\n", what); sent.clear(); return; }
  printf("FAIL %s (sent %zu frames)\n", what, sent.size()); for (auto &s : sent) { for (u8 b : s) printf("%02X", b); printf("\n"); } fails++; sent.clear();
}
int main() {
  uint8_t f[64]; size_t n;
  const u8 adv[] = {2, 1, 6, 17, 9, 'J','B','L',' ','B','a','n','d','B','o','x',' ','T','r','i','o'};
  if (!md400_bb_adv_match(adv, sizeof adv)) { printf("FAIL adv match\n"); fails++; }
  md400_bb_enter(); md400_bb_link_up(); run(1000);
  n = bandbox::frame1(f, 0x3441, 3); expect("preset query ch3", f, n);
  printf("title=%s status=%s\n", fields[0].c_str(), fields[1].c_str());
  u8 rep[] = {0x00,0xDD,0x03,0x00,0x01,0x00,0x08,0x00, 0x00,0x00, 0x42,0x34,0x02,0x00,0x03,0x0C};
  md400_bb_on_notify(rep, sizeof rep); run(40);
  printf("after amp report: card3 value=%s\n", fields[MD400_DISPLAY_DAW_FIELD_VALUE1 + 2].c_str());
  md400_bb_switch_press(1); run(100); n = bandbox::preset(f, 3, 13); expect("next -> preset 13", f, n);
  md400_bb_switch_press(0); run(100); n = bandbox::preset(f, 3, 12); expect("prev -> preset 12", f, n);
  md400_bb_switch_press(2); run(40); md400_bb_switch_release(2); run(960);   /* C short: tuner */
  { std::vector<std::vector<u8>> s2 = sent; size_t k = 0; uint8_t g[16]; size_t m;
    m = bandbox::pageInUse(g, 1, 2); bool ok = s2.size() == 6 && s2[0] == std::vector<u8>(g, g + m);
    m = bandbox::tuner(g, true); ok = ok && s2[5] == std::vector<u8>(g, g + m);
    printf("%s tuner on sequence (%zu frames)\n", ok ? "ok  " : "FAIL", s2.size()); fails += !ok; sent.clear(); (void)k; }
  u8 meas[] = {0x00,0xDD,0x03,0x00,0x01,0x00,0x0E,0x00, 0,0, 0x06,0x31,0x0A,0x00, 0,0,0,0, 5, 0,0,0,0, 1};
  float hz = 111.0f; memcpy(meas + 14, &hz, 4); md400_bb_on_notify(meas, sizeof meas); run(40);
  printf("tuner card: %s\n", fields[MD400_DISPLAY_DAW_FIELD_VALUE1 + 2].c_str());
  md400_bb_switch_press(2); run(40); md400_bb_switch_release(2); run(460);
  { uint8_t g[16]; size_t m = bandbox::tuner(g, false); bool ok = sent.size() >= 2 && sent[0] == std::vector<u8>(g, g + m);
    m = bandbox::pageInUse(g, 1, 0); ok = ok && sent[1] == std::vector<u8>(g, g + m);
    /* the preset-detail read deferred during the tuner goes out right after */
    m = bandbox::frame1(g, 0x3443, 12); ok = ok && (sent.size() == 2 || (sent.size() == 3 && sent[2] == std::vector<u8>(g, g + m)));
    printf("%s tuner off sequence (+ deferred detail read: %zu)\n", ok ? "ok  " : "FAIL", sent.size()); fails += !ok; sent.clear(); }
  md400_bb_expression(127); run(200); n = bandbox::channelLevel(f, 3, 2, 32); expect("expression max -> level 32", f, n);
  md400_bb_expression(64); run(200); n = bandbox::channelLevel(f, 3, 2, 16); expect("expression 64 -> level 16", f, n);
  u8 hb[] = {0x00,0xDD,0x03,0x00,0x01,0x00,0x04,0x00, 0,0, 0x02,0x00,0x00,0x00};
  md400_bb_on_notify(hb, sizeof hb); run(40); n = bandbox::heartbeatReply(f); expect("heartbeat reply", f, n);
  /* preset detail 0x3444, fragmented like the amp's read reply (cmd 1, count > 1) */
  std::vector<u8> val = {12, 3, 13};
  for (char c : std::string("Clean Machine")) val.push_back(c);
  val.push_back(3);   /* slots */
  auto addslot = [&](u8 id, u8 algo, u8 cfg, u8 byp, std::vector<std::pair<u8, float>> ps) {
    val.push_back(id); val.push_back(algo); val.push_back(cfg); val.push_back(byp); val.push_back(ps.size());
    for (auto &q : ps) { val.push_back(q.first); u8 b[4]; memcpy(b, &q.second, 4); val.insert(val.end(), b, b + 4); } };
  addslot(1, 2, 0, 1, {{1, 40.0f}, {2, 3.5f}});
  addslot(2, 7, 1, 0, {{1, 10.0f}});
  addslot(6, 4, 0, 0, {{1, 30.0f}, {2, 55.0f}, {3, 12.0f}});
  std::vector<u8> pay = {0, 0, 0x44, 0x34, (u8)(val.size() & 0xff), (u8)(val.size() >> 8)};
  pay.insert(pay.end(), val.begin(), val.end());
  fx::Preset ref; bool parsed = fx::parseDetail(val.data(), val.size(), ref);
  canvas_text.clear();
  md400_bb_on_notify(rep, sizeof rep); run(400);   /* amp reports preset 12: read on PRESET too */
  n = bandbox::frame1(f, 0x3443, 12); expect("detail query preset 12 on PRESET", f, n);
  { const size_t chunk = 12; u8 cnt = (pay.size() + chunk - 1) / chunk;
    for (u8 k = 0; k < cnt; k++) {
      size_t a = k * chunk, b = std::min(pay.size(), a + chunk);
      std::vector<u8> pk = {0x00, 0xDD, 0x01, 0x00, cnt, k, (u8)(b - a), 0};
      pk.insert(pk.end(), pay.begin() + a, pay.begin() + b);
      md400_bb_on_notify(pk.data(), pk.size()); run(20); } }
  run(60);
  { bool ok = fields[0] == "Clean Machine" && fields[1] == "PRESET";
    printf("%s preset name in PRESET title\n", ok ? "ok  " : "FAIL"); fails += !ok; }
  md400_bb_switch_press(3); run(40); md400_bb_switch_release(3); run(200);   /* EFFECTS: already read */
  { bool ok = sent.empty(); printf("%s no second read on EFFECTS\n", ok ? "ok  " : "FAIL"); fails += !ok; sent.clear(); }
  bool nm = fields[0] == "Clean Machine";
  printf("%s preset name in EFFECTS title (ref parse %d)\n", nm ? "ok  " : "FAIL", parsed); fails += !nm || !parsed;
  printf("fx page: status=%s cards=%s/%s/%s\n", fields[1].c_str(), fields[MD400_DISPLAY_DAW_FIELD_VALUE1].c_str(),
         fields[MD400_DISPLAY_DAW_FIELD_VALUE1 + 1].c_str(), fields[MD400_DISPLAY_DAW_FIELD_VALUE1 + 2].c_str());
  md400_bb_switch_press(0); run(40); n = fx::bypassFrame(f, 3, 12, ref.slots[1], true); expect("COM on (full slot frame)", f, n);
  md400_bb_switch_press(2); run(40); n = fx::bypassFrame(f, 3, 12, ref.slots[6], false); expect("DLY off", f, n);
  payload = 20; md400_bb_switch_press(0); run(40);   /* MTU 23: compact COM off */
  { fx::Slot c = ref.slots[1]; n = fx::effectFrame(f, 3, 12, 1, c, 1, nullptr, 0); expect("COM off compact (MTU 23)", f, n); }
  payload = 125; md400_bb_switch_press(0); run(40); n = fx::bypassFrame(f, 3, 12, ref.slots[1], true); expect("COM on again (full)", f, n);
  md400_bb_switch_press(1); run(40); { bool ok = sent.empty(); printf("%s MOD absent: nothing sent\n", ok ? "ok  " : "FAIL"); fails += !ok; sent.clear(); }
  printf("led mask fx=%u (expect 1)\n", md400_bb_led_mask());
  /* amp-side report: DLY back on */
  { u8 r[] = {0x00,0xDD,0x03,0x00,0x01,0x00,0x10,0x00, 0,0, 0x45,0x34,0x08,0x00, 3,12,1,6,4,0,0,0};
    md400_bb_on_notify(r, sizeof r); run(40);
    printf("%s amp report DLY on -> led mask %u\n", md400_bb_led_mask() == 5 ? "ok  " : "FAIL", md400_bb_led_mask()); fails += md400_bb_led_mask() != 5; }
  md400_bb_switch_press(3); run(40); md400_bb_switch_release(3); run(40);   /* back to PRESET */
  /* switch 4 long -> FX 2 (GATE WAH REV), switch 4 again -> PRESET */
  md400_bb_switch_press(3); run(700); md400_bb_switch_release(3); run(40);
  { bool ok = fields[1] == "FX 2"; printf("%s D long -> %s\n", ok ? "ok  " : "FAIL", fields[1].c_str()); fails += !ok; }
  md400_bb_switch_press(3); run(40); md400_bb_switch_release(3); run(40);
  /* switch 3 long -> LOOPER */
  md400_bb_switch_press(2); run(700); md400_bb_switch_release(2); run(40);
  printf("%s long press -> %s\n", fields[1] == "LOOPER" ? "ok  " : "FAIL", fields[1].c_str()); fails += fields[1] != "LOOPER";
  md400_bb_switch_press(0); run(40); n = bandbox::looperRecord(f); expect("loop rec", f, n);
  md400_bb_switch_press(0); run(40); n = bandbox::looperStop(f); expect("loop stop", f, n);
  md400_bb_switch_press(1); run(40); n = bandbox::looperPause(f); expect("loop pause (playing after first take)", f, n);
  md400_bb_switch_press(2); run(1000); n = bandbox::looperUndo(f); expect("loop undo", f, n);
  md400_bb_switch_press(2); run(200); md400_bb_switch_press(2); run(40);
  { uint8_t g[16]; size_t m1 = bandbox::looperUndo(g); bool ok = sent.size() == 2 && sent[0] == std::vector<u8>(g, g + m1);
    m1 = bandbox::looperClear(g); ok = ok && sent[1] == std::vector<u8>(g, g + m1);
    printf("%s undo twice -> undo + clear\n", ok ? "ok  " : "FAIL"); fails += !ok; sent.clear(); }
  md400_bb_switch_press(3); run(40); md400_bb_switch_release(3); run(40);
  { bool ok = fields[1] == "PRESET" && fields[0] == "Clean Machine";
    printf("%s switch 4 on looper -> PRESET cards, title=%s\n", ok ? "ok  " : "FAIL", fields[0].c_str()); fails += !ok; }
  /* cards only: the canvas is disabled (reboots while linked) */
  printf("%s no canvas ops\n", canvas_text.empty() && !bad_ops ? "ok  " : "FAIL"); fails += !(canvas_text.empty() && !bad_ops);
  printf("%s\n", fails ? "SOME TESTS FAILED" : "ALL OK"); return fails;
}
