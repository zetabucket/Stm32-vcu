/* Host tests for src/rx7/gh_keypad.c. Build and run: make -C test/rx7 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rx7/gh_keypad.h"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

#define SA 0x8Au
#define VCU 0x27u

static gh_keypad_t kp;
static uint32_t t;

static void setup(uint32_t name_id) {
  gh_cfg_t c = {SA, name_id, 300};
  gh_init(&kp, &c);
  t = 0;
}

/* send a key frame with the given pressed and error masks */
static void keys(uint16_t pressed, uint16_t error) {
  uint8_t d[8];
  int k;
  memset(d, 0xFF, 8);   /* unused keys 13-32 "not available" */
  for (k = 0; k < GH_NUM_KEYS; k++) {
    uint8_t v = (pressed >> k) & 1u ? 1u : ((error >> k) & 1u ? 2u : 0u);
    d[k / 4] = (uint8_t)((d[k / 4] & ~(3u << ((k % 4) * 2))) | (v << ((k % 4) * 2)));
  }
  CHECK(gh_rx(&kp, gh_id(6, GH_PGN_KEYS, 0xFF, SA), d, 8, t));
}

static void claim(uint32_t identity) {
  uint8_t d[8] = {(uint8_t)identity, (uint8_t)(identity >> 8), (uint8_t)((identity >> 16) & 0x1F), 0x93, 0x00, 0x87, 0x00, 0x80};
  CHECK(gh_rx(&kp, gh_id(6, GH_PGN_ADDR_CLAIM, 0xFF, SA), d, 8, t));
}

/* advance time in 10 ms ticks, sending the same keys every period_ms */
static void run(uint32_t ms, uint16_t pressed, uint32_t period_ms) {
  uint32_t end = t + ms;
  while (t < end) {
    t += 10;
    if (period_ms && t % period_ms == 0)
      keys(pressed, 0);
    gh_tick(&kp, t);
  }
}

static void test_ids(void) {
  CHECK(gh_id(6, GH_PGN_KEYS, 0xFF, 0x80) == 0x18FF0280u);   /* manual example */
  CHECK(gh_id(6, GH_PGN_AUX2, SA, VCU) == 0x18A78A27u);
  CHECK(gh_id(6, GH_PGN_AUX3, SA, VCU) == 0x18A68A27u);
  CHECK(gh_id(6, GH_PGN_PROP_A, SA, VCU) == 0x18EF8A27u);
  CHECK(gh_id(6, GH_PGN_ADDR_CLAIM, 0xFF, SA) == 0x18EEFF8Au);
}

static void test_foreign_frames(void) {
  uint8_t d[8] = {1, 0, 0, 0, 0, 0, 0, 0};
  setup(0);
  CHECK(!gh_rx(&kp, gh_id(6, GH_PGN_KEYS, 0xFF, 0x80), d, 8, 0));   /* other keypad */
  CHECK(!gh_rx(&kp, gh_id(6, 0xFF03, 0xFF, SA), d, 8, 0));          /* other PGN */
  CHECK(gh_rx(&kp, gh_id(6, GH_PGN_KEYS, 0xFF, SA), d, 7, 0));       /* ours, short */
  CHECK(kp.link == GH_LINK_INIT && kp.frames == 0);
}

static void test_decode_and_powerup(void) {
  setup(0);
  claim(1234);                 /* normal power-up claim */
  CHECK(kp.link == GH_LINK_INIT);
  keys(0, 0);
  CHECK(kp.link == GH_LINK_OK);
  keys((1u << 0) | (1u << 11), (1u << 5));
  CHECK(kp.raw == ((1u << 0) | (1u << 11)));
  CHECK(kp.err == (1u << 5));
  CHECK(gh_valid(&kp) == ((1u << 0) | (1u << 11)));
}

static void test_held_at_powerup_is_stuck(void) {
  setup(0);
  keys(1u << 2, 0);
  CHECK(kp.link == GH_LINK_OK);
  CHECK(kp.stuck == (1u << 2));
  CHECK(gh_valid(&kp) == 0);
  /* other keys still work */
  run(100, 1u << 2, 50);
  run(1000, (1u << 2) | (1u << 4), 50);
  CHECK(!gh_take_action(&kp, 2, 0, t));
  CHECK(gh_take_action(&kp, 4, 500, t));
}

static void test_hold_and_release_gate(void) {
  setup(0);
  keys(0, 0);
  run(100, 0, 50);
  run(500, 1u << 0, 50);
  CHECK(!gh_take_action(&kp, 0, 1000, t));
  run(550, 1u << 0, 50);                        /* key went down at the first frame, 50 ms in */
  CHECK(gh_take_action(&kp, 0, 1000, t));
  CHECK(!gh_take_action(&kp, 0, 1000, t));     /* once only */
  run(5000, 1u << 0, 50);
  CHECK(!gh_take_action(&kp, 0, 1000, t));     /* holding never repeats */
  run(100, 0, 50);                              /* release */
  run(20, 1u << 0, 10);
  CHECK(gh_take_action(&kp, 0, 0, t));          /* press-type action */
}

static void test_two_keys_no_action(void) {
  setup(0);
  keys(0, 0);
  run(100, 0, 50);
  run(2000, (1u << 0) | (1u << 1), 50);
  CHECK(!gh_take_action(&kp, 0, 0, t));
  CHECK(!gh_take_action(&kp, 1, 0, t));
  run(100, 1u << 1, 50);                         /* lift one finger */
  CHECK(gh_take_action(&kp, 1, 0, t));           /* key 1 alone now */
}

static void test_error_key_ignored(void) {
  setup(0);
  keys(0, 0);
  run(100, 0, 50);
  keys(0, 1u << 3);
  run(100, 0, 50);
  CHECK(kp.err == (1u << 3));                    /* latched */
  keys(1u << 3, 0);
  gh_tick(&kp, t);
  CHECK(!(gh_valid(&kp) & (1u << 3)));
  CHECK(!gh_take_action(&kp, 3, 0, t));
}

static void test_timeout_and_recovery(void) {
  setup(0);
  keys(0, 0);
  run(200, 0, 50);
  run(300, 0, 0);                                /* silence */
  CHECK(kp.link == GH_LINK_OK);
  run(20, 0, 0);
  CHECK(kp.link == GH_LINK_LOST);
  CHECK(gh_valid(&kp) == 0);
  run(500, 1u << 0, 50);                         /* returns with a key down */
  CHECK(kp.link == GH_LINK_LOST);
  CHECK(!gh_take_action(&kp, 0, 0, t));
  run(100, 0, 50);                               /* all released */
  CHECK(kp.link == GH_LINK_OK);
  run(100, 1u << 0, 50);
  CHECK(gh_take_action(&kp, 0, 0, t));
}

static void test_reboot(void) {
  setup(4321);
  claim(4321);
  keys(0, 0);
  run(100, 1u << 0, 50);
  claim(4321);                                   /* rebooted mid-press */
  CHECK(kp.link == GH_LINK_LOST && kp.reboots == 1);
  CHECK(!gh_take_action(&kp, 0, 0, t));
  run(100, 0, 50);
  CHECK(kp.link == GH_LINK_OK);
}

static void test_wrong_unit(void) {
  setup(4321);
  claim(9999);
  CHECK(kp.link == GH_LINK_WRONG_UNIT);
  run(1000, 1u << 0, 50);
  CHECK(kp.link == GH_LINK_WRONG_UNIT);
  CHECK(gh_valid(&kp) == 0);
  CHECK(!gh_take_action(&kp, 0, 0, t));
  claim(4321);                                   /* latched until power cycle */
  CHECK(kp.link == GH_LINK_WRONG_UNIT);
}

static void test_stuck_after_30s(void) {
  setup(0);
  keys(0, 0);
  run(100, 0, 50);
  run(GH_STUCK_MS + 100, 1u << 6, 50);
  CHECK(kp.stuck == (1u << 6));
  CHECK(gh_valid(&kp) == 0);
  run(100, (1u << 6) | (1u << 7), 50);
  CHECK(gh_take_action(&kp, 7, 0, t));           /* rest of the keypad works */
}

static void test_led_frames(void) {
  uint32_t id;
  uint8_t d[8];
  setup(0);
  gh_leds_off(&kp);
  gh_set_led(&kp, 0, GH_LED_ON, GH_LED_OFF, GH_LED_OFF);
  gh_set_led(&kp, 11, GH_LED_OFF, GH_LED_OFF, GH_LED_BLINK);
  gh_build_leds(&kp, 0, VCU, &id, d);
  CHECK(id == 0x18A78A27u);
  CHECK(d[0] == 0x01);                 /* key 1 left on, rest off */
  CHECK(d[7] == 0xF0);                 /* LEDs 28-29 off, 30-31 no change */
  gh_build_leds(&kp, 1, VCU, &id, d);
  CHECK(id == 0x18A68A27u);
  CHECK(d[0] == 0x00);                 /* key 11 all off, key 12 left off */
  CHECK(d[1] == 0xF8);                 /* key 12 centre off, right blink, rest no change */
  CHECK(d[2] == 0xFF && d[7] == 0xFF);
  gh_build_brightness(&kp, VCU, &id, d);
  CHECK(id == 0x18EF8A27u && d[0] == 0x80 && d[1] == 254 && d[2] == 128 && d[3] == 0xFF);
}

/* Random frames, claims, silences and key mixes; check the safety
 * invariants at every 10 ms step. */
static void test_fuzz(void) {
  int run_i;
  srand(12345);
  for (run_i = 0; run_i < 200; run_i++) {
    int step, actions_since_release = 0;
    setup((run_i & 1) ? 777 : 0);
    for (step = 0; step < 3000; step++) {
      int r = rand() % 100;
      uint16_t mask = (uint16_t)(rand() & 0x0FFF);
      if (rand() % 3)
        mask &= (uint16_t)(1u << (rand() % 12));   /* mostly single keys */
      t += 10;
      if (r < 70)
        keys(mask, (rand() % 200 == 0) ? (uint16_t)(1u << (rand() % 12)) : 0);
      else if (r == 70)
        claim((rand() % 4) ? 777 : 778);
      gh_tick(&kp, t);

      CHECK((gh_valid(&kp) & ~kp.raw) == 0);
      if (kp.link != GH_LINK_OK)
        CHECK(gh_valid(&kp) == 0);
      if ((kp.raw & ~kp.stuck & 0x0FFF) == 0)
        actions_since_release = 0;
      {
        int k = rand() % 12;
        if (gh_take_action(&kp, k, (uint32_t)(rand() % 3) * 500u, t)) {
          CHECK(kp.link == GH_LINK_OK);
          CHECK(gh_count(gh_valid(&kp)) == 1);
          actions_since_release++;
          CHECK(actions_since_release == 1);
        }
      }
    }
  }
}

int main(void) {
  test_ids();
  test_foreign_frames();
  test_decode_and_powerup();
  test_held_at_powerup_is_stuck();
  test_hold_and_release_gate();
  test_two_keys_no_action();
  test_error_key_ignored();
  test_timeout_and_recovery();
  test_reboot();
  test_wrong_unit();
  test_stuck_after_30s();
  test_led_frames();
  test_fuzz();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
