// Host test of the shot threshold calibration math. The functions under test are cut out of
// sketch.ino (between the ">>> shotcal" and "<<< shotcal" markers) by tests/run.sh.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "shotcal_extract.h"

static int failed = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failed++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

struct Stats { uint16_t hShot[CAL_BINS], hNoise[CAL_BINS]; uint16_t shots, noise; uint8_t ends; };
static void reset(Stats& s) { memset(&s, 0, sizeof(s)); }
static bool addEnd(Stats& s, const float* c, uint8_t n, uint8_t arrows) {
  float tmp[64]; memcpy(tmp, c, n * sizeof(float));
  if (!calAddEnd(tmp, n, arrows, s.hShot, s.hNoise)) return false;
  s.ends++; s.shots += arrows; s.noise += n - arrows; return true;
}
// deterministic pseudo random in [lo, hi)
static uint32_t seed = 12345;
static float rnd(float lo, float hi) { seed = seed * 1664525u + 1013904223u; return lo + (hi - lo) * ((seed >> 8) & 0xFFFF) / 65536.0f; }

int main() {
  // done as soon as 36 shots from at least 6 ends are in, whichever comes last
  // tap_ths from the threshold: nearest 0.5 g step, above the other impacts, within the register
  CHECK(calTapThs(2.6f, 1.0f) == 10 && calTapThs(2.8f, 1.0f) == 12, "calTapThs rounds to 0.5 g");
  CHECK(calTapThs(2.1f, 2.0f) == 10, "calTapThs stays above the other impacts");
  CHECK(calTapThs(0.1f, 0.0f) == 2 && calTapThs(40.0f, 0.0f) == 62, "calTapThs limits");
  CHECK(!calReady(5, 60) && !calReady(6, 35) && calReady(6, 36) && calReady(12, 36) && calReady(20, 120), "calReady");
  Stats s; float thr, lo, hi;

  // bins and percentiles
  CHECK(calBin(0) == 0 && calBin(0.24f) == 0 && calBin(0.25f) == 1 && calBin(99) == CAL_BINS - 1 && calBin(-1) == 0, "calBin");

  // 1. a normal session: 22 ends of 6 arrows, shots 6..9 g, two or three other impacts of 1..2 g per end
  reset(s);
  for (int e = 0; e < 22; e++) {
    float c[16]; uint8_t n = 0;
    for (int i = 0; i < 6; i++) c[n++] = rnd(6, 9);
    for (int i = 0; i < 2 + e % 2; i++) c[n++] = rnd(1, 2);
    CHECK(addEnd(s, c, n, 6), "end %d not used", e);
  }
  CHECK(s.shots == 132, "shots %u", s.shots);
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "normal session must give a threshold");
  CHECK(lo >= 6.0f && lo <= 6.5f, "weak shots from %.2f", lo);
  CHECK(hi >= 1.75f && hi <= 2.0f, "other impacts up to %.2f", hi);
  CHECK(fabsf(thr - 0.7f * lo) < 0.06f, "threshold %.1f should be 70 %% of %.2f", thr, lo);
  CHECK(thr > hi * 1.25f && thr < lo, "threshold %.1f between %.2f and %.2f", thr, hi, lo);

  // 2. a soft side mount: shots 2.5..4 g, other impacts 1..1.5 g: the threshold goes to the middle
  reset(s);
  for (int e = 0; e < 20; e++) {
    float c[16]; uint8_t n = 0;
    for (int i = 0; i < 6; i++) c[n++] = rnd(2.5f, 4);
    for (int i = 0; i < 3; i++) c[n++] = rnd(1, 1.5f);
    addEnd(s, c, n, 6);
  }
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "side mount must give a threshold");
  CHECK(thr > hi && thr < lo, "threshold %.1f between %.2f and %.2f", thr, hi, lo);
  CHECK(fabsf(thr - (hi + lo) / 2) < 0.06f, "threshold %.1f should be the middle of %.2f and %.2f", thr, hi, lo);

  // 3. one hard knock (bow set down, 8 g) in a whole session does not move the threshold
  reset(s);
  for (int e = 0; e < 22; e++) {
    float c[16]; uint8_t n = 0;
    for (int i = 0; i < 6; i++) c[n++] = rnd(6, 9);
    for (int i = 0; i < 3; i++) c[n++] = rnd(1, 2);
    addEnd(s, c, n, 6);
  }
  { float c[8] = {7, 7.5f, 8, 6.5f, 6.2f, 8.5f, 8.0f, 1.2f}; addEnd(s, c, 8, 6); }   // the knock counts as a shot here, a real shot as "other"
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "one knock must not fail the session");
  CHECK(thr >= 4.0f && thr <= 4.6f, "threshold %.1f moved by one knock", thr);

  // 4. overlapping groups: no threshold
  reset(s);
  for (int e = 0; e < 20; e++) {
    float c[16]; uint8_t n = 0;
    for (int i = 0; i < 6; i++) c[n++] = rnd(2, 6);
    for (int i = 0; i < 4; i++) c[n++] = rnd(1, 2);
    // per end the other impacts are below the shots, but across the ends they overlap: add strong ones
    addEnd(s, c, n, 6);
    float d[12]; uint8_t m = 0;
    for (int i = 0; i < 6; i++) d[m++] = rnd(6, 8);
    for (int i = 0; i < 4; i++) d[m++] = rnd(3, 5);
    addEnd(s, d, m, 6);
  }
  CHECK(!calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "overlap must give no threshold (%.1f, shots from %.2f, others to %.2f)", thr, lo, hi);

  // 5. ends that cannot be used
  reset(s);
  { float c[4] = {7, 6, 8, 1}; CHECK(!addEnd(s, c, 4, 6), "fewer impacts than arrows"); }
  { float c[4] = {7, 6, 1, 1}; CHECK(!addEnd(s, c, 4, 2), "two arrows are too few"); }
  CHECK(s.ends == 0 && !calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "nothing collected, no threshold");

  // 6. no other impacts at all: 70 % of the weak shots
  reset(s);
  for (int e = 0; e < 10; e++) { float c[6]; for (int i = 0; i < 6; i++) c[i] = rnd(5, 7); addEnd(s, c, 6, 6); }
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi) && hi == 0 && fabsf(thr - 0.7f * lo) < 0.06f, "no other impacts: %.1f of %.2f", thr, lo);

  // 7. missed shots are found again: the sight counted 4 of 6 (threshold 5 g), the archer scored 6
  reset(s);
  for (int e = 0; e < 12; e++) { float c[9] = {6.1f, 5.4f, 4.2f, 3.9f, 5.8f, 4.6f, 1.4f, 1.1f, 1.6f}; addEnd(s, c, 9, 6); }
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi), "missed shots");
  CHECK(thr < 3.9f && thr > 1.75f, "threshold %.1f must catch the 3.9 g shots and stay above 1.6 g", thr);

  // limits
  reset(s);
  for (int e = 0; e < 10; e++) { float c[6] = {1.3f, 1.3f, 1.4f, 1.3f, 1.4f, 1.3f}; addEnd(s, c, 6, 6); }
  CHECK(calDecide(s.hShot, s.shots, s.hNoise, s.noise, &thr, &lo, &hi) && thr >= CAL_THR_MIN, "lower limit %.1f", thr);

  if (failed) { printf("%d check(s) failed\n", failed); return 1; }
  printf("shotcal: all checks passed\n");
  return 0;
}
