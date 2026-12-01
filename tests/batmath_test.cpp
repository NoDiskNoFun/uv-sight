// Host test of the battery math (percent scale, full voltage, capacity, health). The functions under test
// are cut out of sketch.ino (between the ">>> batmath" and "<<< batmath" markers) by tests/run.sh.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "batmath_extract.h"

static int failed = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failed++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main() {
  // percent scale: 0 % at the cutoff (3 % of the curve), 100 % at the learned full voltage (95 % of the curve)
  CHECK(fabsf(batPctScale(95, 3, 95) - 100) < 0.01f, "full");
  CHECK(fabsf(batPctScale(3, 3, 95)) < 0.01f, "cutoff");
  CHECK(fabsf(batPctScale(49, 3, 95) - 50) < 0.01f, "half %.1f", batPctScale(49, 3, 95));
  CHECK(batPctScale(99, 3, 95) == 100 && batPctScale(1, 3, 95) == 0, "clamped");
  CHECK(fabsf(batPctScale(90, 3, 100) - 89.7f) < 0.1f, "nothing learned: as before");
  CHECK(batPctScale(50, 96, 100) == 0 && batPctScale(100, 96, 100) == 100, "degenerate scale");

  // full voltage: first charge as measured, then gliding; implausible readings change nothing
  CHECK(batFullLearn(0, 0, 4170) == 4170, "first");
  CHECK(batFullLearn(4170, 1, 4150) == 4164, "gliding %u", batFullLearn(4170, 1, 4150));
  CHECK(batFullLearn(4170, 3, 3900) == 0 && batFullLearn(4170, 3, 4300) == 0, "implausible");

  // capacity: 49 mA into the battery, 94 min on the charger, 80 % of the curve added: 49 * 84 / 60 / 0.8 = 85.75 mAh
  CHECK(fabsf(batCapacity(49, 94, 10, 80, 85) - 85.75f) < 0.05f, "capacity %.2f", batCapacity(49, 94, 10, 80, 85));
  CHECK(batCapacity(49, 40, 10, 30, 85) < 0, "a top-up from 70 %% gives no capacity");
  CHECK(batCapacity(49, 10, 10, 80, 85) < 0, "too short to be a charge");
  CHECK(batCapacity(49, 700, 10, 80, 85) < 0, "too long: the timing is wrong");
  CHECK(batCapacity(49, 400, 10, 60, 85) < 0, "more than 3 x nominal is a measuring error");

  // health: the first three charges are the baseline, later ones glide; an aged battery shows
  float base = 0, now = 0; uint8_t n = 0;
  batCapAdd(&base, &now, &n, 84); CHECK(batHealth(base, now, n) < 0, "one charge: no health yet");
  batCapAdd(&base, &now, &n, 86); batCapAdd(&base, &now, &n, 85);
  CHECK(n == 3 && fabsf(base - 85) < 0.01f && fabsf(batHealth(base, now, n) - 100) < 0.01f, "baseline %.2f health %.1f", base, batHealth(base, now, n));
  for (int i = 0; i < 12; i++) batCapAdd(&base, &now, &n, 68);          // the battery has lost a fifth
  CHECK(fabsf(base - 85) < 0.01f && fabsf(batHealth(base, now, n) - 80) < 1.0f, "aged: %.1f %%", batHealth(base, now, n));
  // one odd measurement moves it only a little
  const float before = batHealth(base, now, n);
  batCapAdd(&base, &now, &n, 85);
  CHECK(batHealth(base, now, n) - before < 7, "one outlier moved the health from %.1f to %.1f", before, batHealth(base, now, n));
  // a battery that measures better than its baseline raises the baseline: never above 100 %
  base = 0; now = 0; n = 0;
  for (int i = 0; i < 3; i++) batCapAdd(&base, &now, &n, 70);
  for (int i = 0; i < 10; i++) batCapAdd(&base, &now, &n, 80);
  CHECK(batHealth(base, now, n) <= 100.0f && base > 75, "baseline follows up: %.1f, health %.1f", base, batHealth(base, now, n));

  if (failed) { printf("%d check(s) failed\n", failed); return 1; }
  printf("batmath: all checks passed\n");
  return 0;
}
