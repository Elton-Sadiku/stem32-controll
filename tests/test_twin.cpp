#include "../src/twin.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
static int fails = 0;
static void deg(float d, const char* want) {
  char b[32]; size_t n = 0; b[0] = 0; twin_put_deg(b, sizeof b, &n, d);
  if (strcmp(b, want)) { printf("FAIL %f -> '%s' want '%s'\n", d, b, want); ++fails; }
}
int main() {
  deg(0, " 0.00"); deg(12.345f, " 12.35"); deg(-3.2f, " -3.20"); deg(-0.004f, " 0.00");
  deg(-0.006f, " -0.01"); deg(179.999f, " 180.00"); deg(-90.5f, " -90.50"); deg(5.05f, " 5.05");
  char b[128]; size_t n = 0; b[n++] = 'R'; b[n] = 0;
  twin_put_uint(b, sizeof b, &n, 123456);
  for (int i = 0; i < 5; ++i) { twin_put_deg(b, sizeof b, &n, -123.45f); twin_put_str(b, sizeof b, &n, "FLT"); }
  if (strcmp(b, "R 123456 -123.45 FLT -123.45 FLT -123.45 FLT -123.45 FLT -123.45 FLT")) { printf("FAIL line '%s'\n", b); ++fails; }
  printf("worst line %zu bytes\n", n + 1);
  char s[8]; n = 0; if (twin_put_str(s, sizeof s, &n, "TOOLONGX")) { puts("FAIL overflow"); ++fails; }
  printf(fails ? "FAILED\n" : "twin ok\n"); return fails;
}
