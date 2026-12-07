// g++ -std=c++11 -I../src test_slider.cpp -o /tmp/ts && /tmp/ts
#include <cstdio>
#include <cmath>
#include <cstring>
#include "slider.h"
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)

static EscResult feedStr(EscParser& p, const char* s, int* passed) {
  EscResult r = ESC_EAT; *passed = 0;
  for (; *s; ++s) { r = esc_feed(p, *s); if (r == ESC_PASS) ++*passed; }
  return r;
}

int main() {
  // mapping
  CHECK(slider_col_to_cell(13) == 0);
  CHECK(slider_col_to_cell(53) == 40);
  CHECK(slider_col_to_cell(1) == 0);
  CHECK(slider_col_to_cell(80) == 40);
  CHECK(fabsf(slider_cell_deg(0, -90, 90) + 90) < 1e-4f);
  CHECK(fabsf(slider_cell_deg(20, -90, 90)) < 1e-4f);
  CHECK(fabsf(slider_cell_deg(40, -90, 90) - 90) < 1e-4f);
  CHECK(slider_deg_cell(0, -90, 90) == 20);
  CHECK(slider_deg_cell(-91, -90, 90) == -1);
  CHECK(slider_deg_cell(91, -90, 90) == SLIDER_W);
  for (int c = 0; c < SLIDER_W; ++c) CHECK(slider_deg_cell(slider_cell_deg(c, -90, 90), -90, 90) == c);
  CHECK(slider_col_hit(12) && slider_col_hit(54) && !slider_col_hit(11) && !slider_col_hit(55));

  // mouse parsing
  EscParser p; memset(&p, 0, sizeof(p)); int passed;
  CHECK(feedStr(p, "\x1b[<0;20;5M", &passed) == ESC_MOUSE && passed == 0);
  CHECK(p.ev.b == 0 && p.ev.col == 20 && p.ev.row == 5 && !p.ev.release);
  CHECK(feedStr(p, "\x1b[<32;133;7M", &passed) == ESC_MOUSE && p.ev.b == 32 && p.ev.col == 133);
  CHECK(feedStr(p, "\x1b[<0;20;5m", &passed) == ESC_MOUSE && p.ev.release);
  CHECK(feedStr(p, "\x1b[<65;30;4M", &passed) == ESC_MOUSE && p.ev.b == 65);
  // arrow key swallowed, digits inside it are not keys
  CHECK(feedStr(p, "\x1b[1;5A", &passed) == ESC_EAT && passed == 0);
  // normal keys pass through
  CHECK(esc_feed(p, 'e') == ESC_PASS);
  CHECK(esc_feed(p, '3') == ESC_PASS);
  // lone ESC then key: key still works
  CHECK(esc_feed(p, 0x1b) == ESC_EAT && esc_feed(p, 'e') == ESC_PASS);
  // garbage sequence resets, next report still parses
  CHECK(feedStr(p, "\x1b[<0;1;2;3;4;5;6;7;8;9M", &passed) == ESC_EAT);
  CHECK(feedStr(p, "\x1b[<0;14;3M", &passed) == ESC_MOUSE && p.ev.col == 14 && p.ev.row == 3);

  printf(fails ? "%d FAILED\n" : "all slider tests passed\n", fails);
  return fails != 0;
}
