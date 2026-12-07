// slider.h - text sliders + PuTTY mouse decoding (pure logic, testable on a PC)
//
// PuTTY (like xterm) reports mouse clicks when the board sends
//   ESC[?1002h  (report press / drag-with-button / release)
//   ESC[?1006h  (SGR format: ESC[<b;col;rowM = press/drag, ...m = release)
// b: 0 = left press, 32 = left drag (motion with button held), 64/65 = wheel up/down.
// col/row are 1-based screen cells.
#pragma once
#include <stdint.h>

// One joint line in the dashboard (fits in an 80-column PuTTY window):
//   J1 EN   -90[-----------o--------|----#---------------]90   p=  12.3 g= 30.0 35C
//   ^col 1     ^col 12 '['  slider cells: col 13 .. 53       ^col 54 ']'
static const int SLIDER_W    = 41;   // cells; -90..90 deg -> 4.5 deg per cell
static const int SLIDER_COL0 = 13;   // screen column of the first slider cell

// Screen column -> slider cell 0..W-1 (clamped, so dragging past the ends works).
static inline int slider_col_to_cell(int col) {
  int c = col - SLIDER_COL0;
  return c < 0 ? 0 : (c >= SLIDER_W ? SLIDER_W - 1 : c);
}

// Is the column on the slider (including its '[' and ']')?
static inline bool slider_col_hit(int col) {
  return col >= SLIDER_COL0 - 1 && col <= SLIDER_COL0 + SLIDER_W;
}

// Slider cell -> degrees (cell 0 = lo, cell W-1 = hi).
static inline float slider_cell_deg(int cell, float lo, float hi) {
  return lo + (hi - lo) * (float)cell / (float)(SLIDER_W - 1);
}

// Degrees -> slider cell; -1 if below lo, SLIDER_W if above hi.
static inline int slider_deg_cell(float deg, float lo, float hi) {
  if (deg < lo) return -1;
  if (deg > hi) return SLIDER_W;
  float x = (deg - lo) / (hi - lo) * (float)(SLIDER_W - 1);
  int c = (int)(x + 0.5f);
  return c >= SLIDER_W ? SLIDER_W - 1 : c;
}

// ---------------------------------------------------------------------------
// Escape-sequence parser. Feed every received char:
//   ESC_PASS  -> not part of an escape sequence: handle it as a normal key
//   ESC_EAT   -> swallowed (part of a sequence, e.g. arrow keys)
//   ESC_MOUSE -> a mouse report is complete: see ev
// ---------------------------------------------------------------------------
enum EscResult { ESC_PASS = 0, ESC_EAT = 1, ESC_MOUSE = 2 };

struct MouseEvent { int b; int col; int row; bool release; };

struct EscParser {
  uint8_t    st;        // 0 idle, 1 got ESC, 2 inside ESC[ ..., 3 skipping a too-long one
  char       buf[16];
  uint8_t    n;
  MouseEvent ev;
};

static inline void esc_reset(EscParser& p) { p.st = 0; p.n = 0; }

static inline bool esc_parse_mouse(const char* s, uint8_t n, MouseEvent& ev) {
  // s = "<b;col;row" (without the final M/m)
  if (n < 6 || s[0] != '<') return false;
  int v[3] = { 0, 0, 0 }, k = 0; bool digit = false;
  for (uint8_t i = 1; i < n; ++i) {
    char c = s[i];
    if (c >= '0' && c <= '9') { v[k] = v[k] * 10 + (c - '0'); digit = true; }
    else if (c == ';') { if (!digit || ++k > 2) return false; digit = false; }
    else return false;
  }
  if (k != 2 || !digit) return false;
  ev.b = v[0]; ev.col = v[1]; ev.row = v[2];
  return true;
}

static inline EscResult esc_feed(EscParser& p, char c) {
  switch (p.st) {
    case 0:
      if (c == 0x1b) { p.st = 1; return ESC_EAT; }
      return ESC_PASS;
    case 1:
      if (c == '[') { p.st = 2; p.n = 0; return ESC_EAT; }
      p.st = 0;
      return c == 0x1b ? (p.st = 1, ESC_EAT) : ESC_PASS;   // lone ESC: ignore it
    default:
      if (c >= 0x40 && c <= 0x7e) {                         // final byte
        bool skipped = (p.st == 3);
        p.st = 0;
        if (skipped) return ESC_EAT;
        if ((c == 'M' || c == 'm') && esc_parse_mouse(p.buf, p.n, p.ev)) {
          p.ev.release = (c == 'm');
          return ESC_MOUSE;
        }
        return ESC_EAT;
      }
      if (p.n < sizeof(p.buf)) p.buf[p.n++] = c;
      else p.st = 3;                                        // too long: skip to its end
      return ESC_EAT;
  }
}
