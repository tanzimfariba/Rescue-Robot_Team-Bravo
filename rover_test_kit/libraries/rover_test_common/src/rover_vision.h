#pragma once
// Vision logic shared by the S3 tests. No Arduino calls, so it also compiles on a PC.
// Works on an 80x60 sample (every 4th pixel) of a 320x240 RGB888 frame.
#include <stdint.h>
#include <string.h>
#include <math.h>

#define VIS_W 80
#define VIS_H 60
#define VIS_STEP 4
#define FRAME_W 320

enum ColorId : uint8_t { COL_NONE = 0, COL_RED, COL_GREEN, COL_BLUE, COL_YELLOW };
static const char* const COLOR_NAMES[5] = {"none", "red", "green", "blue", "yellow"};

struct ColorCfg {
  int sat = 45;       // pixel needs saturation ABOVE this (percent)
  int val = 60;       // pixel needs brightness ABOVE this (0-255)
  bool bgr = true;    // byte order coming out of fmt2rgb888 (VERIFY on hardware)
  // Hue ranges in degrees. lo > hi means the range wraps through 0 (red).
  // These are my defaults, not copied from your main firmware: compare and tune.
  int hueLo[5] = {0, 345, 80, 190, 40};
  int hueHi[5] = {0, 15, 160, 260, 70};
};

struct ShapeCfg {
  float rectFill = 0.88f;   // fill above this: rectangle / square
  float circFill = 0.68f;   // fill above this (and below rectFill): circle, else triangle
  float sqTol = 0.15f;      // |aspect - 1| within this: square, else rectangle
};

struct Blob {
  uint16_t n = 0;
  uint8_t minx = 255, miny = 255, maxx = 0, maxy = 0;
  uint32_t sx = 0, sy = 0;
};

struct VisionResult {
  Blob blob[5];                    // index = ColorId
  uint8_t mask[VIS_W * VIS_H];     // ColorId per sampled pixel
  uint8_t centre[3];               // R,G,B of the centre sample, after byte-order fix
};

inline uint8_t classifyPixel(const ColorCfg& c, uint8_t r, uint8_t g, uint8_t b) {
  int mx = r > g ? (r > b ? r : b) : (g > b ? g : b);
  int mn = r < g ? (r < b ? r : b) : (g < b ? g : b);
  int d = mx - mn;
  if (mx <= c.val || d * 100 <= c.sat * mx) return COL_NONE;   // too dark or too grey
  int h;
  if (mx == r) h = 60 * (g - b) / d;
  else if (mx == g) h = 120 + 60 * (b - r) / d;
  else h = 240 + 60 * (r - g) / d;
  if (h < 0) h += 360;
  for (int k = 1; k <= 4; k++) {
    bool in = c.hueLo[k] <= c.hueHi[k] ? (h >= c.hueLo[k] && h <= c.hueHi[k])
                                       : (h >= c.hueLo[k] || h <= c.hueHi[k]);
    if (in) return (uint8_t)k;
  }
  return COL_NONE;
}

inline void sampleFrame(const uint8_t* rgb, const ColorCfg& c, VisionResult& out) {
  for (int k = 0; k < 5; k++) out.blob[k] = Blob();
  for (int y = 0; y < VIS_H; y++) {
    for (int x = 0; x < VIS_W; x++) {
      const uint8_t* p = rgb + ((y * VIS_STEP) * FRAME_W + x * VIS_STEP) * 3;
      uint8_t r = c.bgr ? p[2] : p[0], g = p[1], b = c.bgr ? p[0] : p[2];
      if (x == VIS_W / 2 && y == VIS_H / 2) { out.centre[0] = r; out.centre[1] = g; out.centre[2] = b; }
      uint8_t k = classifyPixel(c, r, g, b);
      out.mask[y * VIS_W + x] = k;
      if (!k) continue;
      Blob& bl = out.blob[k];
      bl.n++; bl.sx += x; bl.sy += y;
      if (x < bl.minx) bl.minx = x;
      if (x > bl.maxx) bl.maxx = x;
      if (y < bl.miny) bl.miny = y;
      if (y > bl.maxy) bl.maxy = y;
    }
  }
}

// Colour with the most pixels, or COL_NONE if it has fewer than minPix.
inline int dominantColor(const VisionResult& r, int minPix) {
  int best = COL_NONE;
  uint16_t bestN = 0;
  for (int k = 1; k <= 4; k++) if (r.blob[k].n > bestN) { best = k; bestN = r.blob[k].n; }
  return bestN >= minPix ? best : COL_NONE;
}

inline const char* classifyShape(const ShapeCfg& s, float fill, float aspect) {
  if (fill > s.rectFill) return fabsf(aspect - 1.0f) <= s.sqTol ? "square" : "rectangle";
  if (fill > s.circFill) return "circle";
  return "triangle";
}
