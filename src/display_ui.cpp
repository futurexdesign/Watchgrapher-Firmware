/**
 * @file display_ui.cpp
 * @brief SH1107 128×128 OLED readout on core 1.
 *
 * Layout (pixels; fonts 6×8 / 12×16 / 18×24 at text size 1 / 2 / 3):
 *
 *     y   0-15   28,800 bph                       (GPS)   header (or status)
 *     y  17      ─────────────────────────────────────
 *     y  21      RATE                           10s avg   (avg_s)
 *     y  31-54          +12.3 s/d                         size 3, centred
 *     y  59      ─────────────────────────────────────
 *     y  62      AMP LA 52°        BEAT ERR               LA = lift angle
 *     y  72-87   285°              0.4ms                  size 2
 *     y  91      ─────────────────────────────────────
 *     y  94      TREND 2 min                   ±5 s/d
 *     y 104-127  rate trend, 1 px per second, zero line dotted
 *
 * The GPS badge (top right, only in PPS builds) is solid while the timebase is
 * disciplined by GPS 1 PPS and an outline while it is not.
 *
 * Rate, amplitude and beat error are the rolling means over the configured
 * integration time (beat param avg_s, default 10 s). They show as
 * placeholders until timing is locked on a verified timebase; the trend has a
 * gap wherever there was no lock.
 *
 * In USB microphone mode (snapshot {@code standalone} false) everything below
 * the header rule is replaced by "USB AUDIO" and input/output meters (see
 * {@link draw_usb_audio}); the header is unchanged. The trend keeps sampling
 * as above, so it is intact when the user switches back to standalone.
 *
 * In a quartz mode (snapshot {@code quartz.mode} not mechanical) a quartz
 * layout replaces the one above; see "Quartz layouts" below and
 * docs/DISPLAY.md. The trend keeps sampling (it records gaps) so it is
 * intact when the user switches back to mechanical.
 *
 * @see display_ui.h
 */

#include "display_ui.h"

#include "board_config.h"

#if DISPLAY_SH1107

#include "ui_format.h"
#include "ui_snapshot.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <Arduino.h>
#include <Wire.h>
#include <hardware/sync.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>

/* RP2350 I²C pin map: GPIO n is I2C((n / 2) % 2), SDA if n is even. */
static_assert((DISPLAY_SDA_GPIO % 4 == 0 && DISPLAY_SCL_GPIO % 4 == 1) ||
                  (DISPLAY_SDA_GPIO % 4 == 2 && DISPLAY_SCL_GPIO % 4 == 3),
              "DISPLAY_SDA_GPIO / DISPLAY_SCL_GPIO must be an SDA/SCL pair of one I2C block");
static_assert(DISPLAY_ROTATION >= 0 && DISPLAY_ROTATION <= 3, "DISPLAY_ROTATION is 0..3");
static_assert(DISPLAY_CONTRAST >= 1 && DISPLAY_CONTRAST <= 255, "DISPLAY_CONTRAST is 1..255");

namespace {

constexpr int16_t kSize = 128;
constexpr uint32_t kI2cHz = 400000u;  /* SH1107 fast-mode limit; 2 KB ≈ 55 ms */
constexpr uint32_t kFrameMs = 500u;    /* 2 Hz for timing readouts and idle */
constexpr uint32_t kUsbFrameMs = 50u;  /* Animate between DSP snapshots. */
constexpr uint32_t kTrendMs = 1000u;  /* one trend column per second */
constexpr uint32_t kProbeMs = 2000u;  /* look for a (re)connected display */
constexpr uint32_t kRecheckMs = 5000u;
constexpr uint8_t kContrastIdle = 0x04;
constexpr uint8_t kDegree = 248;      /* '°' (CP437) */
constexpr uint8_t kPlusMinus = 241;   /* '±' */

/* Trend graph geometry. */
constexpr int16_t kTrendTop = 104;
constexpr int16_t kTrendBottom = 127;
constexpr int16_t kTrendMid = (kTrendTop + kTrendBottom) / 2;
constexpr int16_t kTrendHalf = (kTrendBottom - kTrendTop) / 2;
constexpr uint32_t kTrendLen = 120; /* 2 minutes */
constexpr int16_t kTrendX0 = (kSize - static_cast<int16_t>(kTrendLen)) / 2;

TwoWire &bus() {
  return ((DISPLAY_SDA_GPIO / 2) % 2 == 0) ? Wire : Wire1;
}

/*
 * Created per successful init and deleted on loss: the library allocates its
 * I2C device object and frame buffer in begin() and only frees them in the
 * destructor, so re-running begin() on the same object after a hot-plug
 * would leak.
 */
Adafruit_SH1107 *g_oled = nullptr;
bool g_ready = false;
uint8_t g_addr = 0; /* address the display answered at, 0 = none */

/* Bus diagnostics for display_ui_get_status (written by core 1 only). */
constexpr uint8_t kMaxFound = 8;
volatile uint32_t g_status_seq = 0;
display_ui_status_t g_status = {};
uint32_t g_last_probe_ms = 0;
uint32_t g_last_check_ms = 0;
uint32_t g_last_trend_ms = 0;

/** Rate history, oldest first after {@code g_trend_head}; NaN = gap. */
float g_trend[kTrendLen];
uint32_t g_trend_head = 0;

/*
 * Live settings from core 0 (CLI {@code display contrast|period}); core 1
 * applies them on its next frame. Single 32-bit words, so no lock is needed.
 */
volatile uint32_t g_contrast_req = DISPLAY_CONTRAST;
volatile uint32_t g_period_req = 0u; /* 0 = choose the period by mode */
volatile uint32_t g_default_period_ms = kFrameMs;
uint8_t g_contrast_applied = 0; /* 0 = not sent since init */

/** The SH1107 stores one byte per column in each eight-row page. */
constexpr uint8_t kPageCount = kSize / 8;
std::array<uint8_t, kSize * kPageCount> g_sent_frame{};
bool g_sent_frame_valid = false;

/**
 * GPS badge: "GPS" in a 23 × 11 pill, inverse (solid) when {@code locked},
 * an outline otherwise.
 */
void draw_gps(int16_t x0, int16_t y0, bool locked) {
  constexpr int16_t kW = 23, kH = 11, kR = 5;
  if (locked) {
    g_oled->fillRoundRect(x0, y0, kW, kH, kR, SH110X_WHITE);
    g_oled->setTextColor(SH110X_BLACK);
  } else {
    g_oled->drawRoundRect(x0, y0, kW, kH, kR, SH110X_WHITE);
  }
  g_oled->setTextSize(1);
  g_oled->setCursor(x0 + 3, y0 + 2);
  g_oled->print("GPS");
  g_oled->setTextColor(SH110X_WHITE);
}

/**
 * Bluetooth badge: an 11 x 11 px rounded square with the 5 x 9 px rune, drawn
 * like {@link draw_gps}: same top edge and height, rounded corners from the
 * shared {@code kUiBleRadius} (3 px; a 5 px radius would turn the 11 px square
 * into a circle and clip the rune).
 * - Outline with a white rune: BLE is on, no central connected (advertising).
 * - Solid white with a black rune: a central is connected.
 *
 * The rune sits at (x0 + 3, y0 + 1): (11 - 5) / 2 = 3 px each side
 * horizontally and (11 - 9) / 2 = 1 px vertically. The state is part of the
 * frame buffer, so a change is picked up by the page diff.
 */
void draw_ble(int16_t x0, int16_t y0, bool connected) {
  const uint16_t rune = connected ? SH110X_BLACK : SH110X_WHITE;
  if (connected) {
    g_oled->fillRoundRect(x0, y0, kUiBleW, kUiBleW, kUiBleRadius, SH110X_WHITE);
  } else {
    g_oled->drawRoundRect(x0, y0, kUiBleW, kUiBleW, kUiBleRadius, SH110X_WHITE);
  }
  g_oled->drawBitmap(static_cast<int16_t>(x0 + 3), static_cast<int16_t>(y0 + 1),
                     kUiBleRune, kUiBleRuneW, kUiBleRuneH, rune);
}

/** Publishes {@code g_status} edits made inside {@code fn} (seqlock writer). */
template <typename F> void update_status(F fn) {
  g_status_seq = g_status_seq + 1u;
  __dmb();
  fn(g_status);
  __dmb();
  g_status_seq = g_status_seq + 1u;
}

/** Writes a column span in the SH1107's page addressing mode. */
bool write_page_span(uint8_t page, uint8_t first, const uint8_t *data, size_t n) {
  constexpr uint8_t kCommand = 0x00;
  constexpr uint8_t kData = 0x40;
  constexpr size_t kChunkBytes = 31; /* Leave one byte for the control prefix. */
  const uint8_t address[] = {kCommand, static_cast<uint8_t>(0xB0 | page),
                             static_cast<uint8_t>(0x10 | (first >> 4)),
                             static_cast<uint8_t>(first & 0x0F)};
  TwoWire &wire = bus();
  wire.beginTransmission(g_addr);
  const size_t address_bytes = wire.write(address, sizeof(address));
  if (wire.endTransmission() != 0 || address_bytes != sizeof(address)) {
    return false;
  }
  while (n > 0) {
    const size_t chunk = std::min(n, kChunkBytes);
    wire.beginTransmission(g_addr);
    const size_t prefix_bytes = wire.write(kData);
    const size_t data_bytes = wire.write(data, chunk);
    if (wire.endTransmission() != 0 || prefix_bytes != 1 || data_bytes != chunk) {
      return false;
    }
    data += chunk;
    n -= chunk;
    yield();
  }
  return true;
}

/**
 * Sends the span between the first and last changed column on each page.
 * Compare the native frame buffers after GFX has applied the rotation.
 */
void flush_frame() {
  const uint8_t *frame = g_oled->getBuffer();
  bool changed = false;
  for (uint8_t page = 0; page < kPageCount; ++page) {
    const size_t offset = static_cast<size_t>(page) * kSize;
    const uint8_t *pixels = frame + offset;
    const uint8_t *sent = g_sent_frame.data() + offset;
    int16_t first = 0;
    int16_t end = kSize;
    if (g_sent_frame_valid) {
      while (first < end && pixels[first] == sent[first]) {
        ++first;
      }
      while (end > first && pixels[end - 1] == sent[end - 1]) {
        --end;
      }
    }
    if (first == end) {
      continue;
    }
    if (!write_page_span(page, static_cast<uint8_t>(first), pixels + first, end - first)) {
      /* The panel may have accepted only part of the frame. Resync next time. */
      g_sent_frame_valid = false;
      return;
    }
    changed = true;
  }
  if (changed) {
    memcpy(g_sent_frame.data(), frame, g_sent_frame.size());
    g_sent_frame_valid = true;
    update_status([](display_ui_status_t &st) { st.frames_sent++; });
  } else {
    update_status([](display_ui_status_t &st) { st.frames_skipped++; });
  }
}

bool probe_addr(uint8_t addr) {
  bus().beginTransmission(addr);
  return bus().endTransmission() == 0;
}

/** Records every 7-bit address that ACKs (for the CLI {@code display} report). */
void scan_bus(uint32_t now) {
  uint8_t found[kMaxFound];
  uint8_t n = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (probe_addr(a) && n < kMaxFound) {
      found[n++] = a;
    }
  }
  update_status([&](display_ui_status_t &st) {
    memcpy(st.found, found, n);
    st.found_n = n;
    st.last_scan_ms = now;
  });
}

/**
 * Finds the display: the configured address first, then its SH1107 / SSD1306
 * sibling (0x3C <-> 0x3D), since modules ship strapped either way.
 *
 * @return The address that answered, or 0.
 */
uint8_t find_display() {
  const uint8_t candidates[] = {static_cast<uint8_t>(DISPLAY_I2C_ADDR),
                                static_cast<uint8_t>(DISPLAY_I2C_ADDR ^ 0x01u)};
  for (uint8_t a : candidates) {
    if (probe_addr(a)) {
      return a;
    }
  }
  return 0;
}

/** Creates and initialises the driver at {@code addr}. */
bool init_display(uint8_t addr) {
  delete g_oled;
  g_oled = new Adafruit_SH1107(kSize, kSize, &bus(), -1, kI2cHz, kI2cHz);
  if (!g_oled || !g_oled->begin(addr, false)) {
    delete g_oled;
    g_oled = nullptr;
    return false;
  }
  g_oled->setRotation(DISPLAY_ROTATION);
  g_oled->cp437(true);
  g_contrast_applied = 0;
  g_sent_frame_valid = false;
  return true;
}

bool is_locked(const ui_snapshot_t &s, bool have) {
  return have && s.streaming && s.timebase_ok && s.locked;
}

/** Header text while there is no lock. */
const char *status_text(const ui_snapshot_t &s, bool have) {
  if (!have) {
    return "starting...";
  }
  if (!s.streaming) {
    return s.standalone ? "stopped" : "no stream";
  }
  if (!s.timebase_ok) {
    return "clock check";
  }
  if (s.events_seen == 0u) {
    return "listening";
  }
  return "locking...";
}

void trend_push(float v) {
  g_trend[g_trend_head] = v;
  g_trend_head = (g_trend_head + 1u) % kTrendLen;
}

/** Text width in pixels for the classic font at {@code size}. */
int16_t text_w(const char *s, uint8_t size) {
  return static_cast<int16_t>(strlen(s) * 6u * size);
}

/** Layout for the right-hand header elements of snapshot {@code s}. */
UiHeaderLayout header_layout(const ui_snapshot_t &s) {
  return ui_header_layout(s.pps_enabled, s.ble_built && s.ble_enabled,
                          s.standalone);
}

/**
 * Mode tag "SA" (standalone) or "USB" at the position the layout gives it:
 * right-aligned, left of the Bluetooth and GPS badges when present.
 */
void draw_mode_tag(const ui_snapshot_t &s, const UiHeaderLayout &l) {
  g_oled->setTextSize(1);
  g_oled->setCursor(static_cast<int16_t>(l.tag_x), 4);
  g_oled->print(s.standalone ? "SA" : "USB");
}

/** Draws the Bluetooth and GPS badges at their layout positions. */
void draw_right_badges(const ui_snapshot_t &s, const UiHeaderLayout &l) {
  if (l.ble_x >= 0) {
    draw_ble(static_cast<int16_t>(l.ble_x), 2, s.ble_connected);
  }
  if (l.gps_x >= 0) {
    draw_gps(static_cast<int16_t>(l.gps_x), 2, s.pps_locked);
  }
}

void draw_header(const ui_snapshot_t &s, bool have, bool locked) {
  g_oled->setTextSize(1);
  g_oled->setCursor(0, 4);
  if (locked) {
    char vph[12];
    ui_format_thousands(s.vph, vph, sizeof(vph));
    g_oled->print(vph);
    g_oled->print(" bph");
  } else {
    g_oled->print(status_text(s, have));
  }
  if (have) {
    const UiHeaderLayout l = header_layout(s);
    draw_mode_tag(s, l);
    draw_right_badges(s, l);
  }
  g_oled->drawFastHLine(0, 17, kSize, SH110X_WHITE);
}

void draw_rate(const ui_snapshot_t &s, bool locked) {
  char rate[8];
  ui_format_rate(locked && s.avg.rate_valid, s.avg.rate_s_day, rate, sizeof(rate));
  g_oled->setTextSize(1);
  g_oled->setCursor(0, 21);
  g_oled->print("RATE");
  char cap[12];
  if (s.avg_s > 0.f) {
    snprintf(cap, sizeof(cap), "%gs avg", static_cast<double>(s.avg_s));
  } else {
    snprintf(cap, sizeof(cap), "avg");
  }
  g_oled->setCursor(kSize - text_w(cap, 1), 21);
  g_oled->print(cap);

  /* Centre value + units as one group. */
  const int16_t w = text_w(rate, 3) + 3 + text_w("s/d", 1);
  const int16_t x = (kSize - w) / 2;
  g_oled->setTextSize(3);
  g_oled->setCursor(x, 31);
  g_oled->print(rate);
  g_oled->setTextSize(1);
  g_oled->setCursor(x + text_w(rate, 3) + 3, 45);
  g_oled->print("s/d");
  g_oled->drawFastHLine(0, 59, kSize, SH110X_WHITE);
}

void draw_amp_be(const ui_snapshot_t &s, bool locked) {
  char amp[8], be[8];
  ui_format_amp(locked && s.avg.amplitude_valid, s.avg.amplitude_deg, amp, sizeof(amp));
  ui_format_be(locked && s.avg.beat_error_valid, s.avg.beat_error_ms, be, sizeof(be));
  constexpr int16_t kCol2 = 68;

  g_oled->setTextSize(1);
  char lift[8];
  ui_format_lift(s.lift_angle_deg, lift, sizeof(lift));
  g_oled->setCursor(0, 62);
  g_oled->print("AMP LA ");
  g_oled->print(lift);
  g_oled->write(kDegree);
  g_oled->setCursor(kCol2, 62);
  g_oled->print("BEAT ERR");

  g_oled->setTextSize(2);
  g_oled->setCursor(0, 72);
  g_oled->print(amp);
  /* The CP437 '°' is a heavy blob at size 2; a small ring reads better. */
  g_oled->drawCircle(text_w(amp, 2) + 3, 75, 2, SH110X_WHITE);
  g_oled->setCursor(kCol2, 72);
  g_oled->print(be);
  g_oled->setTextSize(1);
  g_oled->setCursor(kCol2 + text_w(be, 2) + 2, 80);
  g_oled->print("ms");
  g_oled->drawFastHLine(0, 91, kSize, SH110X_WHITE);
}

void draw_trend() {
  /* Unroll the ring oldest → newest. */
  float v[kTrendLen];
  for (uint32_t i = 0; i < kTrendLen; i++) {
    v[i] = g_trend[(g_trend_head + i) % kTrendLen];
  }
  const float scale = ui_trend_scale(v, kTrendLen);

  char cap[16];
  snprintf(cap, sizeof(cap), "%c%.0f s/d", static_cast<char>(kPlusMinus),
           static_cast<double>(scale));
  g_oled->setTextSize(1);
  g_oled->setCursor(0, 94);
  g_oled->print("TREND 2 min");
  g_oled->setCursor(kSize - text_w(cap, 1), 94);
  g_oled->print(cap);

  /* Dotted zero line. */
  for (int16_t x = kTrendX0; x < kTrendX0 + static_cast<int16_t>(kTrendLen); x += 3) {
    g_oled->drawPixel(x, kTrendMid, SH110X_WHITE);
  }

  int16_t prev_y = -1;
  for (uint32_t i = 0; i < kTrendLen; i++) {
    if (!std::isfinite(v[i])) {
      prev_y = -1; /* gap */
      continue;
    }
    /* Positive (fast) plots upwards. */
    float yf = static_cast<float>(kTrendMid) - v[i] / scale * static_cast<float>(kTrendHalf);
    yf = fminf(static_cast<float>(kTrendBottom), fmaxf(static_cast<float>(kTrendTop), yf));
    const auto y = static_cast<int16_t>(lroundf(yf));
    const auto x = static_cast<int16_t>(kTrendX0 + static_cast<int16_t>(i));
    if (prev_y >= 0) {
      g_oled->drawLine(x - 1, prev_y, x, y, SH110X_WHITE);
    } else {
      g_oled->drawPixel(x, y, SH110X_WHITE);
    }
    prev_y = y;
  }
}

/* ---- Quartz layouts -----------------------------------------------------
 *
 * Shared frame (pixels; size-1 rows are 8 px tall):
 *
 *     y   0-15   MOTOR [UNCAL]                   (GPS)   mode tag, badges
 *     y  17      ─────────────────────────────────────
 *     y  21      corrected                               status line
 *     y  31-54        +0.273 s/d                         size 3, centred
 *     y  59      ─────────────────────────────────────
 *     y  62..99  four label / value rows, 10 px pitch    mode details
 *     y 101      ─────────────────────────────────────
 *     y 104-126  two 11 px hint bars, or the LCD note
 *
 * Priority (what wins space, highest first), so the screen stays honest even
 * when the details are unreadable at a glance:
 *   1. headline rate, with the §5 status directly above it — a rate without
 *      its status can mislead (handoff §8 "Gate length");
 *   2. UNCAL — the board clock alone can be ±1.7 s/d off;
 *   3. hints, CLIP before WEAK — they tell the user to change the setup;
 *   4. raw rate, inhibition period, jump (µs, n), gate progress, in that
 *      order; the jump's "@8192" suffix is the first thing dropped;
 *   5. the LCD "before inhibition" note, only when no hint needs the space.
 * The rows never move between states: a value that is not known yet shows
 * "--" / "---", so the eye finds the same field in the same place.
 */

constexpr uint8_t kMicro = 230;   /* 'µ' (CP437) */
constexpr int16_t kQStatusY = 21; /* status line, where mechanical has "RATE" */
constexpr int16_t kQRateY = 31;   /* size-3 headline top */
constexpr int16_t kQUnitY = 45;   /* "s/d" beside it, on the size-3 baseline */
constexpr int16_t kQUnitGap = 2;  /* 6-char value + gap + "s/d" = 128 px */
constexpr int16_t kQRowTop = 62;  /* first detail row */
constexpr int16_t kQRowPitch = 10;    /* 8 px glyphs + 2 px leading */
constexpr int16_t kQHintRule = 101;   /* rule above the hint area */
constexpr int16_t kQHintTop = 104;    /* first hint bar */
constexpr int16_t kQHintH = 11;       /* bar height: 8 px glyphs + 2 + 1 */
constexpr int16_t kQHintPitch = 12;   /* bars at 104-114 and 116-126 */
constexpr std::size_t kQMaxHints = 2; /* bars that fit below the rule */

/** Weak-signal hint text (handoff §8); the clip text is per mode, see
 * {@link ui_quartz_clip_hint}. */
constexpr const char *kHintWeak = "WEAK: reposition";

/** The 8192 Hz reference the jump count "n" is in, appended when it fits. */
constexpr const char *kJumpRef = "@8192";

/**
 * Inverse badge: {@code text} in black on a white rounded rectangle, 11 px
 * tall, padded 3 px each side (same metrics as the GPS pill).
 */
void draw_badge(int16_t x0, int16_t y0, const char *text) {
  const int16_t w = static_cast<int16_t>(ui_badge_w(strlen(text)));
  g_oled->fillRoundRect(x0, y0, w, kUiBadgeH, kUiBadgeRadius, SH110X_WHITE);
  g_oled->setTextColor(SH110X_BLACK);
  g_oled->setTextSize(1);
  g_oled->setCursor(x0 + kUiBadgePad, y0 + 2);
  g_oled->print(text);
  g_oled->setTextColor(SH110X_WHITE);
}

/**
 * Header: mode tag at the left (in the same spot as the mechanical bph),
 * an inverse UNCAL badge (UNC when space is short) after it when no timebase
 * correction is applied, and the Bluetooth and GPS badges at the right as in
 * the mechanical layout.
 */
void draw_quartz_header(const ui_snapshot_t &s) {
  const char *tag = ui_quartz_mode_tag(s.quartz.mode);
  g_oled->setTextSize(1);
  g_oled->setCursor(0, 4);
  g_oled->print(tag);
  const UiHeaderLayout l = header_layout(s);
  if (!s.quartz.calibrated) {
    /* "UNCAL" when it fits left of the tag, else the short "UNC". */
    const UiUncalBadge b = ui_quartz_uncal_badge(tag, l.max_left_px);
    draw_badge(static_cast<int16_t>(b.x), 2, b.text);
  }
  draw_mode_tag(s, l);
  draw_right_badges(s, l);
  g_oled->drawFastHLine(0, 17, kSize, SH110X_WHITE);
}

/**
 * Status line and headline rate. The status takes the place of the
 * mechanical "RATE" caption: the "s/d" unit already says what the number
 * is, and the full 21-character row is needed for "need 1 more cycle".
 *
 * @param status Status text (≤ {@link kUiStatusMaxChars} characters).
 * @param valid  The rate is meaningful.
 * @param s_day  Rate (s/d).
 */
void draw_quartz_headline(const char *status, bool valid, float s_day) {
  g_oled->setTextSize(1);
  g_oled->setCursor(0, kQStatusY);
  g_oled->print(status);

  char rate[kUiQuartzRateMaxChars + 1];
  ui_format_quartz_rate(valid, s_day, rate, sizeof(rate));
  /* Centre value + unit as one group, like the mechanical rate; the widest
   * value fills the panel exactly (see kQUnitGap). */
  const int16_t w =
      static_cast<int16_t>(text_w(rate, 3) + kQUnitGap + text_w("s/d", 1));
  const int16_t x = static_cast<int16_t>((kSize - w) / 2);
  g_oled->setTextSize(3);
  g_oled->setCursor(x, kQRateY);
  g_oled->print(rate);
  g_oled->setTextSize(1);
  g_oled->setCursor(static_cast<int16_t>(x + text_w(rate, 3) + kQUnitGap),
                    kQUnitY);
  g_oled->print("s/d");
  g_oled->drawFastHLine(0, 59, kSize, SH110X_WHITE);
}

/**
 * One detail row: {@code label} left, {@code value} right-aligned, so values
 * of different widths line up on the right edge.
 *
 * @param row Row index 0..3 below the headline.
 */
void draw_row(int row, const char *label, const char *value) {
  const auto y = static_cast<int16_t>(kQRowTop + row * kQRowPitch);
  g_oled->setTextSize(1);
  g_oled->setCursor(0, y);
  g_oled->print(label);
  g_oled->setCursor(static_cast<int16_t>(kSize - text_w(value, 1)), y);
  g_oled->print(value);
}

/**
 * Appends {@code suffix} to {@code buf} (capacity {@code n}) if the result,
 * printed at size 1 to the right of {@code label} with at least one space
 * between them, still fits the panel width.
 */
void append_if_fits(char *buf, std::size_t n, const char *label,
                    const char *suffix) {
  const std::size_t len = strlen(buf) + strlen(suffix);
  if (len + 1u <= n &&
      text_w(label, 1) + 6 + static_cast<int16_t>(len * 6u) <= kSize) {
    strncat(buf, suffix, n - strlen(buf) - 1u);
  }
}

/**
 * Hint area. Hints are inverse full-width bars so they stand out from the
 * values; {@code hints} holds up to {@link kQMaxHints} non-null texts in
 * priority order. When there are none, the optional {@code note} lines are
 * printed plainly in the same space.
 */
void draw_hint_area(const std::array<const char *, kQMaxHints> &hints,
                    const std::array<const char *, 2> &note) {
  g_oled->drawFastHLine(0, kQHintRule, kSize, SH110X_WHITE);
  const bool any_hint = hints[0] != nullptr;
  for (std::size_t i = 0; i < kQMaxHints; i++) {
    const auto y =
        static_cast<int16_t>(kQHintTop + static_cast<int16_t>(i) * kQHintPitch);
    const char *text = any_hint ? hints[i] : note[i];
    if (text == nullptr) {
      continue;
    }
    const auto x = static_cast<int16_t>((kSize - text_w(text, 1)) / 2);
    g_oled->setTextSize(1);
    if (any_hint) {
      g_oled->fillRect(0, y, kSize, kQHintH, SH110X_WHITE);
      g_oled->setTextColor(SH110X_BLACK);
    }
    g_oled->setCursor(x, y + 2);
    g_oled->print(text);
    g_oled->setTextColor(SH110X_WHITE);
  }
}

/**
 * Setup hints in priority order: clipping first (the setup is wrong and the
 * pulse-shape estimates are void), then weak signal. Both can be set (the
 * clip flag latches since the start), so both bars may show. The clip text
 * names the jumper of the channel in use (JP1 LEFT, JP2 RIGHT); the weak
 * flag is only ever set in motor mode.
 */
[[nodiscard]] std::array<const char *, kQMaxHints>
quartz_hints(const ui_quartz_t &q) {
  std::array<const char *, kQMaxHints> out{};
  std::size_t n = 0;
  if (q.hint_clipped) {
    out[n++] = ui_quartz_clip_hint(q.mode);
  }
  if (q.hint_weak_signal) {
    out[n++] = kHintWeak;
  }
  return out;
}

/**
 * Motor layout: rate with inhibition as the headline once it is corrected,
 * otherwise the raw rate (handoff §5), then raw rate, inhibition period,
 * last jump and gate progress.
 */
void draw_motor(const ui_snapshot_t &s) {
  const ui_quartz_t &q = s.quartz;
  const bool corrected = q.inhibition == DSP_QUARTZ_INHIB_CORRECTED;
  draw_quartz_headline(ui_quartz_status_text(s.streaming, s.standalone, q.mode,
                                             q.state, q.inhibition),
                       corrected ? q.rate_valid : q.raw_rate_valid,
                       corrected ? q.rate_s_day : q.raw_rate_s_day);

  char v[24];
  ui_format_quartz_rate(q.raw_rate_valid, q.raw_rate_s_day, v, sizeof(v));
  strncat(v, " s/d", sizeof(v) - strlen(v) - 1u);
  draw_row(0, "raw", v);

  ui_format_seconds(q.inhibition_period_valid, q.inhibition_period_s, v,
                    sizeof(v));
  if (q.inhibition_period_valid) {
    strncat(v, " s", sizeof(v) - strlen(v) - 1u);
  }
  draw_row(1, "inhib period", v);

  const bool have_jump = q.jump_us > 0.f; /* 0 until the first event */
  ui_format_jump(have_jump, q.jump_us, q.jump_n, static_cast<char>(kMicro), v,
                 sizeof(v));
  if (have_jump) {
    append_if_fits(v, sizeof(v), "jump", kJumpRef);
  }
  draw_row(2, "jump", v);

  ui_format_gate(q.elapsed_s, q.gate_s, q.state == DSP_QUARTZ_STATE_DONE, v,
                 sizeof(v));
  draw_row(3, "gate", v);

  draw_hint_area(quartz_hints(q), {nullptr, nullptr});
}

/**
 * LCD and tuning-fork layout: headline phase-slope rate, the reference
 * frequency (LCD pattern rate f0 or fork f_nom), phase blocks in the fit and
 * elapsed time. The LCD gets a note that its rate is the oscillator before
 * inhibition (handoff §3.3 / §8), so a difference from the motor rate on the
 * same watch is not mistaken for an error.
 */
void draw_tone(const ui_snapshot_t &s) {
  const ui_quartz_t &q = s.quartz;
  const bool lcd = q.mode == DSP_QUARTZ_MODE_LCD;
  draw_quartz_headline(ui_quartz_status_text(s.streaming, s.standalone, q.mode,
                                             q.state, q.inhibition),
                       q.rate_valid, q.rate_s_day);

  char v[16];
  /* ref_hz is 0 until the LCD pattern search succeeds: shows "--". */
  ui_format_hz(q.ref_hz, v, sizeof(v));
  if (std::isfinite(q.ref_hz) && q.ref_hz > 0.f) {
    strncat(v, " Hz", sizeof(v) - strlen(v) - 1u);
  }
  draw_row(0, lcd ? "pattern f0" : "f nom", v);

  if (q.blocks_valid) {
    snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(q.blocks));
  } else {
    snprintf(v, sizeof(v), "--");
  }
  draw_row(1, "blocks", v);

  /* No gate in these modes: the rate keeps refining, so count up. */
  ui_format_gate(q.elapsed_s, 0.f, false, v, sizeof(v));
  draw_row(2, "time", v);

  /* A clip hint (RIGHT for LCD, LEFT for fork) takes the note's place. */
  const std::array<const char *, 2> note =
      lcd ? std::array<const char *, 2>{"LCD: oscillator rate",
                                        "before inhibition"}
          : std::array<const char *, 2>{nullptr, nullptr};
  draw_hint_area(quartz_hints(q), note);
}

/** Prints {@code text} centred at {@code size}, top edge at {@code y}. */
void draw_centred(const char *text, uint8_t size, int16_t y) {
  g_oled->setTextSize(size);
  g_oled->setCursor(static_cast<int16_t>((kSize - text_w(text, size)) / 2), y);
  g_oled->print(text);
}

/** The floor used for silence by the web meter. */
constexpr float kMeterSilenceDb = -120.f;

/** Converts a linear amplitude to dBFS. */
float meter_dbfs(float amplitude) {
  if (!std::isfinite(amplitude) || amplitude <= 0.f) {
    return kMeterSilenceDb;
  }
  return std::max(kMeterSilenceDb, 20.f * std::log10(amplitude));
}

/** Display state for one bar and its peak marker, in dBFS. */
struct AudioMeter {
  float rms_db = kMeterSilenceDb;
  float peak_db = kMeterSilenceDb;
  uint32_t hold_ms = 0;
};

AudioMeter g_meter_in;
AudioMeter g_meter_out;
uint32_t g_meter_last_ms = 0;
bool g_meters_active = false;

/** Smooths the RMS bar in dBFS and holds new peaks before letting them fall. */
void update_audio_meter(AudioMeter &meter, const ui_audio_level_t &level,
                        uint32_t elapsed_ms, bool starting) {
  constexpr float kRmsAttackMs = 70.f;
  constexpr float kRmsReleaseMs = 300.f;
  constexpr uint32_t kPeakHoldMs = 350u;
  constexpr float kPeakFallDbPerMs = 0.036f;
  const float rms = meter_dbfs(level.rms);
  const float peak = meter_dbfs(level.peak);
  if (starting) {
    meter = {rms, peak, kPeakHoldMs};
    return;
  }

  const float tau = rms > meter.rms_db ? kRmsAttackMs : kRmsReleaseMs;
  const float elapsed = static_cast<float>(elapsed_ms);
  meter.rms_db += (rms - meter.rms_db) * (1.f - std::exp(-elapsed / tau));
  if (std::fabs(rms - meter.rms_db) < 0.1f) {
    meter.rms_db = rms;
  }

  const uint32_t held_ms = std::min(elapsed_ms, meter.hold_ms);
  meter.hold_ms -= held_ms;
  const float fall_db = kPeakFallDbPerMs * static_cast<float>(elapsed_ms - held_ms);
  if (peak >= meter.peak_db) {
    meter.peak_db = peak;
    meter.hold_ms = kPeakHoldMs;
  } else {
    meter.peak_db = std::max(peak, meter.peak_db - fall_db);
  }
}

/** Advances meter animation only while USB microphone capture is running. */
void update_audio_meters(const ui_snapshot_t &s, bool have, uint32_t now) {
  if (!have || !s.streaming || s.standalone) {
    g_meter_in = {};
    g_meter_out = {};
    g_meters_active = false;
    return;
  }
  const uint32_t elapsed_ms = now - g_meter_last_ms;
  update_audio_meter(g_meter_in, s.audio_in, elapsed_ms, !g_meters_active);
  update_audio_meter(g_meter_out, s.audio_out, elapsed_ms, !g_meters_active);
  g_meter_last_ms = now;
  g_meters_active = true;
}

/** Prints a whole dBFS reading, using a dash for silence. */
void format_meter_db(float db, char *out, size_t size) {
  if (db <= -119.f) {
    snprintf(out, size, "--");
  } else {
    snprintf(out, size, "%.0f", static_cast<double>(db));
  }
}

/** Draws RMS as a fill and peak as a taller marker on the same dBFS scale. */
void draw_audio_meter(const char *label, int16_t y, const AudioMeter &meter) {
  constexpr int16_t kX = 2;
  constexpr int16_t kW = kSize - 2 * kX;
  constexpr int16_t kH = 12;
  constexpr int16_t kInteriorW = kW - 2;
  const auto width = [](float db) {
    constexpr float kMinDb = -90.f;
    const float fraction = (std::clamp(db, kMinDb, 0.f) - kMinDb) / -kMinDb;
    return static_cast<int16_t>(std::lround(fraction * kInteriorW));
  };
  char rms[8], peak[8], values[18];
  format_meter_db(meter.rms_db, rms, sizeof(rms));
  format_meter_db(meter.peak_db, peak, sizeof(peak));
  snprintf(values, sizeof(values), "%s / %s", rms, peak);
  g_oled->setTextSize(1);
  g_oled->setCursor(kX, y);
  g_oled->print(label);
  g_oled->setCursor(kSize - kX - text_w(values, 1), y);
  g_oled->print(values);

  const int16_t bar_y = y + 10;
  g_oled->drawRect(kX, bar_y, kW, kH, SH110X_WHITE);
  const int16_t rms_w = width(meter.rms_db);
  const int16_t peak_w = width(meter.peak_db);
  if (rms_w > 0) {
    g_oled->fillRect(kX + 1, bar_y + 3, rms_w, kH - 6, SH110X_WHITE);
  }
  if (peak_w > 0) {
    g_oled->drawFastVLine(kX + peak_w, bar_y + 1, kH - 2, SH110X_WHITE);
  }
}

/** Draws the USB microphone title, levels and streamed pickup below either
 *  header. */
void draw_usb_audio(usb_source_t src) {
  draw_centred("USB AUDIO", 2, 23);
  draw_audio_meter("IN", 46, g_meter_in);
  draw_audio_meter("OUT", 75, g_meter_out);
  draw_centred("RMS / PEAK dBFS", 1, 103);
  draw_centred(src == USB_SOURCE_MOTOR ? "MOTOR coil -> host"
               : src == USB_SOURCE_LCD ? "LCD pickup -> host"
                                       : "timing on host",
               1, 117);
}

/** Quartz frame: header, then the layout of the active mode. */
void draw_quartz(const ui_snapshot_t &s) {
  draw_quartz_header(s);
  if (!s.standalone) {
    draw_usb_audio(s.usb_source);
  } else if (s.quartz.mode == DSP_QUARTZ_MODE_MOTOR) {
    draw_motor(s);
  } else {
    draw_tone(s);
  }
}

void render(const ui_snapshot_t &s, bool have) {
  const bool locked = is_locked(s, have);

  /* Dim while idle to slow OLED wear; the command is sent only on change. */
  const bool idle = !(have && s.streaming);
  const uint32_t req = g_contrast_req;
  const uint8_t contrast =
      idle ? kContrastIdle : static_cast<uint8_t>(req == 0u ? 1u : (req > 255u ? 255u : req));
  if (contrast != g_contrast_applied) {
    g_oled->setContrast(contrast);
    g_contrast_applied = contrast;
  }

  g_oled->clearDisplay();
  g_oled->setTextColor(SH110X_WHITE);
  if (have && s.quartz.mode != DSP_QUARTZ_MODE_MECHANICAL) {
    draw_quartz(s);
  } else {
    draw_header(s, have, locked);
    if (have && !s.standalone) {
      draw_usb_audio(s.usb_source);
    } else {
      draw_rate(s, locked);
      draw_amp_be(s, locked);
      draw_trend();
    }
  }

  flush_frame();
}

} // namespace

void display_ui_get_status(display_ui_status_t *out) {
  if (!out) {
    return;
  }
  for (int attempt = 0; attempt < 64; attempt++) {
    const uint32_t before = g_status_seq;
    if (before & 1u) {
      continue;
    }
    __dmb();
    memcpy(out, &g_status, sizeof(*out));
    __dmb();
    if (g_status_seq == before) {
      return;
    }
  }
}

void display_ui_set_contrast(uint8_t level) {
  g_contrast_req = level == 0u ? 1u : level;
}

void display_ui_set_period_ms(uint32_t ms) {
  g_period_req = ms < 100u ? 100u : (ms > 5000u ? 5000u : ms);
}

void display_ui_get_settings(uint8_t *contrast, uint32_t *period_ms) {
  if (contrast) {
    *contrast = static_cast<uint8_t>(g_contrast_req);
  }
  if (period_ms) {
    const uint32_t requested = g_period_req;
    *period_ms = requested != 0u ? requested : g_default_period_ms;
  }
}

void display_ui_setup(void) {
  update_status([](display_ui_status_t &st) {
    st.enabled = true;
    st.sda_gpio = DISPLAY_SDA_GPIO;
    st.scl_gpio = DISPLAY_SCL_GPIO;
    st.i2c_port = (DISPLAY_SDA_GPIO / 2) % 2;
    st.addr_config = DISPLAY_I2C_ADDR;
  });
  for (float &v : g_trend) {
    v = NAN;
  }
  bus().setSDA(DISPLAY_SDA_GPIO);
  bus().setSCL(DISPLAY_SCL_GPIO);
  bus().begin();
  bus().setClock(kI2cHz);
  g_last_probe_ms = millis() - kProbeMs; /* probe on the first loop */
}

void display_ui_loop(void) {
  const uint32_t now = millis();

  if (!g_ready) {
    if (now - g_last_probe_ms >= kProbeMs) {
      g_last_probe_ms = now;
      const uint8_t addr = find_display();
      bool ok = false;
      if (addr != 0u) {
        ok = init_display(addr);
      } else {
        scan_bus(now); /* show what *is* on the bus */
      }
      update_status([&](display_ui_status_t &st) {
        st.probes++;
        st.addr_active = ok ? addr : 0u;
        if (addr != 0u) {
          ok ? st.inits++ : st.init_failures++;
        }
        st.ready = ok;
      });
      if (ok) {
        g_addr = addr;
        g_ready = true;
        g_last_check_ms = now;
        scan_bus(now);
      }
    }
    if (!g_ready) {
      delay(100);
      return;
    }
  }

  /* Detect removal so a re-inserted module gets re-initialised. */
  if (now - g_last_check_ms >= kRecheckMs) {
    g_last_check_ms = now;
    if (!probe_addr(g_addr)) {
      g_ready = false;
      update_status([](display_ui_status_t &st) {
        st.ready = false;
        st.addr_active = 0u;
        st.lost++;
      });
      return;
    }
  }

  ui_snapshot_t s{};
  const bool have = ui_snapshot_read(&s);

  /* The trend samples at 1 Hz whether or not the frame rate slips. */
  if (now - g_last_trend_ms >= kTrendMs) {
    g_last_trend_ms = now;
    const bool ok = is_locked(s, have) && s.avg.rate_valid;
    trend_push(ok ? s.avg.rate_s_day : NAN);
  }

  update_audio_meters(s, have, now);
  render(s, have);

  const uint32_t default_period =
      have && s.streaming && !s.standalone ? kUsbFrameMs : kFrameMs;
  g_default_period_ms = default_period;
  const uint32_t requested = g_period_req;
  const uint32_t period = requested != 0u ? requested : default_period;
  const uint32_t spent = millis() - now;
  delay(spent < period ? period - spent : 1u);
}

#else /* !DISPLAY_SH1107 */

/* No display: core 1 is held in reset, so these only keep the CLI / HID
 * callers linking. Settings read back as 0 ("not running"). */
void display_ui_get_status(display_ui_status_t *out) {
  if (out) {
    *out = {};
  }
}
void display_ui_setup(void) {}
void display_ui_loop(void) {}
void display_ui_set_contrast(uint8_t) {}
void display_ui_set_period_ms(uint32_t) {}
void display_ui_get_settings(uint8_t *contrast, uint32_t *period_ms) {
  if (contrast) {
    *contrast = 0;
  }
  if (period_ms) {
    *period_ms = 0;
  }
}

#endif
