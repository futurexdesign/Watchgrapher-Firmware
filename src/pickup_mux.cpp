/**
 * @file pickup_mux.cpp
 * @brief LEFT-channel pickup MUX select line and the USB audio source
 *        routing (see pickup_mux.h).
 */

#include "pickup_mux.h"

#include <Arduino.h>

#include "app_config.h"
#include "board_config.h"
#include "device_mode.h"

namespace {

volatile pickup_input_t g_input = PICKUP_INPUT_MECHANICAL;
volatile dsp_quartz_mode_t g_quartz_mode = DSP_QUARTZ_MODE_MECHANICAL;
volatile usb_source_t g_usb_source = USB_SOURCE_MECHANICAL;
volatile bool g_right = false;

void drive(pickup_input_t in) {
#if PICKUP_MUX_GPIO >= 0
  digitalWrite(PICKUP_MUX_GPIO, in == PICKUP_INPUT_INDUCTIVE ? HIGH : LOW);
#endif
  g_input = in;
}

} // namespace

void pickup_mux_init(void) {
#if PICKUP_MUX_GPIO >= 0
  /* Latch LOW before enabling the output so the pin never glitches HIGH. */
  digitalWrite(PICKUP_MUX_GPIO, LOW);
  pinMode(PICKUP_MUX_GPIO, OUTPUT);
#endif
  drive(PICKUP_INPUT_MECHANICAL);
}

void pickup_mux_reroute(void) {
  const bool usb_mic = device_mode_get() == DEVICE_MODE_USB_MIC;
  const usb_source_t src = g_usb_source;
  drive(pickup_route_input(usb_mic, g_quartz_mode, src));
  g_right = pickup_route_right(usb_mic, src);
}

void pickup_mux_select_for_mode(dsp_quartz_mode_t mode) {
  g_quartz_mode = mode;
  pickup_mux_reroute();
}

uint32_t pickup_usb_sources(void) {
  uint32_t mask = 1u << USB_SOURCE_MECHANICAL;
#if PICKUP_MUX_GPIO >= 0
  mask |= 1u << USB_SOURCE_MOTOR;
#endif
#if AUDIO_SOURCE == PCM1808
  mask |= 1u << USB_SOURCE_LCD;
#endif
  return mask;
}

bool pickup_usb_source_set(usb_source_t src) {
  if (static_cast<unsigned>(src) >= USB_SOURCE_COUNT ||
      (pickup_usb_sources() & (1u << src)) == 0u) {
    return false;
  }
  g_usb_source = src;
  pickup_mux_reroute();
  return true;
}

usb_source_t pickup_usb_source(void) { return g_usb_source; }

bool pickup_reads_right(void) { return g_right; }

pickup_input_t pickup_mux_input(void) { return g_input; }

const char *pickup_mux_input_name(pickup_input_t in) {
  return in == PICKUP_INPUT_INDUCTIVE ? "inductive" : "mechanical";
}
