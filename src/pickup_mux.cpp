/**
 * @file pickup_mux.cpp
 * @brief LEFT-channel pickup MUX select line (see pickup_mux.h).
 */

#include "pickup_mux.h"

#include <Arduino.h>

#include "board_config.h"

namespace {

volatile pickup_input_t g_input = PICKUP_INPUT_MECHANICAL;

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

void pickup_mux_select_for_mode(dsp_quartz_mode_t mode) {
  drive(pickup_mux_input_for_mode(mode));
}

pickup_input_t pickup_mux_input(void) { return g_input; }

const char *pickup_mux_input_name(pickup_input_t in) {
  return in == PICKUP_INPUT_INDUCTIVE ? "inductive" : "mechanical";
}
