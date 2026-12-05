/**
 * @file test_pickup_mux.cpp
 * @brief Host test: which LEFT pickup each measurement mode selects.
 */

#include "pickup_mux.h"

#include <cassert>
#include <cstdio>

int main() {
  assert(pickup_mux_input_for_mode(DSP_QUARTZ_MODE_MECHANICAL) ==
         PICKUP_INPUT_MECHANICAL);
  assert(pickup_mux_input_for_mode(DSP_QUARTZ_MODE_MOTOR) ==
         PICKUP_INPUT_INDUCTIVE);
  assert(pickup_mux_input_for_mode(DSP_QUARTZ_MODE_FORK) ==
         PICKUP_INPUT_INDUCTIVE);
  /* LCD reads RIGHT; LEFT stays on the mechanical pickup. */
  assert(pickup_mux_input_for_mode(DSP_QUARTZ_MODE_LCD) ==
         PICKUP_INPUT_MECHANICAL);
  assert(pickup_mux_input_for_mode(DSP_QUARTZ_MODE_COUNT) ==
         PICKUP_INPUT_MECHANICAL);
  /* Select level == enum value: LOW = mechanical, HIGH = inductive. */
  static_assert(PICKUP_INPUT_MECHANICAL == 0, "mechanical drives LOW");
  static_assert(PICKUP_INPUT_INDUCTIVE == 1, "inductive drives HIGH");
  std::puts("pickup_mux: OK");
  return 0;
}
