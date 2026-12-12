/**
 * @file test_pickup_mux.cpp
 * @brief Host test: which LEFT pickup each measurement mode selects, and the
 *        USB audio source routing.
 */

#include "pickup_mux.h"

#include <cassert>
#include <cstdio>
#include <cstring>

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
  /* USB microphone mode: the USB audio source picks the input, whatever the
   * measurement mode. */
  for (int m = 0; m < DSP_QUARTZ_MODE_COUNT; m++) {
    const auto mode = static_cast<dsp_quartz_mode_t>(m);
    assert(pickup_route_input(true, mode, USB_SOURCE_MECHANICAL) ==
           PICKUP_INPUT_MECHANICAL);
    assert(pickup_route_input(true, mode, USB_SOURCE_MOTOR) ==
           PICKUP_INPUT_INDUCTIVE);
    assert(pickup_route_input(true, mode, USB_SOURCE_LCD) ==
           PICKUP_INPUT_MECHANICAL);
    /* Standalone: the measurement mode decides; the source is ignored. */
    for (int u = 0; u < USB_SOURCE_COUNT; u++) {
      const auto src = static_cast<usb_source_t>(u);
      assert(pickup_route_input(false, mode, src) ==
             pickup_mux_input_for_mode(mode));
      assert(!pickup_route_right(false, src));
    }
  }
  assert(pickup_route_right(true, USB_SOURCE_LCD));
  assert(!pickup_route_right(true, USB_SOURCE_MOTOR));
  assert(!pickup_route_right(true, USB_SOURCE_MECHANICAL));

  /* Names round-trip; parsing is case-insensitive. */
  for (int u = 0; u < USB_SOURCE_COUNT; u++) {
    usb_source_t got = USB_SOURCE_COUNT;
    const auto src = static_cast<usb_source_t>(u);
    assert(pickup_usb_source_from_name(pickup_usb_source_name(src), &got));
    assert(got == src);
  }
  usb_source_t got = USB_SOURCE_COUNT;
  assert(pickup_usb_source_from_name("LCD", &got) && got == USB_SOURCE_LCD);
  assert(pickup_usb_source_from_name("mech", &got) &&
         got == USB_SOURCE_MECHANICAL);
  assert(!pickup_usb_source_from_name("fork", &got));
  assert(!pickup_usb_source_from_name(nullptr, &got));
  assert(std::strcmp(pickup_usb_source_name(USB_SOURCE_COUNT), "mechanical") ==
         0);
  std::puts("pickup_mux: OK");
  return 0;
}
