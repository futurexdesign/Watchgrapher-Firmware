/**
 * @file pickup_mux.h
 * @brief Analog MUX that feeds the ADC LEFT channel from either the mechanical
 *        pickup or the inductive (coil) pickup.
 *
 * The MUX is one section of a CD74HC4053E; it switches in well under one
 * 48 kHz sample, so the firmware adds no settling delay. The select line is
 * {@code PICKUP_MUX_GPIO} (GP22 on Pico 2 / Pico 2 W,
 * platformio.ini [board_pico2]): LOW routes the mechanical pickup to LEFT,
 * HIGH routes the inductive coil. RIGHT (capacitive electrode, LCD mode) is
 * not switched.
 *
 * Routing ({@link pickup_route_input}):
 * - STANDALONE: the MUX follows the measurement mode
 *   ({@link pickup_mux_input_for_mode}); the DSP graph reads LEFT.
 * - USB_MIC: the timing engines are off, so the USB audio source
 *   ({@code setUsbSource}, {@link usb_source_t}) picks what is streamed:
 *   mechanical (LEFT, MUX LOW), motor (LEFT, MUX HIGH: the inductive coil)
 *   or LCD (RIGHT, the capacitive pickup). The source is fed to the DSP graph,
 *   so it passes through the same USB processing chain as the mechanical
 *   pickup. It is kept in RAM only; boot selects mechanical.
 *
 * Builds without the MUX ({@code PICKUP_MUX_GPIO} &lt; 0, e.g. Kiwi) compile
 * the same calls as no-ops; the reported input still follows the mode.
 */

#pragma once

#include "dsp_quartz_types.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <strings.h>

/** What the MUX routes to the ADC LEFT channel. */
typedef enum {
  /** Mechanical (beat) pickup. Select LOW; the boot state. */
  PICKUP_INPUT_MECHANICAL = 0,
  /** Inductive coil: stepper-motor pulses and tuning-fork tone. Select HIGH. */
  PICKUP_INPUT_INDUCTIVE = 1,
} pickup_input_t;

/**
 * The LEFT input a mode needs. Motor and fork read the coil; mechanical reads
 * the mechanical pickup; LCD reads RIGHT only, so LEFT stays on the
 * mechanical pickup (the boot state, and what USB microphone mode streams).
 *
 * @param mode Measurement mode (out-of-range values map to mechanical).
 * @return The input to select.
 */
static inline pickup_input_t pickup_mux_input_for_mode(dsp_quartz_mode_t mode) {
  return (mode == DSP_QUARTZ_MODE_MOTOR || mode == DSP_QUARTZ_MODE_FORK)
             ? PICKUP_INPUT_INDUCTIVE
             : PICKUP_INPUT_MECHANICAL;
}

/** What the USB audio stream carries in USB microphone mode. Values are
 *  bit positions of {@link pickup_usb_sources}; do not renumber. */
typedef enum {
  /** Mechanical (beat) pickup on LEFT; the boot state. */
  USB_SOURCE_MECHANICAL = 0,
  /** Quartz motor: the inductive coil on LEFT (MUX HIGH). */
  USB_SOURCE_MOTOR = 1,
  /** Quartz LCD: the capacitive pickup on RIGHT. */
  USB_SOURCE_LCD = 2,
  USB_SOURCE_COUNT
} usb_source_t;

/**
 * The LEFT input to select.
 *
 * @param usb_mic Device is in USB microphone mode.
 * @param mode Measurement mode (used in standalone mode).
 * @param src USB audio source (used in USB microphone mode).
 * @return The input to select.
 */
static inline pickup_input_t
pickup_route_input(bool usb_mic, dsp_quartz_mode_t mode, usb_source_t src) {
  if (usb_mic) {
    return src == USB_SOURCE_MOTOR ? PICKUP_INPUT_INDUCTIVE
                                   : PICKUP_INPUT_MECHANICAL;
  }
  return pickup_mux_input_for_mode(mode);
}

/**
 * @param usb_mic Device is in USB microphone mode.
 * @param src USB audio source.
 * @return {@code true} when the DSP graph (and so the USB stream) reads RIGHT.
 */
static inline bool pickup_route_right(bool usb_mic, usb_source_t src) {
  return usb_mic && src == USB_SOURCE_LCD;
}

/** @return Stable name: {@code "mechanical"}, {@code "motor"} or
 *          {@code "lcd"} ({@code "mechanical"} for out-of-range values). */
static inline const char *pickup_usb_source_name(usb_source_t src) {
  return src == USB_SOURCE_MOTOR ? "motor"
         : src == USB_SOURCE_LCD ? "lcd"
                                 : "mechanical";
}

/**
 * Parses a source name, case-insensitively ({@code "mechanical"} /
 * {@code "mech"}, {@code "motor"}, {@code "lcd"}).
 *
 * @return {@code true} and sets {@code *out} on a match.
 */
static inline bool pickup_usb_source_from_name(const char *name,
                                               usb_source_t *out) {
  if (name == NULL || out == NULL) {
    return false;
  }
  if (strcasecmp(name, "mechanical") == 0 || strcasecmp(name, "mech") == 0) {
    *out = USB_SOURCE_MECHANICAL;
  } else if (strcasecmp(name, "motor") == 0) {
    *out = USB_SOURCE_MOTOR;
  } else if (strcasecmp(name, "lcd") == 0) {
    *out = USB_SOURCE_LCD;
  } else {
    return false;
  }
  return true;
}

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Drives the select line LOW (mechanical) and makes it an output. Call early
 * in {@code setup()}, before audio capture starts.
 */
void pickup_mux_init(void);

/**
 * Records the measurement mode and re-routes ({@link pickup_mux_reroute}).
 * Cheap and idempotent (one SIO write); safe from either core.
 *
 * @param mode Measurement mode.
 */
void pickup_mux_select_for_mode(dsp_quartz_mode_t mode);

/**
 * Applies {@link pickup_route_input} / {@link pickup_route_right} for the
 * current device mode, measurement mode and USB audio source. Call after the
 * device mode changes.
 */
void pickup_mux_reroute(void);

/** @return Bit mask ({@code 1u << usb_source_t}) of the sources this board
 *          can stream: mechanical always, motor with the MUX, LCD with the
 *          PCM1808 (the only stereo source). */
uint32_t pickup_usb_sources(void);

/**
 * Selects what the USB audio stream carries in USB microphone mode and
 * re-routes. Allowed while streaming (no flash write).
 *
 * @param src Source.
 * @return {@code false} if {@code src} is out of range or not on this board.
 */
bool pickup_usb_source_set(usb_source_t src);

/** @return The selected USB audio source. */
usb_source_t pickup_usb_source(void);

/** @return {@code true} while the DSP graph should read RIGHT (cheap; read
 *          once per capture block). */
bool pickup_reads_right(void);

/** @return The input currently selected. */
pickup_input_t pickup_mux_input(void);

/** @return Stable name of {@code in}: {@code "mechanical"} or {@code "inductive"}. */
const char *pickup_mux_input_name(pickup_input_t in);

#ifdef __cplusplus
}
#endif
