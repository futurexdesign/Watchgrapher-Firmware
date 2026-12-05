/**
 * @file pickup_mux.h
 * @brief Analog MUX that feeds the ADC LEFT channel from either the mechanical
 *        pickup or the inductive (coil) pickup.
 *
 * The MUX is one section of a CD74HC4053E; it switches in well under one
 * 48 kHz sample, so the firmware adds no settling delay. The select line is
 * {@code PICKUP_MUX_GPIO} (GP22 on Pico 2 / Pico 2 W,
 * platformio.ini [board_pico2]): LOW routes the mechanical pickup to LEFT,
 * HIGH routes the inductive coil. The MUX follows the measurement mode
 * ({@link pickup_mux_input_for_mode}); there is no separate control-plane
 * setting. RIGHT (capacitive electrode, LCD mode) is not switched.
 *
 * Builds without the MUX ({@code PICKUP_MUX_GPIO} &lt; 0, e.g. Kiwi) compile
 * the same calls as no-ops; the reported input still follows the mode.
 */

#pragma once

#include "dsp_quartz_types.h"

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

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Drives the select line LOW (mechanical) and makes it an output. Call early
 * in {@code setup()}, before audio capture starts.
 */
void pickup_mux_init(void);

/**
 * Routes LEFT to the input {@code mode} needs. Cheap and idempotent (one SIO
 * write); safe from either core.
 *
 * @param mode Measurement mode.
 */
void pickup_mux_select_for_mode(dsp_quartz_mode_t mode);

/** @return The input currently selected. */
pickup_input_t pickup_mux_input(void);

/** @return Stable name of {@code in}: {@code "mechanical"} or {@code "inductive"}. */
const char *pickup_mux_input_name(pickup_input_t in);

#ifdef __cplusplus
}
#endif
