# Plan: trim the codec clock so the USB stream runs at true 48 kHz (option)

| | |
|---|---|
| **Status** | Draft for review, 2026-12-07 |
| **Scope** | PCM1808 builds only. `src/pcm1808_clock.cpp` (GPOUT0 divider), `src/timebase.cpp` (the ppm that drives it), `src/device_mode.cpp` (the persisted option), `src/control/control_handler.cpp` + `src/hid_json.cpp` (op and status keys), CLI, the web app's settings and USB source row, docs |
| **Out of scope** | Resampling in firmware (still ruled out, `acceptance_results.md`); the ADC and synthetic sources; the standalone timing path (it keeps correcting in software, §3.4) |
| **Workflow** | Manager reviews and verifies, sub-agents implement; nobody commits |

---

## 1. Problem

In USB microphone mode the host software counts samples and assumes exactly 48 000 per second. The codec's sample clock is derived from the board crystal, so the crystal error passes straight into every host reading: **0.0864 s/d per ppm**. The device already knows that error (`timebase_ppm()`: stored calibration, or live GPS PPS), but in USB mode it only reports it; nothing corrects the stream.

## 2. Idea

The PCM1808 master clock (SCKI, 12.288 MHz) is GPOUT0 = PLL_SYS / D, with D a 16.16 fixed-point divider (`pcm1808_clock.cpp:48`, int 12, frac 0x3500). The codec's frame rate is SCKI / 256, so scaling D scales the sample rate with no change to the samples themselves.

The numbers work out neatly. The raw divider register value is

```
D0 = 12·65536 + 0x3500 = 800 000        (150 MHz / (800000/65536) = 12.288 MHz exactly)
```

so **one LSB of D is exactly 1/800 000 = 1.25 ppm** of sample rate. For a crystal fast by p ppm (the `timebase_ppm()` sign convention):

```
D        = round(800 000 · (1 + p·1e-6))    = 800 000 + round(0.8·p)
applied  = (D − 800 000) / 0.8               ppm
residual = p − applied                       |residual| ≤ 0.625 ppm  (≤ 0.054 s/d)
```

Examples: p = +4.0 → D = 800 003, applied 3.75, residual +0.25 ppm (0.022 s/d). p = −7.3 → D = 799 994, applied −7.5, residual +0.2 ppm.

Both calibration sources measure the crystal, not the codec: `getTime`/NTP and the Python script time the µs timer, and the PPS counter counts `clk_sys` (`timebase.cpp:332`). So trimming SCKI does **not** feed back into the measurement; `timebase_ppm()` keeps meaning "crystal error" and the trim is derived from it.

## 3. Design

### 3.1 The option

A persisted boolean **`usbClockTrim`**, default **off**. When on, and the device is in `usbMic` mode with a calibration in effect (`timebase_source() != none`), D is set from `timebase_ppm()`. In every other case D = 800 000 (today's behaviour, bit for bit).

Stored in the DEVICE flash record next to `mode` and `logDeltaPpm`. Like `setDevice`, changing it is refused with `busy` while the USB stream is open: the user sets it once, it is not a per-session control. (Alternative considered: RAM-apply at once and defer the flash write, as the timebase log does. More code for little gain; revisit if it proves annoying.)

**Record migration.** `device_mode.cpp` rejects any record whose `version` differs, which would reset the mode to `usbMic` on upgrade. Bump `kVersion` to 2 and accept version 1 (`size` = the old struct) as "option off"; never reject a v1 record.

### 3.2 Applying it

New in `pcm1808_clock`:

```c
/* Sets the GPOUT0 divider from a crystal error. Returns the ppm applied. */
float pcm1808_clock_trim(float ppm);   /* ppm = 0 → D0 */
uint32_t pcm1808_clock_divider(void);  /* raw 16.16, for status / tests */
```

- The D computation goes in a header-only, SDK-free helper (`include/pcm1808_trim.h`: `pcm1808_trim_divider(p)`, `pcm1808_trim_applied_ppm(D)`) so it is host-testable, as `pcm1808_rate.h` is.
- The register is written directly (`clocks_hw->clk[clk_gpout0].div = D`), not through `clock_gpio_init_int_frac16`, which reconfigures the pin and source. Whether a live DIV write is glitch-free on GPOUT is **to be verified on the bench** (§5, B2) before live retrims are allowed.
- Range guard: clamp |p| to `TIMEBASE_PPM_MAX`; refuse anything that would leave the 0.5 % window `pcm1808_classify_rate` matches against (cannot happen within the ppm limit, but assert it).

### 3.3 When D changes

| Event | Action |
|---|---|
| Boot, capture start, mode change | Compute D from the current state and write it |
| Calibration set / cleared / loaded (`timebase_set`, `timebase_clear`) | Recompute |
| PPS lock gained or lost | Recompute |
| PPS discipline drift (~0.01 ppm steps) | Recompute **with hysteresis**: move D only when \|residual\| exceeds 0.75 LSB (0.94 ppm), so it never toggles between two neighbouring values |
| Option turned off, or mode leaves `usbMic` | Back to D0 |

Each step of D is a frequency step of 1.25 ppm (0.108 s/d) as the host sees it. Host programs average over their window, so this is a small one-off rate step, but it is why the hysteresis matters. If B2 shows a live write glitches, fall back to recomputing **only when the stream is closed** (SET_INTERFACE alt 0 → alt 1), and report `pending` until then.

A small `clock_trim_poll()` called from `timebase_poll()` owns this, so the policy lives in one place.

### 3.4 Standalone mode is unaffected

The trim is only ever non-zero in `usbMic` mode, where the timing engines are off. On a switch to standalone, D returns to D0 before the engines start (the mode change already restarts capture), so `fs_true = fs·(1 + timebase_ppm)` in `beat_analysis.cpp` and `apply_timebase_ppm` in the quartz engine stay correct with no change.

Guard it anyway: an assert/diagnostic that the engines never run with D ≠ D0. If trim is ever wanted in standalone too, the engines must switch to the residual (`timebase_ppm() − applied`) and treat a D change as a `DSP_CUT_CLOCK`; that is a separate change.

`docs/TIMEBASE_CALIBRATION.md` currently says "one ppm figure corrects every capture path". Amend: with the trim on, the USB stream carries the correction in its clock and only the residual remains.

### 3.5 Protocol, CLI, UI

- **`DeviceStatus`** (additive keys, older firmware omits them): `usbClockTrim` (bool, the setting), `clockTrim` object `{ "active": bool, "appliedPpm": n, "residualPpm": n, "divider": n }`.
- **Op**: `setDevice` gains an optional `usbClockTrim` field (persisted, so it belongs with the other persisted device settings); `busy` while streaming; skipped when unchanged, like `logDeltaPpm`.
- **CLI**: `device trim [on|off]`; `device` status line adds `trim=off|on(+3.75ppm, residual +0.25)`.
- **OLED** (USB audio screen): when active, `48k trimmed +3.75ppm`.
- **Web**: a switch under the USB audio source in Device settings, "Correct the stream's clock (uses the timebase calibration)", disabled with an explanation when there is no calibration or while streaming. The USB source row shows the residual in s/d so the user can type it into the host program if they want the last 0.05 s/d.
- `docs/hid/timegrapher_hid.d.ts` → copied into the web repo, as before.

## 4. Implementation steps

1. `include/pcm1808_trim.h` + `tests/test_pcm1808_trim.cpp`: D for p = 0, ±1.25 multiples, rounding at half-LSB, residual bound over p ∈ [−TIMEBASE_PPM_MAX, +max], hysteresis decision function.
2. `pcm1808_clock_trim()` / `pcm1808_clock_divider()`; direct DIV write.
3. Device record v2 with v1 migration; `device_usb_clock_trim_get/set`; tests for load v1, load v2, CRC, busy.
4. `clock_trim_poll()` and the event hooks (§3.3); mode-change and capture-start paths force D0 outside `usbMic`.
5. Status, op, CLI, OLED; `test_hid_json` / `test_device_cli_format` updates.
6. Docs: HID_CONTROL_PLANE (keys, op field), TIMEBASE_CALIBRATION (§3.4 note), PCM1808_WIRING_AND_CLOCKS (divider now variable), DISPLAY.
7. Web: store getters, switch, residual display, VirtualDevice support, tests.
8. Bench (§5), then flip live retrim on or leave it stream-boundary-only.

Steps 1–3 are independent; 4 needs 1–3; 5–7 need 4.

## 5. Verification

**Host tests:** the divider maths, hysteresis, record migration, JSON/CLI formats, web store and component tests. `pio test`, cppcheck, clang-format, web typecheck/lint/vitest.

**Bench (needs the stand, a frequency counter or the PPS module):**

| # | Check | Pass |
|---|---|---|
| B1 | MCLK frequency with trim off, then on at a known calibration | Off: 12.288 MHz ± crystal error. On: within 0.625 ppm of true |
| B2 | Write DIV live while scoping MCLK and streaming; watch I²S frame counters, DMA error counters, USB 47/49 drift counters, and listen to the stream for clicks | No missing/extra frames, no counter jumps, no click. **Gates live retrim** |
| B3 | Noise floor of the stream with D0 vs an arbitrary D (e.g. 800 003), pickup shorted and with a watch | No new spurs above the existing floor. Risk: with D0 the fractional pattern repeats every 256 MCLK cycles = exactly fs, so its jitter aliases to DC; an arbitrary D repeats up to every 65 536 cycles, putting spurs near 187.5 Hz and its multiples in band |
| B4 | A quartz reference (or the GPS-disciplined synthetic clip) recorded by host software, trim off vs on | Rate difference equals 0.0864 × applied ppm, to within the host's resolution |
| B5 | 30 min stream with trim on and PPS discipline running | No buffer under/overruns; D changes no more than the hysteresis allows |
| B6 | Upgrade from current firmware, then downgrade | Mode and logDeltaPpm kept on upgrade; older firmware reads a v2 record as foreign and falls back to defaults (document this) |

If B3 shows audible spurs, the option stays but the UI says so; the fallback is option 3 (show the ppm for the host program to apply), which needs no firmware clock change.

## 6. Risks

- **Jitter spurs** (B3): the main unknown; the reason this is an option, default off.
- **Divider write glitch** (B2): mitigated by stream-boundary-only retrims.
- **Downgrade loses settings** (B6): one-time, documented.
- **Rate steps seen by the host** when PPS moves D: bounded by hysteresis to rare 1.25 ppm steps.
- **Residual ±0.625 ppm** (±0.054 s/d) remains; finer would need resampling, which stays ruled out.
