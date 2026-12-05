# Handoff: resume the timing-engine plan

| | |
|---|---|
| **Written** | 2026-11-25 (status reconciled after the timing-engine implementation and board recheck) |
| **Plan** | [`docs/plans/TIMING_ENGINE_PLAN.md`](../plans/TIMING_ENGINE_PLAN.md): read it first. §3 has the items, §4 the task table, §6 the user's decisions, §8 the USB-mode request |
| **Hardware check** | [`TIMING_VALIDATION_HANDOFF.md`](TIMING_VALIDATION_HANDOFF.md): how to check readings on the board against the recorded clips |
| **Branch** | `BLE`. **Nothing is committed** and nothing may be: the user commits. `git add -N` on new files is fine |

This file tells you what is done and what is left, in the order to do it. It also covers how to check each step and what tripped up previous sessions.

---

## 1. Ground rules (from the user)

- **Never commit, and never offer to.** Leave the changes in the working tree.
- **Manager workflow.** The manager agent (Opus) splits the work, gives tasks to sub-agents and reviews every one before accepting it:
  - **Sonnet** for algorithms, firmware and non-trivial UI; **Haiku** for doc syncs, CI YAML and simple cards.
  - **Review for:** bugs, house style, full Javadoc-style `/** */` comments on every function and constant, modern C++17 on the firmware and strict TypeScript (no `any`) on the web.
  - **Kick back** with concrete findings until a task passes, then run the builds and tests yourself. Don't trust a sub-agent's "all tests pass".
- **Don't change sub-agents' work in parallel.** Two agents editing `beat_analysis.cpp` at once made one report false failures.
- **Code voice.** Match the surrounding files:
  - Short declarative comments that explain *why*.
  - `{@link}` / `{@code}` in doc comments.
  - Constants in `kCamelCase` with units in the name (`kSearchMs`).
  - No `std::` containers that allocate on the firmware.
- **Protocol.** Additions only, as new fields; `protocolVersion` stays 1. Every new `getBeat` field goes into `docs/HID_CONTROL_PLANE.md`, `docs/hid/timegrapher_hid.d.ts` and, where relevant, `docs/BLE_CONTROL_PLANE.md`.

## 2. Current state (2026-11-25)

### Accepted (built, tested and reviewed)

| Plan item | What exists | Where |
|---|---|---|
| Phase 0 | Generated scenarios with exact truth (20), harness flags `--metrics` / `--beats` / `--timing` / `--mode` / `--mode-at` / `--settle` / `--ppm-at`, comparison table, OTG reference, firmware baseline | `scripts/synth_clips/{gen_ticks,compare,reference_otg}.py`, `assets/synth_clips/generated/`, `tests/dsp_host/`, `tests/dsp_host/baseline_firmware.json` |
| 1: drop timing | Stage B: 1.5 kHz HP envelope, per-side templates and NCC drop timing; direct-seed anchor for pulses > 5 ms after unlock. Hybrid drop is the default. Current ST3600 board recheck is below. | `src/mechanical/tick_shape.cpp`, `include/mechanical/tick_shape.h`, `src/mechanical/beat_analysis.cpp` |
| 5: span fit | Sufficient-statistics span fit with uncertainty, P5/P95 and beats used; host tests cover truth, drift and cuts | `src/mechanical/beat_fit.cpp`, `src/mechanical/beat_analysis.cpp` |
| 6: knock gate and detection front end | Knock rejection, `detectSource`, optional `detectFilter`; web selectors and capability-gated graph/simulator support are implemented. The filter remains disabled by default. | Firmware DSP files; `../timegrapher-web/src/utils/dspMeta.ts`, `../timegrapher-web/src/sim/dspState.ts` |
| 7: support figures | `beatsExpected`, `windowsUsed` and related support values are exposed and shown in the web panel | Firmware beat-analysis files; `../timegrapher-web/src/components/timegrapher/MechanicalPanel.vue` |
| 4: cuts and no watch | Cut detector, `state: "noWatch"`, provisional readings from 5 s, `settled` at 10 s, `settleS` | `beat_analysis.cpp` |
| Hybrid handover (§6) | Drop mode starts on unlock times and hands over on the fly by shifting the fit's points onto the drop time base; this is not a cut | `beat_fit_shift_points` in `src/mechanical/beat_fit.cpp` |
| 2 + 3 | Per-side 2 s shape windows, half-height landmarks, per-side amplitude, signed unlock-corrected BE with a drop-based fallback | `tick_shape.cpp` windows, `beat_analysis.cpp` |
| 8 | BE angle; rate formula changed to `(nominal/P − 1)·86400` | `beat_analysis.cpp` |
| RAM decision | Matched filter retired (`getMatched` is gone); BLD-02 raised to 60 % (314,572 B on the W builds); the JSON `beats` stream stays | `dsp_graph.cpp`, `dsp_blocks.cpp`, `dsp_types.h` |
| U1 (OLED) | USB mic mode: "USB AUDIO" fills the main section and the status bar is unchanged. `DISPLAY_ROTATION` 3 (90° CCW) is **user-confirmed** correct ([`docs/acceptance_results.md`](../acceptance_results.md), "OLED orientation, 2026-11-24"); the renderer uses 0 | `src/display_ui.cpp` (`draw_usb_audio`), `include/board_config.h`, `docs/DISPLAY.md`, `docs/images/oled/` |
| U2 (USB mic analysis off, Step 1 **done**) | In USB mic mode only tick detection and the beat-rate lock run; stage B, windows, fit and the quartz engine are off (`getBeat` / `getQuartz` report `analysis: "off"`). **Verified over HID** on board (`nh35_21600`: locked 21,600 bph, `analysis: "off"`, rate/BE/amplitude invalid, worst DSP 519 µs vs 1,649 µs standalone; [`docs/acceptance_results.md`](../acceptance_results.md), "Timing engine U2 and drop-mode CPU, 2026-11-24"). The OLED `USB AUDIO` visual was not checked in that run | `src/dsp_graph.cpp` (`dsp_graph_set_analysis`), `src/device_mode.cpp`, `src/mechanical/beat_analysis.cpp`, `src/quartz/quartz_engine.cpp` |
| Radio core | Core 1 is the BLE core for all W builds; `pico2w_synthetic_core1` was removed | `platformio.ini` |
| Web W7a/W7b | State, settled/provisional readings, signed BE/source, uncertainty/spread, amplitude sides, support chips, USB Audio explanation and matched-filter UI removal | `../timegrapher-web` (`MechanicalPanel.vue`, `MetricTile.vue`, settings and simulator files) |

### Board state

The current image is the `pico2w_synthetic` build containing `st3600_21600`. The 2026-11-25 validation ran in drop mode with PPS active: all five samples were locked, settled and valid; median rate +11.905 s/d against +12.05 designed, beat error 0.306 ms, amplitude 336.062°, jitter 43.677 µs, DSP max 4,286 µs and loop max 4,421 µs. There were no underruns or short writes. The validator restored USB microphone mode and stopped the run latch. Raw data: `/tmp/tg-st3600-current-board-confirm.jsonl`. See [`docs/acceptance_results.md`](../acceptance_results.md).

## 3. What to do, in order

Firmware items 1–8 and web W7a/W7b are implemented. Firmware host tests pass 70/70; the web checkout passes 602/602 tests, typecheck, lint and production build. The seven-environment PlatformIO matrix was independently reported successful; the current ST3600 clip build also succeeds (243,540 B RAM, 1,032,600 B flash). No commit has been made.

### Remaining hardware work

- Validate BLE control from an iPad/Bluefy and complete the planned BLE soak. This requires the user's iPad/browser.
- Triage HW-02 against a longer physical run and retain the raw trace.
- Complete PCM1808 hardware gates (ADC quality/clock and USB capture) on the PCM1808 board.
- Visually check the OLED USB AUDIO screen.

### Remaining software / measurement follow-up

- Run the larger recorded-clip matrix in both timing modes when bench time permits; only ST3600 has been re-measured on the current image so far.
- Re-measure the hybrid default on the board without overriding `timingLandmark`; the current board capture explicitly selected drop mode.
- Synthetic impairment UI from BLE plan §13.7 and knock energy behavior when detectFilter is enabled remain follow-up items.

## 4. How to measure

- **Host:** `tests/run_all.sh` runs every row (70 rows as of 2026-11-25; check the **exit code**, not just the tail). For readings against truth and ChronoPulse:
  - `python3 scripts/synth_clips/compare.py` gives the before/after table every firmware task must include in its report;
  - `tests/dsp_host` builds `dsp_wav`, for example `dsp_wav assets/synth_clips/nh35_21600.wav --metrics` (hybrid drop is now the default; pass `--timing unlock` for unlock A/B).
- **CI firmware builds and static checks:** build every CI env and record RAM against BLD-02:
  ```sh
  for e in pico2_pcm1808 kiwi_pcm1808 pico2 pico2_synthetic pico2_pcm1808_cli pico2w_pcm1808 pico2w_synthetic; do
    pio run -e $e >/dev/null 2>&1 && echo "ok $e" || echo "FAIL $e"
  done
  ```
  Run `git clang-format --diff` over `src include tests` and `cppcheck --enable=warning,performance,portability --inline-suppr --std=c++17 -I include` (with the same `-i` exclusions as `.github/workflows/ci.yml`).
- **Board build:** `PLATFORMIO_BUILD_FLAGS=-DTG_SYNTH_CLIP=<id> pio run -e pico2w_synthetic -t upload` loops a recorded clip. `hello.source` then reads `SYNTHETIC:<id>`.
- **Board control:** `scripts/bench/tgclient.py` (HID: VID 0xCAFE, PID 0x4003):
  - send `claim` with `takeover`, then `getBeat` / `getTiming`;
  - `patchState` needs the wrapper: `patch={"blocks":{"beatRate":{"params":{...}}}}`;
  - **check `ok` on every reply.**
- **CPU on the board:** `getTiming.dspBlockUsMax` and `loopUsMax`. Call `resetTiming` after changing settings, then let it run at least 40 s.

## 5. Pitfalls the previous session hit

- **Sandboxed HID open fails.** `hidapi.open_path()` fails inside the default sandbox even when macOS enumerates the board and nothing else holds it; run `tgclient.py` and `validate_clips_hw.py` with host hardware access. Also close stale PlatformIO serial monitor sessions if port ownership wedges.
- **`patchState` without the `patch` wrapper** returns `badRequest`. An unchecked reply meant a whole run measured the wrong settings.
- **Reflashing resets settings** (lift angle, averaging time, `timingLandmark` back to `1`). Set them again after every upload.
- **USB mic mode now turns the engine off.** Measure timing in standalone (`setDevice mode=standalone`, then `start`).
- **Rate truth** for a clip is its designed loop rate in `clips.json`, not ChronoPulse. ChronoPulse's rate drifts with the original recordings. The switch clip has no designed rate.
- **No board found on upload.** If `ls /dev/cu.usbmodem*` finds nothing, PlatformIO falls back to a Bluetooth serial port and hangs. Check first.
- **Arm vs host types:** `std::max(int, int32_t)` builds on the host and fails on Arm. Build a firmware env, not just the host tests.
- **zsh traps:** `noclobber` and an interactive `cp` alias block overwrites. Use `>|` and `/bin/cp -f`.
- **Messages to running sub-agents can be missed.** If a follow-up matters, make it a new task.

## 6. Key files

| Area | Files |
|---|---|
| Stage A detection | `src/mechanical/tick_detect.cpp` |
| Stage B, templates, windows | `src/mechanical/tick_shape.cpp`, `include/mechanical/tick_shape.h` |
| Fit, handover | `src/mechanical/beat_fit.cpp`, `include/mechanical/beat_fit.h` |
| Readings, cuts, lock, params, analysis switch | `src/mechanical/beat_analysis.cpp`, `include/mechanical/beat_analysis.h` |
| Graph glue, block timing | `src/dsp_graph.cpp` (`analyze()`, `dsp_graph_set_analysis`) |
| Mode switching | `src/device_mode.cpp` |
| Protocol fields | `src/control/control_handler.cpp` (`getBeat`), `docs/HID_CONTROL_PLANE.md`, `docs/hid/timegrapher_hid.d.ts` |
| Host harness, tests | `tests/dsp_host/`, `tests/run_all.sh`, `tests/test_beat_math.cpp` |
| Clips, truth | `assets/synth_clips/` (`clips.json`, README, `generated/`) |
| Web | `../timegrapher-web/src/components/timegrapher/`, `src/sim/VirtualDevice.ts` |
