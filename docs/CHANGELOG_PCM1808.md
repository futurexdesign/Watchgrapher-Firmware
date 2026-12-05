# CHANGELOG — PCM1808 backend

This file started as the PCM1808 backend log and now records later firmware rounds as well. Entries are newest first; the current behavior is in [AS_BUILT_ARCHITECTURE.md](AS_BUILT_ARCHITECTURE.md).

## I2S capture fix, 24 kHz quartz timing, LEFT pickup MUX (2026-12-03)

- **PIO frame drop fixed.** The I2S program captured 32 data bits after the one-bit delay, 33 BCK in a 32-BCK slot. The right slot started one bit late (value ×2, MSB lost) and the program missed the next LRCK edge, dropping every other frame: a 48 kHz codec (MD1=MD0=H) measured 24 kHz and was treated as 512 fs. Now 31 data bits plus one zero pad per slot. Verified on the Pico 2 W board: 48000.19 frames/s, `mclk_ratio=256`, `upsample=1`. Regression: `tests/test_pcm1808_pio.py` simulates the program on a 64-BCK frame. `PCM1808_OUTPUT_UPSAMPLE` default is now 1.
- **Quartz at 24 kHz.** The engine also measures at 24 kHz (a codec strapped 512 fs), with `xcorr` the default timestamp method there and a 24 kHz weak-signal limit; 48 kHz is unchanged. 24 kHz is validated on the handoff vectors resampled by `scripts/decimate_vectors.py` (`tests/build_quartz_tests.sh`). See QUARTZ_TIMING.md, "Capture rate".
- **Motor front-end filter** (`Quartz pickup signal filter — DSP spec.md`). `MotorFilter` in `quartz_dsp.h`: HP4 400 Hz + LP8 Butterworth (`lpfHz`, default 15 kHz at 48 kHz, off at 24 kHz) + optional notch (`notchHz`, `notchQ`), on in motor mode only (`getQuartz.filter.on`). Default `tsMethod` is xcorr whenever LP8 is on. New HID/BLE `patchState.quartz` keys and CLI `quartz lpf|notch|notchq`. Tests: scipy-matched designs, float32 response, settle, §9 vectors with engine defaults and the HP4-only reference, interference vectors (`scripts/interference_vectors.py`).
- **xcorr real-time fix.** xcorr cost 1.2 ms per timestamp and 5–16.5 ms per template-building pulse (software double, zero-padded 512-point FFTs), so with xcorr the default every pulse overran a 5 ms capture block and restarted the measurement (bench: no pulses ever detected). Now float32, m-point DFTs, time-domain integer-lag search, hierarchical fine search, cached segment spectra, hot paths in RAM at -O3: 0.27 ms per timestamp, at most 3.4 ms per template pulse. §9 results unchanged.
- **Motor pulse gate** (`pulseGate`, default 0.25): drops detected pulses below 0.25 × the typical peak (2.5 s warm-up hold, adaptive reference) and lets a much stronger burst restart a pulse group in the detector. Fixes the bench's 2.5 Hz spike interference. HID `patchState.quartz.pulseGate`, `getQuartz.motor.gatedPulses`, CLI `quartz pgate`. Verified on a 1 Hz watch: no lost pulses, 10 s inhibition of 4 cycles at 8192 Hz measured (485.6 µs jumps), +4.43 s/d raw, +0.21 s/d corrected (uncalibrated).
- **Free-running quartz (run modes).** `runMode` `single` / `repeat` (default) / `continuous`: repeat keeps each gate's result as `last` and starts the next measurement; the headline and OLED show the last complete result. HID `patchState.quartz.runMode`, `getQuartz.runMode` / `completedRuns` / `headline` / `last`, CLI `quartz run`.
- **Lobe selection.** Multi-lobe drive pulses (bench watch: the second lobe peaks right at the reference's 0.3 ms search edge) were timed on alternating lobes, giving false inhibition events. MotorTiming now chooses once per measurement (end of the gate warm-up) to time the second lobe when the median second/first lobe ratio is ≥ 1.5; `getQuartz.motor.secondLobe`. Found from raw audio of the watch; unit test reproduces it (reference: up to 99 µs residual and false events; selection: < 1 µs).
- **LEFT pickup MUX.** CD74HC4053E select on GP22 (`PICKUP_MUX_GPIO`, Pico 2 / 2 W): LOW = mechanical pickup, HIGH = inductive coil, following the quartz mode (`pickup_mux.h`).

## Device mode, flash store, beats, GPS detail, calibration log (2026-11-18)

- **Device modes.** `usbMic` (default) and `standalone`, persisted (DEVICE region, magic `DEV1`). A run latch (`run start|stop|status`, HID `start`/`stop`) lets capture and analysis run without a USB stream; standalone starts it at boot, skips the audio ring and the sample repeat, and sends silence on the USB IN endpoint. CLI `device`, `run`; OLED tag `SA` / `USB`; header and quartz status texts `no host stream`, `stopped`, `clock check...`.
- **`flash_store`.** One owner for the EEPROM-emulation sector, now a 1 KB image: TIMEBASE [0,256), DEVICE [256,512), TBLOG [512,1024). `flash_store_commit_paused()` refuses while USB audio streams, pauses and restarts capture, verifies by read-back, and skips when nothing changed. Init order in `setup()`: `control_api_init`, `flash_store_init`, `timebase_init`, `device_mode_init`, `audio_source_init`, `device_boot_run`.
- **Calibration log.** 24-entry ring (`timebase_log.h`, record `TBL1`), GPS-PPS policy (64-pulse window, 10 min continuous lock, UTC known, `logDeltaPpm` 0.05..10 default 0.2, 1 day / 30 days), deferred write (never while streaming or while a quartz measurement is acquiring / measuring; retry 10 s / 60 s). CLI `timebase log [clear]`, `timebase logdelta [ppm]`.
- **GPS detail.** `nmea.h` parses RMC, GGA (+ position), GSA (union per epoch) and GSV (up to 32 satellites, 5 s ageing, PRN normalisation per system); `timebase gps` and HID `getGps`. Needs `-DGPS_UART_RX=N` (no shipped env sets it).
- **Per-beat ring.** 64 `dsp_beat_t` records in `beat_analysis` (grid id, k, parity, residual `u_us` against the nominal grid, corrected by the timebase ppm); CLI `dsp beats [n]`, HID `getBeats` / `beats` notify.
- **Pipeline table.** `dsp_pipeline_nodes()` (block `group` / `order`, data-flow edges, quartz node) in `hello.caps.pipeline`; CLI `dsp graph`.
- **Quartz engine.** Motor / LCD / fork timing on the raw stereo codes (PCM1808 builds only), `quartz` CLI, HID `getQuartz`, OLED quartz screens; library in `src/quartz/`, mechanical analysis moved to `src/mechanical/`.
- **Tooling.** `tests/run_all.sh` (15 rows), `.github/workflows/ci.yml`, `codeql.yml`, `dependabot.yml`.
- Docs refreshed to match: README, AS_BUILT_ARCHITECTURE (new §4.3, §8.7 to §8.10, §12.1), TIMEBASE_CALIBRATION, DISPLAY, QUARTZ_TIMING, build_and_flash, acceptance_results.

## Pico 2 PCB pin map (2026-11-08)

- `pico2_pcm1808`: MCLK GP21, LRCK GP20, DOUT GP19, BCK GP18 (header 27/26/25/24) — no-cross wiring.
- Board-specific PIO blobs: `pcm1808_i2s_pico2.pio.h` vs `pcm1808_i2s_legacy.pio.h` (Kiwi unchanged GP2/3/4).
- PIO template moved to `scripts/pcm1808_i2s.pio.in` (not under `src/`, so PlatformIO won’t auto-pioasm placeholders).
- Regen: `python3 scripts/gen_pcm1808_pio.py`.

## Added

- `PCM1808` audio source (`AUDIO_SOURCE=3`) with PlatformIO envs `pico_pcm1808` (RP2040 Pico @ 150 MHz), `pico2_pcm1808`, and `kiwi_pcm1808`.
- RP2040 ADC/SYNTHETIC envs: `pico`, `pico_synthetic` (default 133 MHz).
- `pcm1808_clock` — GPOUT0 on GP21 from PLL_SYS, div `12 + 0x3500`, started at `audio_source_init`.
- `pcm1808_i2s.pio` + checked-in `include/pcm1808_i2s.pio.h`; regen via `scripts/gen_pcm1808_pio.py`.
- `pcm1808_capture` — PIO RX + DMA ping-pong `2 × 240` stereo frames; left → mono PCM16 into `audio_ring`.
- `pcm1808_format.h` — host-testable left-slot conversion; `tests/test_pcm1808_pcm_conversion.c`.
- Diagnostics counters for clock/MCLK/DMA/frames/resync/peak/saturation (P3.0 §7).
- `docs/PCM1808_WIRING_AND_CLOCKS.md` — wiring, straps, fractional divider, Gate B checklist.

## Preserved

- Composite CDC + UAC2 descriptors and TinyUSB feed of **48 samples/ms** with flow control.
- Existing `pico2`, `pico2_synthetic`, `kiwi`, `kiwi_synthetic` envs and ADC/SYNTHETIC code paths.
- Ring capacity 8192, prefill 480, stream FSM, status LED GP25, optional `DIAG_UART`.
- No runtime PLL_SYS reprogramming; no stereo USB presentation; no CMake migration.

## Not hardware-verified in this change

- Oscilloscope confirmation of SCKI/BCK/LRCK.
- USB enumeration / recording soak with PCM1808 attached.
