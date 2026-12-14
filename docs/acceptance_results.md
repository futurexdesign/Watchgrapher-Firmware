# Acceptance results

**Current status (2026-11-25):** `tests/run_all.sh` passes 70/70; the web checkout passes 602/602 tests, typecheck, lint and production build. All seven PlatformIO environments were independently reported successful; the current ST3600 synthetic clip build succeeds at 243,540 B RAM and 1,032,600 B flash. ST3600 drop timing was rechecked on the connected Pico 2 W with PPS active (details below). Remaining physical gates are BLE iPad/soak, HW-02, PCM1808 ADC/USB measurements, and the OLED USB AUDIO visual check. The build table and early checklist below are historical baseline measurements from 2026-11-18.

## Build

| Env | Result | RAM / Flash used (2026-11-18) |
|---|---|---|
| `pico2` | SUCCESS — UF2 produced | 92,352 B / 205,936 B |
| `pico2_synthetic` | SUCCESS — UF2 produced | 79,856 B / 242,792 B |
| `kiwi` | SUCCESS (earlier build; not rebuilt in the 2026-11-18 run) | — |
| `kiwi_synthetic` | SUCCESS (earlier build; not rebuilt in the 2026-11-18 run) | — |
| `pico2_pcm1808` | SUCCESS — UF2 produced (compiled; **not hardware-tested**) | 164,600 B / 255,208 B |
| `kiwi_pcm1808` | SUCCESS — UF2 produced (compiled; **not hardware-tested**) | 164,308 B / 254,344 B |

## Host unit tests

| Test | Result |
|---|---|
| `tests/test_pcm_conversion.c` | OK (ADC mirror) |
| `tests/test_pcm1808_pcm_conversion.cpp` | OK (P3.0 §5.5 vectors) |
| `tests/test_pcm1808_rate.cpp` | OK (256/384/512 fs classification) |
| `tests/test_beat_fit.cpp` | OK (≈0.1 s/d on whole-sample ticks; dropouts, spurious events, long runs) |
| `tests/test_pps_filter.cpp` | OK (23.4 ppm ± 0.001; glitch / missed-pulse rejection) |
| `tests/test_ui_format.cpp` | OK (rate / amplitude / BE / bph formatting, widths, trend scale) |
| `tests/test_calibrate_timebase.py` | OK (30 min synthetic: 23.4 ppm ± 0.02; min-RTT 6× better with latency spikes) |
| `tests/test_ring_buffer.c` | OK |
| `tests/test_nmea.cpp` | OK (RMC / GGA / GSA / GSV, multi-GNSS union, PRN normalisation, ageing) |
| `tests/test_dsp_blocks.cpp` | OK (block table and pipeline graph agree) |
| `tests/test_timebase_log.cpp` | OK (ring, flash record, PPS policy) |
| `tests/test_device_cli_format.cpp` | OK (device / run / beats / graph / GPS / log formatters) |
| `tests/build_quartz_tests.sh` | OK: `test_quartz_units`, `test_hid_json`, `test_quartz_cli_format`, and with the git-ignored vectors present `test_quartz_vectors` (handoff §9 table) and `test_quartz_engine` |

Run everything with `tests/run_all.sh`: 15 rows, 15 PASS, 0 FAIL, 0 SKIP on 2026-11-18 (the quartz vector and engine rows are SKIP when `docs/handoff/vectors/*.wav` is absent, as in CI). On hardware nothing here replaces the soak items below.

## Checklist

### Baseline USB / ADC / SYNTHETIC

- [x] `SYNTHETIC` UF2 builds
- [x] `ADC` UF2 builds and uses DMA (not ADC polling) — code path present
- [ ] Host captures signed mono PCM24 (S24LE) at 48 kHz — **untested on hardware** (this session)
- [x] No forced software gain / NR / hidden resampling in firmware
- [ ] ADC input safety confirmed before TL071 connect — **operator must verify**
- [x] USB buffer drift handled (47/48/49 + counters) — **needs hardware soak**
- [ ] 30-minute continuous capture — **untested**
- [ ] Quiet noise floor + watch-tick captures archived — **untested**
- [ ] Stream open/close + USB reconnect — **untested**
- [x] Limitations documented (CDC present; Arduino stack)

### PCM1808 (P3.0)

- [x] `clock_gpio_init_int_frac16` present in bundled Pico SDK; used for GP21 MCLK
- [x] Checked-in `pcm1808_i2s.pio.h` + `scripts/gen_pcm1808_pio.py`
- [x] MCLK starts at boot on PCM1808 envs (scope without USB stream)
- [x] PIO + DMA ping-pong `2×240` stereo frames; left → mono PCM24 (right kept raw for the quartz engine)
- [x] Diagnostics counters per P3.0 §7
- [x] Gate B: GP21 ≈ 12.288 MHz average — **historically measured on RP2040 `pico_pcm1808` (removed): 12.288199 MHz**, stable over a 3.4 s gate; re-verify on `pico2_pcm1808` / `kiwi_pcm1808`
- [ ] Gate B: BCK ≈ 3.072 MHz, LRCK ≈ 48 kHz with module powered — **not hardware-tested**
- [ ] USB record from PCM1808 — **not hardware-tested**

## Known limitations

1. USB CDC Serial appears next to the microphone (Adafruit TinyUSB Arduino requirement).
2. Host-side success (enumeration, ALSA/CoreAudio/WASAPI) is unverified here for PCM1808.
3. Fractional MCLK has edge jitter by design; measure average frequency.
4. PIO BCK/LRCK waits are baked into board-specific headers (Pico 2: GP18/GP20, Kiwi/legacy: GP2/GP3); pin changes need PIO regen (`scripts/gen_pcm1808_pio.py`).
5. ISO packet sizing (47/48/49) is handled by TinyUSB flow control (`CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL=1`); the former `APP_FIXED_PACKET_48` knob was unused and has been removed.

## BLE transport: hardware day 2026-11-23 (Pico 2 W, synthetic source)

Plan: `docs/plans/BLE_TRANSPORT_PLAN.md` (rev. 4); test IDs from `docs/plans/BLE_TRANSPORT_TESTS.md`. Board: Pico 2 W, `TG-F7B4`, USB to a MacBook Air (macOS, Chrome 157). No PCM1808 attached, so every audio test uses the synthetic source, which since rev. 4 also feeds the DSP graph (it reads 18,000 bph, +36.0 s/d, as expected from its 19,192-sample loop).

**Bench tools** (manager scratch, not in the repo): a Python client for the framed protocol over USB HID (`hidapi`) and BLE (`bleak`, the Mac as central); USB audio recorded with PortAudio (`sounddevice`, 48 kHz S24). Every recording is checked **sample by sample** against `include/tick_tock_pcm.h` (±2 LSB for CoreAudio's float path): any dropped, repeated or corrupted sample counts as a discontinuity. ffmpeg's AVFoundation capture was rejected as a recorder: it dropped 512-sample buffers on the host (22 % of a 15 s take) while the device counters were clean.

### Defects found on hardware and fixed (all in the working tree)

| # | Symptom | Cause | Fix | Regression test |
|---|---|---|---|---|
| 1 | Web app: "timeout waiting for hello" | A3-M2 (BLE session) not yet wired; frames were counted and dropped | `BleLink` + `Session` + BLE `ArbiterPort` (`src/ble_control.cpp`, `src/control/arbiter_port.cpp`) | HW-05 |
| 2 | Hello still timed out; `getLink`: one notification per connection | BTstack can deliver the can-send callback **inside** the registration call; the pacer then marked it pending after it had already run, so it never asked again | `BlePacer::request()` sets `pending_` before the call (`include/control/ble_pacer.h`) | PACE-11 |
| 3 | With every stream subscribed at its maximum, `unsubscribe` never got a reply | `Session::task()` started the next notify in the same pass that finished the previous one, so on a link busy at the start of every task a waiting request was never dispatched | A waiting request now goes before the next notify (`src/control/session.cpp`) | SES-15 |
| 4 | Audio gaps in the synthetic build | A ring refill could run up to six DSP blocks in one main-loop pass | At most one DSP block per pass (`src/audio_source.cpp`) | sample check |
| 5 | Audio gaps whenever BLE carried traffic (both radio cores) | USB IN FIFO of 4 packets: flow control keeps it half full, ~2 ms of slack; BLE load stretches main-loop passes to 4–9 ms (on core 1 through slower core-0 code, probably XIP cache contention) | `CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ` 588 → 2352 (16 packets, ~8 ms), catch-up 5 → 12 frames (`platformio.ini`, `src/usb_audio.cpp`); +1,764 B RAM in every env | sample check |

### Build and static (BLD, CLI, CORE)

| ID | Result | Notes |
|---|---|---|
| BLD-01 | **Fail (marginal, explained)** | All non-W envs build. `pico2_pcm1808_cli`: 166,396 B RAM / 261,476 B flash vs limits 165,624 / 261,360. Flash +116 B over (M2 wiring); RAM over by the deliberate +1,764 B USB FIFO (defect 5). Limits need re-baselining |
| BLD-02 | Pass | `pico2w_pcm1808` 251,928 B RAM (≤ 262,144), 618,880 B flash (≤ 720 KB) |
| BLD-03 | Pass | `ci.yml` parses; matrix has `pico2w_pcm1808`, `pico2w_synthetic` |
| BLD-04 | Pass | cppcheck (CI flags) exit 0; clang-format clean on changed lines |
| BLD-05 | Pass | No `setValue` on TX; no heap calls in `ble_control.cpp` / `src/control/*.cpp` outside setup |
| BLD-06 | Pass | `pico2w_synthetic` (core 1 default) links `initVariant` from `variants/rpipico2w_tg` |
| CLI-01 | Pass | `pico2_pcm1808` vs `_cli`: flash −53,312 B, RAM −1,880 B |
| CLI-02 | Pass | No `cli/` or `serial_cli` objects in the no-CLI build |
| CLI-04 | Pass | Every `Serial.` use outside CLI sources is inside `#if TG_SERIAL_CLI`, except `Serial.begin()` (CDC kept, F-18) |
| CLI-05 | Pass | No `serial_cli_*` symbols in the no-CLI ELF |
| CLI-07 | Pass | `tud_cdc_line_state_cb` and the descriptor callback present; `usb_audio.cpp` untouched by A8 |
| CORE-01 | Pass | Core-0 ELF: `initVariant` calls `init_cyw43_wifi`, no `ble_core_setup1`; core-1 ELF: `initVariant` calls nothing |
| CORE-02 / 04 | Pass | `tests/check_ble_core.sh` |
| CORE-05 | Pass | Core 1: `core == 1`, `core1StackFree` 5,456–6,752 B (≥ 2,048) under load |
| Host tests | Pass | `tests/run_all.sh`: 22 / 22 (adds PACE-11, SES-15) |

### Hardware

| ID | Result | Measurements |
|---|---|---|
| HW-04 | Pass (macOS Chrome / bleak) | ATT MTU 527 (INFO), bleak reports 515; ≥ 66. iPad/Bluefy, Windows, Android: **not run** |
| HW-05 | Pass | `hello` over BLE: 32 frames, link `{kind: ble, mtu: 527}` |
| HW-07 | Pass, with a finding | `ping` ×100: mean 63–65 ms, p95 89 ms, max 120–147 ms (30 ms connection interval). Each stream alone reaches its cap (metrics 20 Hz, beat/timing 5 Hz, events/beats 5/s). **Link capacity ≈ 100 frames/s (≈ 6 KB/s, macOS).** Frames per message: beat 16, timing 8, event 6, beats 5, metrics 4. The current `LINK_RATE_CAPS.webble` (10/2/2/2 + events + beats) asks for ≈ 143 frames/s, so streams share the link and events fall to ~1/s. iPad/Bluefy figures still needed to set the caps |
| HW-10 | Pass (Mac USB HID + Mac BLE) | BLE request while USB owns: `linkBusy`; BLE `claim {takeover}` → USB gets `controlReleased {to: ble}`; reverse works. The iPad dialog part: **not run** |
| HW-11 | Pass (Mac variant) | 20 connect / hello / disconnect cycles: 0 failures, find+connect mean 1.49 s, max 2.84 s; `disconnects` +20; advertising resumes. iPad cycles: **not run** |
| HW-14 | Pass | 10 × `saveTimebase` over BLE: all ok, 121–237 ms each, no disconnect |
| HW-18 | Pass | `pio run -t upload` on the no-CLI `pico2w_synthetic`: 1200-baud reset into BOOTSEL over the kept CDC port, upload 17 s |
| HW-19 | **Decided: core 1 default (2026-11-23)** | 30 s, BLE subscribed at caps, after defect 5's fix: core 0: 5 discontinuities, loop max 8.7 ms, DSP block max 3.1 ms; core 1: 0 discontinuities, loop max 6.5 ms, DSP block max 1.8 ms. Without BLE traffic both are clean. 10 min soak on core 1 clean; `core1StackFree` 5.4 to 6.7 KB. Decision: `TG_BLE_CORE=1` and the project variant are the default of every W env; core 0 is an override. iPad part: **not run** |
| HW-02 (core 1, BLE advertising) | **Open: rare gap, source unconfirmed** | Run 1 (14-env compile on the same Mac): 2 gaps of 836 / 944 samples at 531.7 s. Run 2 (idle Mac): 1 gap of 676 samples (14 ms) at 150.7 s. Both: device counters clean (0 underrun / overrun / short write, samples sent = 600 s), loop max 1.4 / 3.6 ms (well inside the FIFO slack), PortAudio no overflow. The BLE-loaded 10 min run had 0 gaps, so the gaps don't follow device load. Most likely host-side (CoreAudio dropping buffers PortAudio doesn't flag); to confirm, record on a second host (Linux, `arecord`) |
| HW-06 / HW-13 short (core 1) | Pass | 10 min, USB audio + BLE subscribed at `LINK_RATE_CAPS.webble`: **0 discontinuities in 28.8 M samples**, 0 underruns / overruns / short writes, 0 BLE disconnects / retries / drops, ≈ 102 frames/s. Loop max 8.3 ms: at the edge of the ~8 ms FIFO slack |
| HW-03, 08, 09, 12, 15, 16, 17 | Not run | Need nRF Connect / iPad / Android / power bank / OLED observation by the user |
| HW-01 (PCM1808), HW-00 | Not run | No PCM1808 attached; no plain Pico 2 baseline run |
| HW-13 (1 h soak) | Not run yet | |

### Follow-ups from the measurements

- **Loop-time margin.** Under BLE load the core-1 build still reaches 8.3 ms main-loop passes against ~8 ms of USB slack. Candidates: put the hot DSP and USB-feed code in RAM (`__not_in_flash_func`) to remove the XIP contention, move the large `beat` JSON off the per-poll path, or raise the IN FIFO further (latency is irrelevant here).
- **BLE rate caps.** Reduce `LINK_RATE_CAPS.webble` to fit ≈ 80 frames/s (for example metrics 4 Hz, beat 1 Hz, timing 1 Hz, with events and beats), or shrink the `beat` notify, after the iPad measurement.
- **`TG_BLE_CORE`.** Decided 2026-11-23: core 1 is the default for every W env (`[ble]` flag, project variant in `[board_pico2w]`); env `pico2w_synthetic_core1` is removed. Core 0 remains a documented override (`docs/build_and_flash.md`, "Radio core").

### Revision 5: BLE throughput (packed beats, large frames, 15 ms interval), 2026-11-23

Plan §14; tests §12. Board on `pico2w_synthetic` (radio on core 1, the default since 2026-11-23).

| ID | Result | Measurements |
|---|---|---|
| Host BP-01..04, BP-06 (encoder), LF-01..05 | Pass | `tests/run_all.sh` 23 / 23 (adds `beats_packed`); web 43 files / 564 tests (PK-, LF-W- ids) |
| 15 ms interval (§14.4) | Pass (macOS) | Accepted first time: `connIntervalUs` 15000, `connParamStep` 1, 0 rejects. Ping 32 ms mean / 44 ms p95 (was 65 / 89 ms at 30 ms) |
| Large frames (§14.3) | Pass after a fix | **Finding:** a notification value above 248 bytes (HCI ACL payload > 255) gets no answer and leaves the radio unable to advertise until reset (bisected: 245 and 248 work, 249 / 251 / 255 fail). `txMax` is therefore **244** on the Pico 2 W (`kTxFrameMax`, `src/ble_control.cpp`); a `frameMax` of 255 negotiates to 244 and runs cleanly |
| HW-07b | Pass | All streams at their maximum together (metrics 20 Hz, beat / timing / events / packed beats 5 Hz): 63-byte frames: 203 notifications/s, 11.8 KB/s, metrics only reaches 13 Hz (saturated); **244-byte frames: every stream at its maximum, 65 notifications/s, 13.1 KB/s**. At that load the link is byte-limited (≈ 13 KB/s, data length extension off) and ping rises to ≈ 350 ms. Packed beats: 5 beats/s cost 630 B/s (JSON `beats`: 1,365 B/s) |
| HW-20 (36,000 bph) | **Pass (link)** | `TG_SYNTH_SPEED=2`, 591 s, packed beats + `beat` 2 Hz + `metrics` 5 Hz, 244-byte frames: locked 36,000 bph; **5,907 / 5,907 beats delivered (seq 93–5999), no gaps, no duplicates**; arrival lag above the fastest beat p50 15 ms, p95 79 ms, max 237 ms; 23 notifications/s, 4.1 KB/s ≈ 31 % of capacity; 0 retries, no disconnect. USB audio: 3 clean skips (616–800 samples), the same signature as the open HW-02 item (device counters clean, loop max 5.2 ms) |

**Budget note (superseded the same day: BLD-02 raised to 314,572 B, TIMING_ENGINE_PLAN.md §6):** `pico2w_pcm1808` RAM was 256,336 B against the then BLD-02 limit of 262,144 B (5.8 KB left) after the 16-packet USB FIFO, the 244-byte TX ring and the 32-beat scratch. The legacy JSON `beats` encoder is the first candidate to drop if space runs out.
| HW-04 / §14.4 (iPhone, web app Link panel) | Pass | Reported by the user, 2026-11-23: connection interval **15.00 ms** (the 15 ms request accepted), ATT MTU **527**, so 244-byte frames fit (`txMax`). Throughput and the HW-08 view walk-through on iOS are still to do |

### Recorded watch clips (synthetic source), 2026-11-23

`assets/synth_clips/` (README has the full table): nine whole-beat loops and one watch-change clip cut from the ChronoPulse recordings; `-DTG_SYNTH_CLIP=<id>` plays one. On the board (52°, 20 s): every clip locks at its nominal rate and reads its loop's designed rate within 0.25 s/d. Two firmware defects found and fixed, both covered by host rows that run the real DSP chain over the clips (`tests/dsp_host`, `tests/run_all.sh`: `dsp-host-nh35`, `dsp-host-st3600-amp`, `dsp-host-switch`; each fails on the previous code):

| Defect | Fix | Result |
|---|---|---|
| Amplitude invalid on clipped recordings (ST3600: 0 of 256 ticks; Waltham: 81 of 202) | Drop = strongest pulse by 0.5 ms mean \|x\|, not peak sample; a full pulse list keeps the strongest (`tick_detect.cpp`) | ST3600 328° (ChronoPulse 327°), Waltham 307° (309°); valid on 256/256 and 199/202 ticks |
| Rolling mean overshot to 26–34 s/d for a whole window after a watch change | Means and amplitude history restart on a new nominal rate; rate / beat error enter the means only once the fit spans ¾ of its window (`beat_analysis.cpp`, `beat_fit_span()`) | Switch clip: empty ~5 s, then +3.2 to +3.8 s/d (28,800) and +7.0 to +7.6 (21,600) |

### OLED orientation, 2026-11-24

**Pass (user-confirmed).** The OLED is correctly oriented with the current
`DISPLAY_ROTATION` setting of `3`.

### Timing engine U2 and drop-mode CPU, 2026-11-24

Pico 2 W, `pico2w_synthetic` clip builds (BLE on core 1), working tree
based on `87cef78`. Builds used the clip-header parser fix. The second
series also used the packed Cortex-M33 correlation and running-sum changes
in `tick_shape.cpp`. Standalone settings were 52° lift and 20 s averaging.

**U2 passes over HID.** On NH35 in USB microphone mode the board locked at
21,600 bph with `analysis: "off"` and invalid rate, beat error and amplitude.
Worst DSP block was 519 µs and worst loop 1,978 µs. In standalone unlock mode
these were 1,649 µs and 2,668 µs. The OLED USB AUDIO message was not checked
visually in this run.

| Clip | Drop DSP max, baseline → packed (µs) | Loop max, baseline → packed (µs) | Rate, baseline → packed (s/d) | Designed rate (s/d) |
|---|---:|---:|---:|---:|
| NH35 | 5,724 → 5,816 | 5,986 → 5,937 | +3.986 → +3.994 | +4.05 |
| Starbucks | 7,817 → 5,821 | 7,925 → 7,315 | +4.439 → +4.439 | +4.50 |
| ST3600 | 7,258 → 5,666 | 8,077 → 5,786 | +11.452 → +12.096 | +12.05 |

All sampled readings in the table were locked, settled, and valid. Packed
correlation passed all 51 sanitized host tests and preserved the 30 host
fixture results. **The board still exceeds the 5,000 µs DSP budget** on
all three clips. The 8,000 µs loop budget passed on the second series.
PPS calibration was active on the board and some captures recorded a clock
cut. For the three packed-correlation runs, replaying the host clips with a
representative PPS step at 16.2 seconds and sampling at 48, 50, 52, 54, and
56 seconds gave maximum board/host deltas of 0.026 s/d, 0.030 ms beat
error, and 0.321° amplitude.

Raw evidence is in `/tmp/tg-board-nh35-usb.json`, the baseline
`/tmp/tg-board-{nh35,r3235_starbucks_28800,st3600_21600}.jsonl` files,
and `/tmp/tg-board-optimized-*.jsonl`.

A temporary stage-profile NH35 build attributed 4,179 µs of its worst
6,116 µs DSP block to two template matches. No other stage exceeded 394 µs
in that block. The profile snapshot is in
`/tmp/tg-board-stage-nh35_21600.jsonl`.

The follow-up matcher revision uses exact 32-bit division steps for the
bounded normalization arithmetic and keeps the hot matcher in SRAM. It
passed all 51 sanitized host tests, retained all 30 fixture readings and
4,780 beat records, and passed 11,000 randomized match checks plus
2,925,790 signed quotient checks under sanitizers. On board, the three
stress clips then met both CPU limits:

| Clip | Rate (s/d) | DSP max (µs) | Loop max (µs) |
|---|---:|---:|---:|
| NH35 | +3.993 | 4,062 | 4,167 |
| Starbucks | +4.439 | 4,189 | 6,405 |
| ST3600 | +12.096 | 4,069 | 4,184 |

All five stationary samples per clip were locked, settled and valid. The
ST3600 reading returned to within 0.05 s/d of the designed +12.05 s/d.
The previous clock-cut phase error did not recur in this isolated run.

The full 10-clip unlock/drop matrix then completed on the board. All nine
stationary clips had five locked, settled, valid samples in each mode; the
largest stationary drop-mode DSP block was 4,142 µs and the largest loop was
4,426 µs. The switch capture peaked at 4,154 µs DSP and 5,105 µs loop. The
ST3600 was the only rate outlier: unlock measured +12.019 s/d, while drop
measured +15.155 s/d, with 0.985 ms beat error and 317.543° amplitude. The
drop capture had zero clock cuts and PPS calibration around −0.57 ppm. Raw
matrix files are `/tmp/tg-board-full-<clip>.jsonl`.

### ST3600 delayed-activation investigation, 2026-11-24

The outlier reproduced in the host DSP harness without a PPS step or clock
cut. Enabling drop timing at 56.4 s on the running ST3600 loop gave +15.225
s/d, 0.985 ms beat error and 317.5° amplitude. The phase-dependent error
came from the envelope anchor search selecting a trailing pulse lobe after
Stage A had already identified a distinct drop pulse.

The candidate fix keeps the existing ring-availability check and uses
Stage A's drop seed to center the template search only when its pulse is more
than 5 ms after unlock. It leaves the existing envelope search in place for
closer pulses. Two host regressions activate drop timing at 56.1 and 56.4 s,
matching the board's delayed activation. Across their five settled samples,
rates were +12.047 to +12.055 s/d, beat error 0.263 to 0.353 ms, and amplitude
335.4 to 336.1°. Each sample remained locked, valid, and cut-free.

The complete host suite passes **53/53** with the new regressions. The
updated firmware builds for `pico2w_st3600_21600` at 234,896 B RAM and
1,025,352 B flash. Board confirmation of the fix is pending: the firmware
flashed successfully, but the HID bench client could not reopen the device
after USB re-enumeration. The board's previous state was USB microphone mode,
stopped; the current run state could not be read back.

`compare.py` was also run on all 30 synthetic and recorded fixtures. The
direct-seed change corrected ST3600 and left the other fixture metrics within
their existing tolerances except Waltham beat error: 0.4089 ms versus 0.4338
ms before the change (a 0.0249 ms shift, just beyond the ±0.02 ms parity
limit). Waltham rate shifted by +0.013 s/d and amplitude by +0.47°.

The delayed-activation fix was then exercised on the board. The patched
ST3600 image was readable once over HID and reported `SYNTHETIC:st3600_21600`,
but the end-to-end validator could not reopen the HID interface after that
client closed. No browser or other application was connected, and macOS still
enumerated the board. The subsequent PlatformIO port check found a stale
serial monitor session (session
`5ed71d29-413e-49a6-8e5d-b25d1b3da6a1`, PID 23612); closing it removed the OS
process, but PlatformIO continued to report the closed session as the port
owner. After approval, a scoped PlatformIO server reset cleared its state and
the ST3600 image reflashed successfully. HID still failed to open immediately
after that re-enumeration, so the validator did not change settings or measure
the board. A BLE fallback could not be used because the host's CoreBluetooth
backend reported `NO_BLUETOOTH`. Current board mode/run state could not be read
back after the reflash. Board confirmation of the ST3600 fix and new default
remains pending; the default-hybrid firmware build and full host suite pass
(54/54).

After a user-initiated hard reboot, USB re-enumerated as
`/dev/cu.usbmodem1101` (same serial number `637B720D81ABCEA1`, new USB
location). The validator was retried against the now-enumerated board and
again failed at `hidapi.open_path()` after its bounded retry window. Thus the
port drift was resolved, but the HID-open failure persisted; no timing
settings were changed and no ST3600 board readings were captured.

### ST3600 board confirmation and HID access diagnosis, 2026-11-24

The same no-flash validator then ran with host hardware access and completed.
This isolates the earlier `hidapi.open_path()` failures to the default sandbox
access boundary: the validator and firmware were unchanged. The host's
`hidtest` also could not open the interface when run sandboxed. The current
firmware diff does not change the HID report descriptor or endpoint setup; the
flashed ST3600 image's 36-byte report descriptor exactly matches macOS
IORegistry. Its BLE startup wait is bounded at 3 s and does not fit the
observed 40 s open failures.

The uploaded candidate predates the hybrid-default change, so the validator
explicitly selected drop timing. With lift 52°, `avgS` 20 s, and PPS active
(`calSource: pps`, calibration about −0.53 ppm), all five samples were locked,
settled, valid and cut-free. Median rate was +12.002 s/d against the +12.05
designed loop rate (−0.048 s/d); beat error was 0.302 ms; amplitude was
336.065° versus ChronoPulse onset 327° (9.065° high); jitter was 43.677 µs.
Worst DSP block was 3,913 µs (5,000 µs budget) and worst loop 4,192 µs
(8,000 µs budget). The ST3600 delayed-activation fix is confirmed on hardware.
The validator restored USB microphone mode with the run latch stopped. Raw
data: `/tmp/tg-st3600-board-confirm.jsonl`.

### ST3600 recheck on current timing code, 2026-11-25

Built and flashed the current `pico2w_synthetic` firmware with the
`st3600_21600` clip. With PPS active and `timingLandmark` explicitly set to
drop, all five samples were locked, settled and valid; every sample reported
`calSource: pps`. Median rate was +11.905 s/d against +12.05 designed
(−0.145 s/d); beat error was 0.306 ms; amplitude was 336.062°; jitter was
43.677 µs. DSP max was 4,286 µs (5,000 µs budget), loop max 4,421 µs
(8,000 µs budget), with zero underruns and short writes. The validator restored
USB microphone mode and stopped the run latch. Raw data:
`/tmp/tg-st3600-current-board-confirm.jsonl`.

The firmware host suite passed 70/70. The web suite passed 602/602 after
adding capability-aware pipeline contract coverage for the optional
`detectFilter` branch. Web typecheck, lint and production build also passed.
This board run explicitly selected drop timing; a no-override hybrid-default
measurement and the larger recorded-clip matrix remain open.
