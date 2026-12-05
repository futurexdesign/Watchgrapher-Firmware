# Quartz pickup signal filter — DSP spec

Dec 3, 2026 · @Kevin

> **Status (2026-12-03): implemented, with these corrections.**
>
> 1. **The board runs at 48 kHz.** It is strapped 256 fs; it measured 24 kHz only because the I2S PIO dropped every other frame (fixed 2026-12-03). The "2.5 kHz alias" was that frame drop folding 21.5 kHz down. The 24 kHz rows below apply only to a board strapped 512 fs.
> 2. **Default timestamp method is xcorr whenever LP8 is on.** Behind LP8 the threshold method fails §9 at 48 kHz (20 µV jitter 4.36 µs vs 4.0; duty sweep 0.705 vs 0.6). Threshold stays the default only at 48 kHz with `lpfHz` 0. The vector test gates the method in effect.
> 3. **Settle is unchanged without the notch** (20 ms, `kDefaultSettleS`); `max(50 ms, 10·Q/(π·f0))` applies only with the notch on. So the HP4-only path is bit-identical to before (`MotorFilter` HP4-only == `Highpass4`).
> 4. **No "7.5 kHz design at 24 kHz" rule**: `design_butterworth_lowpass8(fs, fc)` designs whatever corner it is given; `lpfHz` simply defaults to 0 at 24 kHz.
> 5. **JP1 bridged is ×11**; ×1111 is the whole chain's gain with JP1 bridged.
> 6. **Interference vectors are generated, not saved** (`docs/handoff/vectors` is git-ignored): `scripts/interference_vectors.py`, run by `tests/build_quartz_tests.sh` at 48 kHz (21.5 kHz at 20 and 200 sigmas, defaults) and 24 kHz (2.5 kHz at 20 sigmas, notch 2500 Q 20). Without the filter 8 of 9 vectors fail; with it all pass.
> 7. **No pipeline node.** The filter is reported in `getQuartz.filter` (`on` only in motor mode) and `getState.quartz` (`lpfHz`, `notchHz`, `notchQ`); a `caps.pipeline` node would push the longest `hello` over 2048 bytes.
>
> Measured on the Pico 2 W at 48 kHz: LP8 costs about 130 µs per 5 ms block, the notch about 15 µs.

This spec adds a fixed low-pass filter, plus an optional notch, to the motor-pulse path of the quartz engine, so the 26.5 kHz interference seen on the inductive pickup cannot set the pulse detector's threshold. It changes only the LEFT (inductive) channel in **motor** mode. LCD, crystal and fork paths are untouched.

## Problem and goal

**What was measured (2026-12-02/03).** At OUT\_IND with JP1 bridged (×1111), the scope showed a steady band of about 1 V peak to peak at **26.5 kHz**, about 0.9 mV at the coil. Motor pulses peaked at about 0.7 V, so they were barely above it. The amplifier's own noise should be about 12 mV peak to peak, so this is external interference (most likely a switch-mode supply or LED driver nearby), not circuit noise.

**What reaches the firmware depends on the capture rate.** The PCM1808's decimation filter passes 0 to 0.454·fs and rejects the stop band by 65 dB.

| Capture rate | Where 26.5 kHz falls | What the ADC delivers |
| --- | --- | --- |
| 24 kHz (512 fs, current board) | Stop band | About −65 dB, folded to **2.5 kHz**, inside the motor band |
| 48 kHz (256 fs) | Transition band (0.552·fs) | Partly attenuated, folded to **21.5 kHz** |

**Why it matters.** The detector thresholds at `k_sigma` × a running noise sigma, after only the 400 Hz high-pass. Anything left of the tone raises sigma, and with it the threshold, so weak pulses are missed. The tone also adds a sub-sample bias to each timestamp, which varies with its phase.

**Goal.** The pulse detector and timestamper should see only 400 Hz to 6 kHz, where the pulse energy is, and a narrow notch should be available for any interferer that folds inside that band. Every rate in §9 of the handoff must still pass.

## Where it sits

The filter replaces the single `Highpass4` call in `MotorTiming::process` (`src/quartz/motor_timing.cpp`) with one cascade. Everything downstream (the `PulseDetector`, `XcorrTimestamper` and `MotorRateFit`) reads the cascade output exactly as it reads the high-pass output today.

```text
LEFT codes (MUX: GP22 HIGH = inductive)
  -> codes_to_float   (clip flag from raw codes, unchanged)
  -> HP4  400 Hz      (existing, always on)
  -> LP8  15 kHz      (new: on at 48 kHz, off at 24 kHz)
  -> notch f0, Q      (new: optional, off by default)
  -> PulseDetector -> XcorrTimestamper -> MotorRateFit
```

- **Motor mode only.** LCD (RIGHT) and fork (`ToneTiming` on LEFT) keep their own high-passes. The fork tracker already demodulates a narrow band, so a tone 20 kHz away cannot reach it.
- **The raw codes still go to the detector** for the clip check. The filter must not hide clipping.
- **The mechanical DSP graph is not involved.** The quartz engine reads the raw LEFT/RIGHT codes of the DMA block, as `dsp_pipeline_nodes()` shows (`quartz` reads `input`).

## Filter design

| Stage | Type | Corner | Sections | When |
| --- | --- | --- | --- | --- |
| HP4 | Butterworth high-pass, order 4 | 400 Hz | 2 | Always (existing) |
| LP8 | Butterworth low-pass, order 8 | 15 kHz (0.3125·fs) | 4 | Default **on at 48 kHz**, **off at 24 kHz** |
| Notch | 2nd-order IIR notch (`scipy.signal.iirnotch`) | f0, Q | 1 | Default off; user-set for an in-band interferer |

**Why these choices.** A 4th-order low-pass at 6 to 10 kHz also removes the tone, but on the §9 vectors it roughly doubled per-pulse jitter, because the leading edge carries the timing information and is faster than one sample. An 8th-order low-pass at 15 kHz keeps the edge and still takes the 21.5 kHz alias down by 97 dB. At 24 kHz the PCM1808's decimation filter is already the anti-alias filter (passband 10.9 kHz), and a digital low-pass there only added jitter. So LP8 is off at that rate.

**LP8 response at fs = 48 kHz**

| Frequency | 10 kHz | 12 kHz | 14 kHz | 15 kHz | 16 kHz | 18 kHz | 19 kHz | 20 kHz | 21.5 kHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Gain (dB) | 0.00 | −0.01 | −0.45 | −3.01 | −10.6 | −33.2 | −47.1 | −63.5 | −97.1 |

Group delay is 1.71 samples (35.7 µs) up to 2 kHz and 3.0 samples at 10 kHz. It is fixed and the same for every pulse, so it cancels out of every rate (handoff rule 4). The largest pole radius is 0.833, so float32 DF1 is comfortably stable.

**LP8 coefficients at fs = 48 kHz**, from `scipy.signal.butter(8, 15000, 'low', fs=48000, output='sos')`. The order is `{b0, b1, b2, a1, a2}` in scipy sign convention (CMSIS DF1 takes `-a1, -a2`), and the gain is folded into section 1, as in `design_butterworth_highpass4`:

```text
{3.794928518253966e-02, 7.589857036507931e-02, 3.794928518253966e-02, 4.015297435617977e-01, 4.924778446830736e-02},
{1.000000000000000e+00, 2.000000000000000e+00, 1.000000000000000e+00, 4.328562905087460e-01, 1.311079965849945e-01},
{1.000000000000000e+00, 2.000000000000000e+00, 1.000000000000000e+00, 5.057668649158772e-01, 3.216325091214368e-01},
{1.000000000000000e+00, 2.000000000000000e+00, 1.000000000000000e+00, 6.484841164395344e-01, 6.945706597009513e-01},
```

**Design function.** Add `design_butterworth_lowpass8(fs, fc)` next to the high-pass design.

- It uses the same analog prototype, but for order 8: poles at `exp(iπ(2k+9)/16)`, k = 0..7.
- Apply the low-pass transform `s -> s/ωc` with the same pre-warp, `ωc = 2·fs·tan(π·fc/fs)`.
- In the bilinear transform all eight zeros map to z = −1, and the gain is unity at DC.
- Pair the sections as scipy's `zpk2sos` does: the pair nearest the unit circle goes last.
- It must match scipy to 1e-12, coefficient by coefficient, as the high-pass test already requires.
- For 24 kHz it returns the 7.5 kHz design. That design is only used if a user turns LP8 on at that rate.

**Notch.** `iirnotch(f0, Q, fs)`:

```text
w0 = 2π·f0/fs,   bw = w0/Q,   g = 1/(1 + tan(bw/2))
b = g·{1, −2cos(w0), 1},   a = {1, −2g·cos(w0), 2g − 1}
```

Its −3 dB width is f0/Q (default Q = 20, so 125 Hz at 2.5 kHz). Its settling time constant is Q/(π·f0) (2.5 ms at 2.5 kHz, Q 20).

## Implementation rules

**Code shape** (in `quartz_dsp.h/.cpp`, following `Highpass4`):

- Generalise `Highpass4` into a `MotorFilter` that owns one `arm_biquad_casd_df1_inst_f32` with up to 7 stages: HP4 (2) + LP8 (4) + notch (1). `numStages` is set at configure time from what is enabled. Like `Highpass4`, it is non-copyable and non-movable, because the CMSIS instance points into its arrays.
- Design in double (scipy sign convention, kept in `sections()` for tests). Store the CMSIS coefficients as float `{b0, b1, b2, −a1, −a2}` per stage. Per-sample work stays float32 on `arm_biquad_cascade_df1_f32`, as the precision policy in `quartz_dsp.h` requires.
- `MotorTiming` keeps a `MotorFilter` in place of `hpf_`. `configure(fs, cfg)` designs it, `reset()` zeroes the state, and `process()` calls it in the same spot as `hpf_.process` today.

**Settle period.** After `configure` or `reset`, or after any change to a filter parameter, the `PulseDetector` takes no detections and adds nothing to its noise sigma for `settle = max(50 ms, 10·Q/(π·f0))` samples. The second term applies only when the notch is on. The sigma seed (the median of eight 10 ms sub-blocks) starts after the settle period. Without it, the notch's start-up ringing produced one false pulse per record on the reference vectors.

**Parameters** (engine `Params`, exposed exactly like `kSigma` on the CLI, HID `patchState.quartz` and `getQuartz`):

| HID key / CLI key | Default | Range | Meaning |
| --- | --- | --- | --- |
| `lpfHz` / `lpf_hz` | Rate default: 15000 at 48 kHz, 0 at 24 kHz | 0, or 4000 .. 0.35·fs | LP8 corner. 0 = off |
| `notchHz` / `notch_hz` | 0 | 0, or 450 .. 0.45·fs | Notch centre. 0 = off |
| `notchQ` / `notch_q` | 20 | 5 .. 50 | Notch Q |

- **`lpfHz` follows the pattern of `tsMethod`.** It is a `std::optional` user override; while unset, the rate default applies. Writing the value already in effect is a no-op, so echoing `getState` back does not pin the default.
- **Out-of-range values** are rejected with `badParam`, for example `quartz.lpfHz must be 0 or 4000..16800` (the upper limit is computed at the current rate).
- **Rate changes.** If the capture rate changes and an override is now out of range, fall back to the rate default and report the effective value.
- **Restart.** A change to any of the three in motor mode calls `restart_measurement()`, as `kSigma` does.
- **Reporting.** `DspQuartz` reports the effective `lpfHz`, `notchHz` and `notchQ`.

**Unchanged.**

- The clip flag: `codes_to_float` reads the raw codes before filtering.
- The fork and LCD pipelines, the mechanical DSP graph and the USB stream.
- `kMotorHighpassHz` (400 Hz).
- The xcorr window (−0.2 to +0.3 ms). The template is built from filtered pulses, so it already includes the filter's shape.

**Cost.** At 48 kHz, 7 stages amount to 336 k biquad-samples per second, which should be about 2 % of one 150 MHz core. Confirm with `getTiming` (`quartzBlockUs`) before and after the change.

## Acceptance tests

**Unit (host, `tests/test_quartz_units.cpp`)**

1. `design_butterworth_lowpass8` matches scipy coefficient by coefficient to 1e-12 at (48 kHz, 15 kHz) and (24 kHz, 7.5 kHz).
2. The notch design matches `iirnotch` to 1e-12 at (24 kHz, 2.5 kHz, Q 20) and (48 kHz, 21.5 kHz, Q 20).
3. `MotorFilter` sine response at 48 kHz, defaults:
   - 1 kHz and 10 kHz within ±0.05 dB;
   - 15 kHz at −3.0 ±0.1 dB;
   - 21.5 kHz below −90 dB;
   - with the notch at f0, below −40 dB.
4. The settle period suppresses detections in the first `settle` samples, and the sigma seed excludes them.

**Regression: §9 motor vectors, unchanged pass criteria**

- At 48 kHz with defaults (LP8 on).
- At 24 kHz with defaults (LP8 off), using the vectors from `scripts/decimate_vectors.py`. These results must equal the current firmware's.

**Interference: new vectors.** Add a sine at 20 × the vector's noise sigma (about 200 k codes) to each §9 motor vector. All §9 criteria must pass.

- 48 kHz: 21.5 kHz tone, defaults. This is the 26.5 kHz interferer as it folds at 48 kHz.
- 24 kHz: 2.5 kHz tone, `notchHz` 2500, Q 20. This is the same interferer as it folds at 24 kHz, if it got past the ADC.

Save these as new WAV + JSON vectors next to the existing ones.

**Reference results.** These come from the handoff's Python reference (`timing_ref.py`) with the filter added. They are not firmware results, and each is one noise realisation. Per-pulse xcorr jitter is in µs; rates are in s/day.

| Vector (48 kHz) | §9 pass if | No filter, clean | LP8, clean | No filter + 21.5 kHz tone | LP8 + 21.5 kHz tone |
| --- | --- | --- | --- | --- | --- |
| ind\_pulses\_20uV | 3 found; jitter ≤ 4 | 2.60 | 0.66 | **0 of 3 found** | 0.66 |
| ind\_pulses\_100uV | jitter ≤ 0.5 | 0.25 | 0.31 | **0 found** | 0.31 |
| ind\_pulses\_1mV | jitter ≤ 0.1 | 0.010 | 0.021 | **0.75 (fails)** | 0.021 |
| ind\_pulses\_2p5mV\_clipping | clip flag set | 0.023 | 0.015 | 0.38 | 0.015 |
| ind\_duty\_sweep | 12 found; jitter ≤ 0.6 | 0.29 | 0.39 | **0 found** | 0.39 |
| ind\_rate\_no\_inhibition | −0.432 ±0.01 | −0.4315 | −0.4314 | **0 found** | −0.4314 |
| ind\_inhibition\_10s | raw +1.2096 ±0.01; corrected +0.1549 ±0.02 | +1.2119 / +0.1570 | +1.2113 / +0.1568 | **0 found** | +1.2113 / +0.1568 |
| ind\_inhibition\_60s | raw +0.9031 ±0.01; corrected +0.2000 ±0.02 | +0.9022 / +0.2059 | +0.9023 / +0.2018 | **0 found** | +0.9023 / +0.2018 |
| ind\_step\_20s | +0.5 ±0.01 | +0.4977 | +0.4985 | **0 found** | +0.4985 |

**At 24 kHz,** with the 2.5 kHz tone, the notch (Q 10 and Q 30 tried) and a 50 ms settle, the 20 µV, 100 µV, duty-sweep, no-inhibition, 10 s inhibition and 20 s step vectors were tested.

- Every one found the right pulse count and met its §9 rate tolerance.
- Per-pulse jitter matched the 24 kHz figures without the tone. Those already exceed some 48 kHz jitter limits (100 µV: 0.57–0.65 µs against 0.5), as `quartz_engine.h` notes for this rate.
- Without the notch, the tone hid every pulse below 1 mV.
- Q 20 and the remaining vectors are left for the firmware test.

**On the bench**, with the head over a 1 Hz quartz watch and the 26.5 kHz source present:

1. Compare `getQuartz` noise sigma and per-pulse SNR (`getQuartzPulses`) with `lpfHz` at 0 and at its default.
2. Expect sigma to drop to roughly the clean level, and every pulse to be found over a 60 s gate.
3. Then repeat at 24 kHz. If sigma is already clean there, the ADC is doing the job, and LP8 stays off.

## Open points

- **Which capture rate the board runs.** `quartz_engine.h` says the current board is strapped for 512 fs (24 kHz). At that rate the PCM1808 should already reject 26.5 kHz by about 65 dB. If the bench still shows the problem at 24 kHz, check the stop-band edge in TI SLES177 and look for the 2.5 kHz alias with the `spectrum` block, with the MUX on the coil.
- **Fix the source too.** Find the interferer on the bench, and consider the head-board capacitor change (C2 820 pF, C4 1.5 nF), which takes about 15 dB off 26.5 kHz before the ADC.
