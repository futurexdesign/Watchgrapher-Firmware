#!/usr/bin/env python3
"""Adds a steady interfering tone to the motor vectors, for the quartz tests.

The bench showed a 26.5 kHz interferer on the inductive pickup (quartz
pickup filter spec). The PCM1808 delivers it folded: 21.5 kHz at fs = 48 kHz,
2.5 kHz at fs = 24 kHz if it gets past the decimation filter.
    LEFT += MULT * sigma * sin(2*pi*TONE_HZ*t + 0.3)

sigma is the vector's own robust noise sigma after the 400 Hz high-pass
(1.4826 * MAD). Every motor vector (ind_* with pulse events) of SRC_DIR is
copied to DST_DIR with the interference on LEFT. With --notch the truth JSON
gets "test_notch_hz" / "test_notch_q": the vector test then runs the motor
front end with that notch, as a user would set notchHz. Codes are clipped to
24 bits (a tone MULT of 200 fits the 1 mV vector, the tightest at about 230
sigmas).

Usage:
  interference_vectors.py SRC DST tone TONE_HZ MULT [--notch HZ [Q]]
Prints the number of vectors written. Needs numpy and scipy. Used by
tests/build_quartz_tests.sh.
"""
import json
import os
import sys
import wave

import numpy as np
from scipy import signal

def read_wav24(path):
    with wave.open(path) as w:
        ch, rate, n = w.getnchannels(), w.getframerate(), w.getnframes()
        raw = np.frombuffer(w.readframes(n), dtype=np.uint8).reshape(-1, 3)
    v = (raw[:, 0].astype(np.int32) | (raw[:, 1].astype(np.int32) << 8)
         | (raw[:, 2].astype(np.int32) << 16))
    v = np.where(v >= 1 << 23, v - (1 << 24), v)
    return v.reshape(-1, ch).astype(np.float64), rate


def write_wav24(path, frames, rate):
    y = np.clip(np.rint(frames), -(1 << 23), (1 << 23) - 1)
    y = y.astype(np.int32).reshape(-1)
    b = np.stack([y & 0xFF, (y >> 8) & 0xFF, (y >> 16) & 0xFF], axis=1)
    with wave.open(path, "wb") as w:
        w.setnchannels(frames.shape[1])
        w.setsampwidth(3)
        w.setframerate(rate)
        w.writeframes(b.astype(np.uint8).tobytes())


def highpass(x, rate):
    return signal.sosfilt(
        signal.butter(4, 400, "high", fs=rate, output="sos"), x)


def main():
    args = sys.argv[1:]
    if len(args) < 5 or args[2] != "tone":
        sys.exit(__doc__)
    src, dst = args[0], args[1]
    notch_hz, notch_q = 0.0, 20.0
    tone_hz, mult = float(args[3]), float(args[4])
    if len(args) > 5 and args[5] == "--notch":
        notch_hz = float(args[6])
        notch_q = float(args[7]) if len(args) > 7 else 20.0
    os.makedirs(dst, exist_ok=True)
    with open(os.path.join(src, "manifest.json")) as f:
        manifest = json.load(f)
    kept = []
    for item in manifest:
        with open(os.path.join(src, item["truth"])) as f:
            truth = json.load(f)
        if not item["file"].startswith("ind_") or not truth.get("events"):
            continue
        frames, rate = read_wav24(os.path.join(src, item["file"]))
        hp = highpass(frames[:, 0], rate)
        sigma = 1.4826 * np.median(np.abs(hp - np.median(hp)))
        n = frames.shape[0]
        t = np.arange(n) / rate
        frames[:, 0] += mult * sigma * np.sin(2 * np.pi * tone_hz * t + 0.3)
        truth["interference"] = {"tone_hz": tone_hz, "sigmas_peak": mult,
                                 "sigma_codes": float(sigma)}
        write_wav24(os.path.join(dst, item["file"]), frames, rate)
        if notch_hz > 0:
            truth["test_notch_hz"] = notch_hz
            truth["test_notch_q"] = notch_q
        with open(os.path.join(dst, item["truth"]), "w") as f:
            json.dump(truth, f)
        kept.append(item)
    with open(os.path.join(dst, "manifest.json"), "w") as f:
        json.dump(kept, f, indent=1)
    print(len(kept))


if __name__ == "__main__":
    main()
