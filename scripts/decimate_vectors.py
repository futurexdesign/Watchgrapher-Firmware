#!/usr/bin/env python3
"""Resamples the 48 kHz handoff vectors to 24 kHz for the quartz tests.

The current board's PCM1808 is strapped for 512 fs (24 kHz), so quartz timing
also runs at 24 kHz (quartz_engine.h, kRate24kHz). The handoff vectors
(docs/handoff/vectors) are 48 kHz. This writes a 24 kHz copy of every 48 kHz
vector: a 2:1 polyphase decimation with a Kaiser-window FIR anti-alias filter
(scipy.signal.resample_poly), standing in for the codec's own decimation
filter. Truth JSON files are copied with fs_hz updated; their times are in
seconds, so they need no other change. Vectors at other rates (the 96 kHz
crystal) are skipped, and the manifest lists only what was written.

Usage: decimate_vectors.py SRC_DIR DST_DIR
Needs numpy and scipy. Used by tests/build_quartz_tests.sh.
"""
import json
import os
import sys
import wave

import numpy as np
from scipy.signal import resample_poly

SRC_RATE = 48000
FACTOR = 2


def read_wav24(path):
    """Returns (frames x channels int array, rate) of a 24-bit PCM WAV."""
    with wave.open(path) as w:
        if w.getsampwidth() != 3:
            raise ValueError(f"{path}: not 24-bit")
        ch, rate, n = w.getnchannels(), w.getframerate(), w.getnframes()
        raw = np.frombuffer(w.readframes(n), dtype=np.uint8).reshape(-1, 3)
    v = (raw[:, 0].astype(np.int32) | (raw[:, 1].astype(np.int32) << 8)
         | (raw[:, 2].astype(np.int32) << 16))
    v = np.where(v >= 1 << 23, v - (1 << 24), v)
    return v.reshape(-1, ch), rate


def write_wav24(path, frames, rate):
    """Writes a frames x channels int array as 24-bit PCM."""
    y = np.clip(frames, -(1 << 23), (1 << 23) - 1).astype(np.int32).reshape(-1)
    b = np.stack([y & 0xFF, (y >> 8) & 0xFF, (y >> 16) & 0xFF], axis=1)
    with wave.open(path, "wb") as w:
        w.setnchannels(frames.shape[1])
        w.setsampwidth(3)
        w.setframerate(rate)
        w.writeframes(b.astype(np.uint8).tobytes())


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, dst = sys.argv[1], sys.argv[2]
    os.makedirs(dst, exist_ok=True)
    with open(os.path.join(src, "manifest.json")) as f:
        manifest = json.load(f)
    kept = []
    for item in manifest:
        frames, rate = read_wav24(os.path.join(src, item["file"]))
        if rate != SRC_RATE:
            continue
        y = resample_poly(frames.astype(np.float64), 1, FACTOR, axis=0)
        write_wav24(os.path.join(dst, item["file"]), np.rint(y), rate // FACTOR)
        with open(os.path.join(src, item["truth"])) as f:
            truth = json.load(f)
        if "fs_hz" in truth:
            truth["fs_hz"] = rate // FACTOR
        with open(os.path.join(dst, item["truth"]), "w") as f:
            json.dump(truth, f)
        kept.append(item)
    with open(os.path.join(dst, "manifest.json"), "w") as f:
        json.dump(kept, f, indent=1)
    print(len(kept))


if __name__ == "__main__":
    main()
