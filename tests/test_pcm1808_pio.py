#!/usr/bin/env python3
"""Simulates the PCM1808 I2S PIO program on a master-mode I2S stream.

The PCM1808 in master mode drives 64 BCK per frame (32 per slot), LRCK low for
the left slot and high for the right, both changing on BCK falling edges, and
the 24-bit sample MSB first from the second BCK of the slot (I2S one-bit
delay), zeros after. This runs scripts/pcm1808_i2s.pio.in instruction by
instruction against that stream and checks that every frame is captured once,
in order, with both channels exact (pcm1808_slot_to_pcm24: word >> 8).

Model: instructions take no time compared with a BCK half period (150 MHz vs
3.072 MHz); `wait` advances to the first half period with the wanted level;
`in pins` samples DOUT in the current (high) half period. The supported
subset is what the program uses: wait gpio, set x, in pins/null, jmp x--.

Regression for the 33-BCK slot overrun that dropped every other frame
(48 kHz measured as 24 kHz) and doubled the right channel.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / "scripts" / "pcm1808_i2s.pio.in"
BCK_PER_SLOT = 32
BCK_PER_FRAME = 2 * BCK_PER_SLOT


def parse(text):
    """Returns (instructions, labels) of the PIO program in text."""
    text = text.split("% c-sdk")[0]
    prog, labels = [], {}
    for raw in text.splitlines():
        line = raw.split(";")[0].strip()
        if not line:
            continue
        if line == ".wrap_target":
            labels["wrap_target"] = len(prog)
        elif line == ".wrap":
            labels["wrap"] = len(prog) - 1
        elif line.startswith("."):
            continue
        elif line.endswith(":"):
            labels[line[:-1].replace("public", "").strip()] = len(prog)
        else:
            prog.append(line.replace(",", " ").split())
    return prog, labels


def sample(frame, slot):
    """24-bit test sample (two's complement, as an unsigned 24-bit field)."""
    v = frame * 1000 + 1 if slot == 0 else -(frame * 1000 + 7)
    return v & 0xFFFFFF


def to_signed24(v):
    return v - (1 << 24) if v & 0x800000 else v


def level(pin, t):
    """BCK / LRCK level in half period t (even = BCK low)."""
    cycle = t // 2
    if pin == "BCK_GPIO":
        return t % 2
    if pin == "LRCK_GPIO":
        return 1 if cycle % BCK_PER_FRAME >= BCK_PER_SLOT else 0
    raise ValueError(pin)


def dout(t):
    cycle = t // 2
    frame, k = divmod(cycle, BCK_PER_FRAME)
    slot, k = divmod(k, BCK_PER_SLOT)
    if 1 <= k <= 24:
        return (sample(frame, slot) >> (24 - k)) & 1
    return 0


def simulate(prog, labels, frames):
    """Runs the program; returns the autopushed words with their times."""
    t, pc, x, isr, count, words = 1, labels["entry_point"], 0, 0, 0, []
    end = frames * BCK_PER_FRAME * 2
    while t < end:
        op = prog[pc]
        nxt = pc + 1
        if op[0] == "wait":
            want, pin = int(op[1]), op[3]
            while level(pin, t) != want:
                t += 1
        elif op[0] == "set" and op[1] == "x":
            x = int(op[2])
        elif op[0] == "in" and op[2] == "1":
            bit = dout(t) if op[1] == "pins" else 0
            isr = ((isr << 1) | bit) & 0xFFFFFFFF
            count += 1
            if count == 32:  # autopush threshold 32
                words.append((t, isr))
                isr, count = 0, 0
        elif op[0] == "jmp" and op[1] == "x--":
            if x != 0:
                nxt = labels[op[2]]
            x = (x - 1) & 0xFFFFFFFF
        else:
            raise ValueError(f"unsupported instruction {op}")
        if pc == labels["wrap"] and nxt == pc + 1:
            nxt = labels["wrap_target"]
        pc = nxt
    return words


def main():
    prog, labels = parse(TEMPLATE.read_text())
    frames = 50
    words = simulate(prog, labels, frames)
    pairs = list(zip(words[0::2], words[1::2]))
    errors = []
    # The program aligns on the first LRCK falling edge, so frame 0 is lost.
    if len(pairs) != frames - 1:
        errors.append(f"{len(pairs)} frames captured from {frames} sent "
                      f"(want {frames - 1})")
    for n, ((tl, left), (_, right)) in enumerate(pairs):
        frame = (tl // 2) // BCK_PER_FRAME
        if frame != n + 1:
            errors.append(f"pair {n} is frame {frame}, want {n + 1}")
            break
        got = (to_signed24(left >> 8), to_signed24(right >> 8))
        want = (to_signed24(sample(frame, 0)), to_signed24(sample(frame, 1)))
        if got != want:
            errors.append(f"frame {frame}: got L/R {got}, want {want}")
            break
    if errors:
        for e in errors:
            print("FAIL:", e)
        return 1
    print(f"OK: {len(pairs)} frames, every frame once, L and R exact")
    return 0


if __name__ == "__main__":
    sys.exit(main())
