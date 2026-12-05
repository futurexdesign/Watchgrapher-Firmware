/**
 * @file test_beat_fit.cpp
 * @brief Host test for the least-squares beat timing fit.
 *
 * Build and run:
 *   c++ -std=c++17 -Iinclude tests/test_beat_fit.cpp
 * src/mechanical/beat_fit.cpp -o /tmp/t && /tmp/t
 */

#include "mechanical/beat_fit.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

namespace {

constexpr double kFs = 24000.0;

/** Deterministic uniform noise in [-1, 1). */
double noise(uint32_t &state) {
  state = state * 1664525u + 1013904223u;
  return static_cast<double>(state >> 8) / 8388608.0 - 1.0;
}

struct Sim {
  uint32_t vph;
  double rate_s_day;    /* true watch rate */
  double be_ms;         /* true beat error */
  double jitter_samp;   /* +- uniform landmark jitter */
  bool quantize;        /* round to whole samples (old resolution) */
  uint32_t drop_every;  /* drop every Nth tick (0 = none) */
  uint32_t spur_every;  /* add a spurious mid-beat event every Nth (0 = none) */
  double seconds;
  double t0;            /* absolute start (samples) */
};

struct Out {
  double rate_s_day;
  double be_ms;
  double jitter_us;
  uint32_t points;
  bool ok;
};

Out run(const Sim &s, double window_s = 8.0) {
  static beat_fit_t f;
  beat_fit_reset(&f);
  const double nominal = kFs * 3600.0 / static_cast<double>(s.vph);
  const double true_half = nominal * (1.0 - s.rate_s_day / 86400.0);
  const double c = 0.5e-3 * s.be_ms * kFs;
  uint32_t rng = 12345u;
  const auto beats = static_cast<uint32_t>(s.seconds * kFs / true_half);
  for (uint32_t k = 0; k < beats; k++) {
    double t = s.t0 + true_half * k + ((k & 1u) ? -c : c) +
               s.jitter_samp * noise(rng);
    if (s.quantize) {
      t = std::floor(t + 0.5);
    }
    if (s.drop_every && k % s.drop_every == s.drop_every - 1u) {
      continue;
    }
    beat_fit_push(&f, t, nominal, window_s * kFs);
    if (s.spur_every && k % s.spur_every == 3u) {
      beat_fit_push(&f, t + 0.45 * true_half, nominal, window_s * kFs);
    }
  }
  beat_fit_result_t r{};
  Out o{};
  o.ok = beat_fit_solve(&f, &r);
  o.rate_s_day = -static_cast<double>(r.half_period_delta) / nominal * 86400.0;
  o.be_ms = r.alt_valid ? 2.0 * std::fabs(r.alt_offset) / kFs * 1000.0 : -1.0;
  o.jitter_us = r.resid_rms / kFs * 1e6;
  o.points = r.points;
  return o;
}

void expect_near(const char *what, double got, double want, double tol) {
  std::printf("  %-16s got %9.4f want %9.4f\n", what, got, want);
  if (std::fabs(got - want) > tol) {
    std::printf("FAIL %s: got %.4f want %.4f (tol %.4f)\n", what, got, want,
                tol);
    assert(false);
  }
}

/** Gaussian noise (sum of 12 uniforms, unit variance). */
double gauss(uint32_t &state) {
  double s = 0.0;
  for (int i = 0; i < 12; i++) {
    s += 0.5 * (noise(state) + 1.0);
  }
  return s - 6.0;
}

/** Rate (s/d) of a half-period {@code p} samples against {@code nominal}. */
double rate_of(double nominal, double p) {
  return (nominal / p - 1.0) * 86400.0;
}

/** Half-period (samples) of a watch running {@code rate} s/d. */
double half_of(double nominal, double rate) {
  return nominal / (1.0 + rate / 86400.0);
}

/** Largest relative difference of two sums records (n compared exactly). */
bool sums_close(const beat_sums_t &a, const beat_sums_t &b, double rel) {
  const double x[] = {a.sk, a.skk, a.ss, a.sks, a.st, a.skt, a.sst};
  const double y[] = {b.sk, b.skk, b.ss, b.sks, b.st, b.skt, b.sst};
  for (int i = 0; i < 7; i++) {
    const double scale =
        std::fmax(1.0, std::fmax(std::fabs(x[i]), std::fabs(y[i])));
    if (std::fabs(x[i] - y[i]) > rel * scale) {
      return false;
    }
  }
  return a.n == b.n;
}

/**
 * Feeds {@code span} with beats from {@code t_start} (absolute samples) for
 * {@code seconds}: block = whole seconds since the start, k from 0 with
 * period {@code half}, optional white jitter and per-segment rate wander.
 *
 * @param span Ring to fill (reset first).
 * @param half Half-period (samples) for the whole run.
 * @param jitter_samp RMS Gaussian landmark jitter (samples).
 * @param be_samp Beat error c (samples): even slots early by c, odd late.
 * @param seed Noise state.
 * @return Number of beats added.
 */
uint32_t fill(beat_span_t *span, double t_start, double seconds, double half,
              double jitter_samp, double be_samp, uint32_t seed) {
  beat_span_reset(span);
  uint32_t rng = seed;
  uint32_t n = 0;
  for (int32_t k = 0;; k++) {
    const double t_nom = t_start + half * k;
    if (t_nom - t_start > seconds * kFs) {
      break;
    }
    const double t =
        t_nom + ((k & 1) ? -be_samp : be_samp) + jitter_samp * gauss(rng);
    beat_span_add(span, static_cast<int32_t>((t - t_start) / kFs), k, t);
    n++;
  }
  return n;
}

} // namespace

int main() {
  /* Clean, sub-sample timestamps: exact recovery. */
  {
    Out o = run({28800, 12.5, 0.8, 0.0, false, 0, 0, 10.0, 1000.0});
    assert(o.ok);
    expect_near("clean rate", o.rate_s_day, 12.5, 0.05);
    expect_near("clean be", o.be_ms, 0.8, 0.005);
  }

  /*
   * Whole-sample timestamps (what the old median estimator saw). One sample
   * on a 28,800 A/h period at 24 kHz is ~14 s/d; the fit must do far better.
   */
  for (double rate : {-37.0, -3.2, 0.0, 4.4, 21.7}) {
    Out o = run({28800, rate, 0.4, 0.0, true, 0, 0, 10.0, 7.0});
    assert(o.ok);
    expect_near("quantized rate", o.rate_s_day, rate, 0.5);
    expect_near("quantized be", o.be_ms, 0.4, 0.05);
  }

  /* +-0.5 ms uniform landmark jitter, several beat rates. */
  for (uint32_t vph : {18000u, 21600u, 28800u, 36000u}) {
    Out o = run({vph, -8.0, 1.5, 0.0005 * kFs, true, 0, 0, 12.0, 0.0});
    assert(o.ok);
    /* ~0.29 ms RMS over 40..80 ticks: sigma ~1.7 s/d at 18,000 A/h. */
    expect_near("jitter rate", o.rate_s_day, -8.0, 5.0);
    expect_near("jitter be", o.be_ms, 1.5, 0.15);
  }

  /* Missed ticks and spurious mid-beat detections. */
  {
    Out o = run({28800, 5.0, 0.6, 0.0, true, 7, 5, 10.0, 0.0});
    assert(o.ok);
    expect_near("dropouts rate", o.rate_s_day, 5.0, 0.5);
    expect_near("dropouts be", o.be_ms, 0.6, 0.05);
  }

  /* Large absolute timestamps (hours of streaming) keep sub-sample math. */
  {
    Out o = run({28800, 2.0, 0.3, 0.0, false, 0, 0, 10.0, 24000.0 * 3600 * 9});
    assert(o.ok);
    expect_near("late rate", o.rate_s_day, 2.0, 0.05);
    expect_near("late be", o.be_ms, 0.3, 0.005);
  }

  /* beat_fit_span: newest minus oldest point, also after the window slides. */
  {
    beat_fit_t f;
    beat_fit_reset(&f);
    const double half = kFs * 3600.0 / 28800.0;
    if (beat_fit_span(&f) != 0.0) {
      std::printf("FAIL span of an empty fit\n");
      assert(false);
    }
    for (int i = 0; i < 40; i++) {
      (void)beat_fit_push(&f, 1000.0 + i * half, half, 2.0 * kFs, nullptr);
    }
    expect_near("span after slide (s)", beat_fit_span(&f) / kFs, 2.0, 0.126);
  }

  /* Long run: window slides and rebases many times. */
  {
    Out o = run({36000, -15.0, 0.5, 0.0, false, 0, 0, 600.0, 0.0}, 6.0);
    assert(o.ok);
    expect_near("long rate", o.rate_s_day, -15.0, 0.05);
    assert(o.points <= static_cast<uint32_t>(6.0 * 10.0) + 1u);
  }

  /* Too few points. */
  {
    Out o = run({28800, 0.0, 0.0, 0.0, false, 0, 0, 0.5, 0.0});
    assert(!o.ok);
  }

  /* Single parity only (every other tick missed): rate still valid. */
  {
    Out o = run({28800, 6.0, 1.0, 0.0, true, 2, 0, 10.0, 0.0});
    assert(o.ok);
    expect_near("one-parity rate", o.rate_s_day, 6.0, 0.5);
    assert(o.be_ms < 0.0);
  }

  /*
   * Per-point report: grid-absolute k and raw residual vs the nominal grid,
   * stable while the window slides; a fast watch gives decreasing u; a
   * rejected point still reports its off-grid miss.
   */
  {
    static beat_fit_t f;
    beat_fit_reset(&f);
    const double nominal = kFs * 3600.0 / 28800.0;
    const double rate = 20.0; /* s/d, gaining */
    const double true_half = nominal * (1.0 - rate / 86400.0);
    const double t0 = 5000.0;
    beat_fit_point_t pt{};
    for (int32_t k = 0; k < 400; k++) {
      const double t = t0 + true_half * k;
      auto r = beat_fit_push(&f, t, nominal, 2.0 * kFs, &pt);
      assert(r == (k == 0 ? BEAT_FIT_STARTED : BEAT_FIT_ACCEPTED));
      assert(pt.valid && pt.k == k);
      assert(std::fabs(pt.u - (t - t0 - k * nominal)) < 1e-6);
      assert(std::fabs(pt.nominal - nominal) < 1e-12);
    }
    /* Window slid (400 > 2 s of beats): many rebases, k still absolute. */
    assert(f.n < 400u);
    assert(pt.u < 0.0); /* gaining watch: ticks early, u falls */
    expect_near("chart slope us/beat", pt.u / 399.0 / kFs * 1e6,
                -rate / 86400.0 * nominal / kFs * 1e6, 1e-6);

    /* Off-grid point (0.45 beat late): rejected, k = nearest slot. */
    const double tl = t0 + true_half * 399 + 1.45 * true_half;
    auto r = beat_fit_push(&f, tl, nominal, 2.0 * kFs, &pt);
    assert(r == BEAT_FIT_REJECTED);
    assert(pt.valid && pt.k == 400);
    assert(pt.u > 0.0);
    /* Gap longer than max restarts the grid: k and u restart at 0. */
    r = beat_fit_push(&f, tl + 100.0 * nominal, nominal, 2.0 * kFs, &pt);
    assert(r == BEAT_FIT_STARTED && pt.k == 0 && pt.u == 0.0);
  }

  /*
   * beat_fit_shift_points: a fit fed unlock times and then shifted by a
   * per-side offset matches a fit fed the shifted times from the start, also
   * after the window has slid (odd k_base) and with a gain-induced rate.
   */
  {
    static beat_fit_t a, b;
    beat_fit_reset(&a);
    beat_fit_reset(&b);
    const double nominal = kFs * 3600.0 / 21600.0;
    const double true_half = nominal * (1.0 - 12.0 / 86400.0);
    const double off_even = 40.0, off_odd = 52.5; /* samples */
    int32_t k = 0;
    while (k < 300 || (a.k_base & 1) == 0) { /* slid, odd k_base */
      const double t = 9000.0 + true_half * k;
      beat_fit_push(&a, t, nominal, 4.0 * kFs);
      beat_fit_push(&b, t + ((k & 1) ? off_odd : off_even), nominal, 4.0 * kFs);
      k++;
    }
    assert((a.k_base & 1) != 0);
    beat_fit_shift_points(&a, off_even, off_odd);
    assert(a.u[a.head] == 0.f && a.k[a.head] == 0);
    beat_fit_result_t ra{}, rb{};
    assert(beat_fit_solve(&a, &ra) && beat_fit_solve(&b, &rb));
    expect_near("shift half period", ra.half_period, rb.half_period, 1e-3);
    expect_near("shift offset c", ra.alt_offset, rb.alt_offset, 1e-3);
    expect_near("shift last_t", a.last_t, b.last_t, 1e-6);
    expect_near("shift grid origin", a.grid_origin + 0.0, b.grid_origin, 1e-6);
    /* The next point on the shifted base is accepted on the same slot. */
    const double t_next = 9000.0 + true_half * k + (k & 1 ? off_odd : off_even);
    beat_fit_point_t pa{}, pb{};
    assert(beat_fit_push(&a, t_next, nominal, 4.0 * kFs, &pa) ==
           BEAT_FIT_ACCEPTED);
    assert(beat_fit_push(&b, t_next, nominal, 4.0 * kFs, &pb) ==
           BEAT_FIT_ACCEPTED);
    assert(pa.k == pb.k);
    expect_near("shift next u", pa.u, pb.u, 1e-6);
  }

  /*
   * Block sums: the exact solve of the sums equals the fit over the same
   * points (no outliers), for a rate, a beat error and landmark jitter.
   */
  {
    static beat_fit_t f;
    beat_fit_reset(&f);
    const double nominal = kFs * 3600.0 / 21600.0;
    const double half = half_of(nominal, -9.0);
    const double c = 0.3e-3 * kFs;
    beat_sums_t sums;
    beat_sums_clear(&sums);
    uint32_t rng = 99u;
    const double t0 = 7000.0;
    for (int32_t k = 0; k < 48; k++) { /* 8 s at 6 beats/s, window 10 s */
      const double t = t0 + half * k + ((k & 1) ? -c : c) + 8.0 * gauss(rng);
      assert(beat_fit_push(&f, t, nominal, 10.0 * kFs) != BEAT_FIT_REJECTED);
      beat_sums_add(&sums, k, (k & 1) ? -1 : 1, t - t0);
    }
    beat_fit_result_t rf{};
    beat_sums_result_t rs{};
    assert(beat_fit_solve(&f, &rf) && beat_sums_solve(sums, &rs));
    assert(rf.points == rs.points && rf.alt_valid && rs.alt_valid);
    expect_near("sums half period", rs.half_period, rf.half_period, 1e-3);
    expect_near("sums offset c", rs.alt_offset,
                static_cast<double>(rf.alt_offset), 1e-3);
  }

  /* Sums: too few beats, one parity (c not solved), confounded k. */
  {
    beat_sums_t s;
    beat_sums_result_t r{};
    beat_sums_clear(&s);
    assert(!beat_sums_solve(s, &r));
    beat_sums_add(&s, 0, 1, 0.0);
    assert(!beat_sums_solve(s, &r)); /* one beat */
    beat_sums_clear(&s);
    for (int32_t k = 0; k < 20; k += 2) {
      beat_sums_add(&s, k, 1, 100.0 * k + 3.0); /* even slots only */
    }
    assert(beat_sums_solve(s, &r) && !r.alt_valid);
    expect_near("one-parity P", r.half_period, 100.0, 1e-9);
    beat_sums_clear(&s);
    for (int32_t k = 0; k < 20; k++) {
      beat_sums_add(&s, 5, 1, 100.0 * k); /* all k equal: no slope */
    }
    assert(!beat_sums_solve(s, &r));
  }

  /* Rebase and merge are exact algebra; side shifts match shifted times. */
  {
    beat_sums_t a, b, direct, merged;
    beat_sums_clear(&a);
    beat_sums_clear(&b);
    beat_sums_clear(&direct);
    beat_sums_clear(&merged);
    const double half = 3000.0;
    for (int32_t k = 0; k < 30; k++) {
      const double t = 500.0 + half * k + ((k & 1) ? -17.0 : 17.0);
      beat_sums_add(k < 11 ? &a : &b, k, (k & 1) ? -1 : 1, t);
      beat_sums_add(&direct, k, (k & 1) ? -1 : 1, t);
    }
    merged = a;
    beat_sums_merge(&merged, b);
    assert(sums_close(merged, direct, 1e-12));

    beat_sums_t moved;
    beat_sums_clear(&moved);
    for (int32_t k = 0; k < 30; k++) {
      const double t = 500.0 + half * k + ((k & 1) ? -17.0 : 17.0);
      beat_sums_add(&moved, k - 12, (k & 1) ? -1 : 1, t - 4321.5);
    }
    beat_sums_t rebased = direct;
    beat_sums_rebase(&rebased, 12, 4321.5);
    assert(sums_close(rebased, moved, 1e-12));

    beat_sums_t shifted;
    beat_sums_clear(&shifted);
    for (int32_t k = 0; k < 30; k++) {
      const double t =
          500.0 + half * k + ((k & 1) ? -17.0 : 17.0) + ((k & 1) ? 52.5 : 40.0);
      beat_sums_add(&shifted, k, (k & 1) ? -1 : 1, t);
    }
    beat_sums_t viashift = direct;
    beat_sums_shift_sides(&viashift, 40.0, 52.5);
    assert(sums_close(viashift, shifted, 1e-12));
  }

  /*
   * Span rate: exact on noiseless beats from a late absolute time (9 h of
   * streaming), through several re-references (more than 4096 beats), a
   * stretch long enough that old blocks fall out of the ring.
   */
  {
    static beat_span_t span;
    const double nominal = kFs * 3600.0 / 28800.0;
    const double half = half_of(nominal, 13.37);
    const double t0 = kFs * 3600.0 * 9.0;
    const uint32_t n = fill(&span, t0, 1500.0, half, 0.0, 0.2e-3 * kFs, 1u);
    assert(n > 8000u && span.k0 > 0); /* re-referenced at least once */
    for (uint32_t blocks : {5u, 10u, 30u, 60u}) {
      beat_sums_t sum;
      beat_sums_result_t r{};
      assert(beat_span_sum(&span, blocks, &sum) && beat_sums_solve(sum, &r));
      expect_near("span rate (late, long)", rate_of(nominal, r.half_period),
                  13.37, 1e-4);
      expect_near("span be (ms)", 2.0 * std::fabs(r.alt_offset) / kFs * 1000.0,
                  0.4, 1e-4);
      /* 8 beats/s: the span holds blocks..blocks+1 s of beats. */
      assert(r.points >= blocks * 8u && r.points <= (blocks + 1u) * 8u);
    }
  }

  /* Span ring: empty blocks, a late beat, a gap beyond the ring, discard. */
  {
    static beat_span_t span;
    beat_span_reset(&span);
    beat_sums_t sum;
    assert(!beat_span_sum(&span, 10, &sum));
    beat_span_add(&span, 0, 0, 100.0);
    beat_span_add(&span, 3, 1, 200.0); /* blocks 1, 2 stay empty */
    beat_span_add(&span, 2, 2, 300.0); /* late: joins the newest, block 3 */
    assert(span.first == 0 && span.last == 3);
    assert(span.blocks[0].n == 1 && span.blocks[1].n == 0 &&
           span.blocks[2].n == 0 && span.blocks[3].n == 2);
    assert(beat_span_sum(&span, 1, &sum) && sum.n == 2u); /* block 2..3 */
    assert(beat_span_sum(&span, 3, &sum) && sum.n == 3u);
    beat_span_discard_through(&span, 1);
    assert(span.first == 2 && beat_span_sum(&span, 60, &sum) && sum.n == 2u);
    beat_span_discard_through(&span, 0); /* nothing that old */
    assert(span.first == 2);
    /* A gap longer than the ring clears it. */
    beat_span_add(&span, 500, 4, 400.0);
    assert(span.first == 500 && span.last == 500 &&
           beat_span_sum(&span, 60, &sum) && sum.n == 1u);
    /* The ring keeps the newest kBeatSpanBlockCap blocks. */
    for (int32_t b = 501; b < 700; b++) {
      beat_span_add(&span, b, b, 1000.0 * b);
    }
    assert(span.last - span.first + 1 ==
           static_cast<int32_t>(kBeatSpanBlockCap));
    assert(beat_span_sum(&span, 60, &sum) && sum.n == kBeatSpanBlockCap);
    /* Discarding the newest block empties the ring. */
    beat_span_discard_through(&span, span.last);
    assert(!span.started && !beat_span_sum(&span, 10, &sum));
  }

  /* The side shift moves the span's beats like it moves the fit's points. */
  {
    static beat_span_t a, b;
    const double nominal = kFs * 3600.0 / 21600.0;
    const double half = half_of(nominal, 4.0);
    fill(&a, 1000.0, 30.0, half, 3.0, 0.0, 5u);
    beat_span_reset(&b);
    uint32_t rng = 5u;
    for (int32_t k = 0;; k++) { /* same beats, on the shifted time base */
      const double t_nom = 1000.0 + half * k;
      if (t_nom - 1000.0 > 30.0 * kFs) {
        break;
      }
      const double t = t_nom + 3.0 * gauss(rng) + ((k & 1) ? 52.5 : 40.0);
      beat_span_add(&b, static_cast<int32_t>((t_nom - 1000.0) / kFs), k, t);
    }
    beat_span_shift_sides(&a, 40.0, 52.5);
    beat_sums_t sa, sb;
    beat_sums_result_t ra{}, rb{};
    assert(beat_span_sum(&a, 20, &sa) && beat_span_sum(&b, 20, &sb));
    assert(beat_sums_solve(sa, &ra) && beat_sums_solve(sb, &rb));
    assert(ra.points == rb.points);
    expect_near("shifted span P", ra.half_period, rb.half_period, 1e-6);
    expect_near("shifted span c", ra.alt_offset, rb.alt_offset, 1e-6);
  }

  /* Windows: counts and the non-overlapping subset for several spans. */
  {
    static beat_span_t span;
    const double nominal = kFs * 3600.0 / 21600.0;
    const double half = half_of(nominal, 2.0);
    fill(&span, 0.0, 70.5, half, 0.0, 0.0,
         1u); /* last block 70, newest complete 69 */
    beat_span_window_t w[kBeatSpanMaxWindows];
    struct Case {
      uint32_t blocks, windows, independent;
    };
    for (const Case &c :
         {Case{5, 0, 0}, Case{9, 0, 0}, Case{10, 1, 1}, Case{14, 1, 1},
          Case{15, 2, 1}, Case{20, 3, 2}, Case{30, 5, 3}, Case{60, 11, 6}}) {
      const uint32_t n =
          beat_span_windows(&span, c.blocks, 20u, w, kBeatSpanMaxWindows);
      uint32_t ind = 0;
      for (uint32_t i = 0; i < n; i++) {
        ind += w[i].independent ? 1u : 0u;
        expect_near("window rate", rate_of(nominal, w[i].half_period), 2.0,
                    1e-6);
      }
      if (n != c.windows || ind != c.independent) {
        std::printf("FAIL windows for %u blocks: %u/%u want %u/%u\n", c.blocks,
                    n, ind, c.windows, c.independent);
        assert(false);
      }
    }
    /* A window with too few beats is skipped (min_beats above what it holds).
     */
    assert(beat_span_windows(&span, 20, 1000u, w, kBeatSpanMaxWindows) == 0u);
  }

  /* Window statistics: standard error of the independent ones, percentiles. */
  {
    const double rate[] = {10.0, 11.0, 12.0, 13.0, 14.0};
    const bool ind[] = {true, false, true, false, true};
    beat_span_stats_t st;
    beat_span_rate_stats(rate, ind, 5, &st);
    assert(st.windows == 5 && st.independent == 3);
    assert(st.uncertainty_valid && st.spread_valid);
    /* values 10, 12, 14: sd 2, standard error 2 / sqrt(3). */
    expect_near("stats uncertainty", st.uncertainty, 2.0 / std::sqrt(3.0),
                1e-12);
    expect_near("stats p5", st.p5, 10.2, 1e-12);   /* pos 0.2 */
    expect_near("stats p95", st.p95, 13.8, 1e-12); /* pos 3.8 */
    const bool one[] = {true, false};
    beat_span_rate_stats(rate, one, 2, &st);
    assert(!st.uncertainty_valid && st.spread_valid && st.independent == 1);
    beat_span_rate_stats(rate, one, 1, &st);
    assert(!st.uncertainty_valid && !st.spread_valid);
  }

  /*
   * Slow drift: the span fit reads the rate at the middle of the span (exact
   * for a linear drift), within 0.05 s/d. 10 -> 14 s/d over 60 s.
   */
  {
    static beat_span_t span;
    const double nominal = kFs * 3600.0 / 21600.0;
    beat_span_reset(&span);
    double t = 2000.0;
    const double t_start = t;
    for (int32_t k = 0; t - t_start < 60.0 * kFs; k++) {
      beat_span_add(&span, static_cast<int32_t>((t - t_start) / kFs), k, t);
      const double r = 10.0 + 4.0 * (t - t_start) / (60.0 * kFs);
      t += half_of(nominal, r);
    }
    for (uint32_t blocks : {10u, 20u, 40u}) {
      beat_sums_t sum;
      beat_sums_result_t r{};
      assert(beat_span_sum(&span, blocks, &sum) && beat_sums_solve(sum, &r));
      /* Span: blocks complete + the open one, ending at the last beat. */
      const double t_mid =
          (static_cast<double>(span.last - static_cast<int32_t>(blocks)) +
           (t - t_start) / kFs) *
          0.5;
      expect_near("drift span rate", rate_of(nominal, r.half_period),
                  10.0 + 4.0 * t_mid / 60.0, 0.05);
    }
  }

  /*
   * Uncertainty coverage. The watch rate wanders by +-1 s/d (independent per
   * 5 s) about 7.3 s/d, with 100 us of landmark jitter, 28,800 A/h. Over many
   * seeds the span fit of a 60 s span (6 non-overlapping windows) should lie
   * within the reported uncertainty of the underlying 7.3 s/d about two times
   * in three. A constant-rate watch with white jitter alone gives a far
   * smaller span error than the window scatter, so there the interval is
   * conservative (printed, not asserted).
   */
  {
    static beat_span_t span;
    const double nominal = kFs * 3600.0 / 28800.0;
    const double mu = 7.3;
    uint32_t covered = 0, valid = 0, covered_flat = 0;
    constexpr uint32_t kSeeds = 400;
    for (uint32_t seed = 1; seed <= kSeeds; seed++) {
      for (int flat = 0; flat < 2; flat++) {
        uint32_t rng = seed * 7919u + 13u;
        beat_span_reset(&span);
        double t = 5000.0;
        const double t_start = t;
        double seg_rate = mu;
        int32_t seg = -1;
        for (int32_t k = 0; t - t_start < 65.05 * kFs; k++) {
          const auto s_now = static_cast<int32_t>((t - t_start) / (5.0 * kFs));
          if (s_now != seg) {
            seg = s_now;
            seg_rate = flat ? mu : mu + 1.0 * gauss(rng);
          }
          const double tj = t + 0.1e-3 * kFs * gauss(rng);
          beat_span_add(&span, static_cast<int32_t>((tj - t_start) / kFs), k,
                        tj);
          t += half_of(nominal, seg_rate);
        }
        beat_sums_t sum;
        beat_sums_result_t r{};
        assert(beat_span_sum(&span, 60, &sum) && beat_sums_solve(sum, &r));
        beat_span_window_t w[kBeatSpanMaxWindows];
        double wr[kBeatSpanMaxWindows];
        bool wi[kBeatSpanMaxWindows];
        const uint32_t nw =
            beat_span_windows(&span, 60, 20u, w, kBeatSpanMaxWindows);
        for (uint32_t i = 0; i < nw; i++) {
          wr[i] = rate_of(nominal, w[i].half_period);
          wi[i] = w[i].independent;
        }
        beat_span_stats_t st;
        beat_span_rate_stats(wr, wi, nw, &st);
        assert(st.uncertainty_valid && st.independent == 6u);
        const bool hit =
            std::fabs(rate_of(nominal, r.half_period) - mu) <= st.uncertainty;
        if (flat) {
          covered_flat += hit ? 1u : 0u;
        } else {
          covered += hit ? 1u : 0u;
          valid++;
        }
      }
    }
    const double coverage = static_cast<double>(covered) / valid;
    std::printf("  uncertainty coverage: wandering rate %.1f %% of %u seeds, "
                "constant rate %.1f %%\n",
                100.0 * coverage, valid,
                100.0 * static_cast<double>(covered_flat) / valid);
    assert(coverage > 0.55 && coverage < 0.80);
  }

  std::printf("test_beat_fit: OK\n");
  return 0;
}
