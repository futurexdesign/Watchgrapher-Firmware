/**
 * @file test_quartz_units.cpp
 * @brief Host unit tests for the quartz timing library: high-pass design and
 *        response, exact-phase DFT helpers, phase unwrapping, the threshold
 *        and xcorr timestamps, the segmented motor fit, the tone and LCD
 *        trackers on synthetic signals, and the calibration helper.
 *
 * Every test runs the same code (and the same CMSIS-DSP kernels) as the
 * firmware. Exits non-zero on any failure.
 *
 * Build and run (from the repository root): {@code
 * tests/build_quartz_tests.sh [BUILD_DIR]} compiles the vendored CMSIS-DSP
 * kernels for the host, builds this test and its sibling with
 * {@code -std=c++17 -Wall -Wextra}, and runs both. The binary is
 * {@code BUILD_DIR/test_quartz_units}.
 */

#include "quartz/lcd_timing.h"
#include "quartz/motor_timing.h"
#include "quartz/quartz_dsp.h"
#include "quartz/tone_timing.h"

#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <type_traits>
#include <variant>
#include <vector>

namespace {

/** π in double. */
constexpr double kPi = 3.14159265358979323846;

/** Failed checks. */
int g_failures = 0;

/**
 * Records one check.
 *
 * @param ok Condition.
 * @param what Description printed on failure.
 */
void check(bool ok, const char *what) {
  if (!ok) {
    std::printf("  FAIL: %s\n", what);
    g_failures++;
  }
}

/**
 * Records a numeric check {@code |got - want| <= tol} and prints both.
 *
 * @param got Measured value.
 * @param want Expected value.
 * @param tol Tolerance.
 * @param what Description.
 */
void near(double got, double want, double tol, const char *what) {
  const bool ok = std::fabs(got - want) <= tol;
  std::printf("  %-4s %-48s got %.10g want %.10g (tol %.1e)\n",
              ok ? "ok" : "FAIL", what, got, want, tol);
  if (!ok) {
    g_failures++;
  }
}

/** Deterministic Gaussian noise (sum of 4 uniforms, unit variance). */
class Noise {
public:
  /** @param seed LCG seed. */
  explicit Noise(uint32_t seed) : state_(seed) {}

  /** @return One N(0, 1)-ish sample. */
  double next() {
    double s = 0.0;
    for (int i = 0; i < 4; i++) {
      state_ = state_ * 1664525u + 1013904223u;
      s += static_cast<double>(state_ >> 8) / 16777216.0 - 0.5;
    }
    return s * std::sqrt(3.0); // var(sum of 4 U(-.5,.5)) = 1/3
  }

private:
  uint32_t state_;
};

/** @return |H(e^{jω})| of a biquad cascade at f (Hz). */
double cascade_gain(const std::array<quartz::Biquad, 2> &sos, double f,
                    double fs) {
  const std::complex<double> z1 = std::polar(1.0, -2.0 * kPi * f / fs);
  std::complex<double> h(1.0, 0.0);
  for (const auto &s : sos) {
    h *= (s.b0 + s.b1 * z1 + s.b2 * z1 * z1) /
         (1.0 + s.a1 * z1 + s.a2 * z1 * z1);
  }
  return std::abs(h);
}

/** Analytic bilinear-Butterworth high-pass magnitude (order 4). */
double butterworth_gain(double f, double fc, double fs) {
  const double r = std::tan(kPi * fc / fs) / std::tan(kPi * f / fs);
  return 1.0 / std::sqrt(1.0 + std::pow(r, 8));
}

// ------------------------------------------------------------- high-pass

void test_hpf_coefficients() {
  std::printf("HPF coefficients vs scipy.signal.butter (scipy 1.18.1)\n");
  struct Case {
    double fc, fs;
    std::array<std::array<double, 5>, 2> sos; // b0 b1 b2 a1 a2
  };
  const std::array<Case, 3> cases = {{
      {400.0,
       48000.0,
       {{{0.9338675736364777, -1.8677351472729553, 0.9338675736364777,
          -1.9051414440976044, 0.9077559573338853},
         {1.0, -2.0, 1.0, -1.9580431783283938, 0.9607302910479292}}}},
      {180.0,
       48000.0,
       {{{0.9696830640821985, -1.939366128164397, 0.9696830640821985,
          -1.956851282961526, 0.9573945965529782},
         {1.0, -2.0, 1.0, -1.981579078857877, 0.9821292580439271}}}},
      {200.0,
       96000.0,
       {{{0.9830424139842885, -1.966084827968577, 0.9830424139842885,
          -1.97593328015711, 0.9761025776589489},
         {1.0, -2.0, 1.0, -1.9898610999129416, 0.9900315907471235}}}},
  }};
  for (const Case &c : cases) {
    const auto sos = quartz::design_butterworth_highpass4(c.fs, c.fc);
    check(sos.has_value(), "design succeeds");
    if (!sos) {
      continue;
    }
    double worst = 0.0;
    for (std::size_t i = 0; i < 2; i++) {
      const auto &s = (*sos)[i];
      const std::array<double, 5> got = {s.b0, s.b1, s.b2, s.a1, s.a2};
      for (std::size_t k = 0; k < 5; k++) {
        worst = std::max(worst, std::fabs(got[k] - c.sos[i][k]));
      }
    }
    char what[64];
    std::snprintf(what, sizeof what, "max |coef - scipy| fc=%g fs=%g", c.fc,
                  c.fs);
    near(worst, 0.0, 1e-12, what);
  }
  check(!quartz::design_butterworth_highpass4(48000.0, 24000.0),
        "fc at Nyquist rejected");
  check(!quartz::design_butterworth_highpass4(48000.0, 0.0), "fc = 0 rejected");
}

void test_hpf_magnitude() {
  std::printf("HPF magnitude vs analytic Butterworth (400 Hz, 48 kHz)\n");
  constexpr double kFs = 48000.0;
  constexpr double kFc = 400.0;
  static quartz::Highpass4 hpf;
  check(hpf.configure(kFs, kFc), "configure");
  for (double f : {60.0, 180.0, 400.0, 2000.0}) {
    const double want = butterworth_gain(f, kFc, kFs);
    char what[80];
    std::snprintf(what, sizeof what, "designed |H| at %4.0f Hz", f);
    near(cascade_gain(hpf.sections(), f, kFs), want, 1e-9 * want + 1e-15, what);

    // Measured through the float32 CMSIS cascade: 1 s settle, then the
    // amplitude over exactly 0.5 s (an integer number of periods).
    hpf.reset();
    const auto ratio =
        quartz::reduce_ratio({static_cast<uint32_t>(f), 1u}, 48000u);
    constexpr std::size_t kSettle = 48000u;
    constexpr std::size_t kMeasure = 24000u;
    std::vector<float> x(kSettle + kMeasure);
    constexpr double kAmp = 1e6;
    for (std::size_t n = 0; n < x.size(); n++) {
      x[n] = static_cast<float>(kAmp * std::cos(2.0 * kPi * f * n / kFs));
    }
    hpf.process(x.data(), x.data(), x.size());
    const auto z =
        quartz::single_bin_dft(x.data() + kSettle, kMeasure, *ratio, kSettle);
    const double got = 2.0 * std::abs(z) / kMeasure / kAmp;
    std::snprintf(what, sizeof what, "measured |H| at %4.0f Hz (float32)", f);
    near(got, want, 2e-5 * want + 1e-7, what);
  }
}

// -------------------------------------------- motor front-end filter

/** @return |H(e^{jω})| of {@code n} sections at f (Hz). */
double sections_gain(const quartz::Biquad *sos, std::size_t n, double f,
                     double fs) {
  const std::complex<double> z1 = std::polar(1.0, -2.0 * kPi * f / fs);
  std::complex<double> h(1.0, 0.0);
  for (std::size_t i = 0; i < n; i++) {
    const auto &s = sos[i];
    h *= (s.b0 + s.b1 * z1 + s.b2 * z1 * z1) /
         (1.0 + s.a1 * z1 + s.a2 * z1 * z1);
  }
  return std::abs(h);
}

/** @return max |coefficient - want| over the sections. */
double worst_coef(const quartz::Biquad *got, const double (*want)[5],
                  std::size_t n) {
  double worst = 0.0;
  for (std::size_t i = 0; i < n; i++) {
    const std::array<double, 5> g = {got[i].b0, got[i].b1, got[i].b2,
                                     got[i].a1, got[i].a2};
    for (std::size_t k = 0; k < 5; k++) {
      worst = std::max(worst, std::fabs(g[k] - want[i][k]));
    }
  }
  return worst;
}

void test_lpf_notch_coefficients() {
  std::printf("LP8 / notch coefficients vs scipy (scipy 1.18.1)\n");
  // butter(8, 15000, fs=48000) == butter(8, 7500, fs=24000) (same fc/fs).
  static const double kLp15k48k[4][5] = {
      {0.037949285182539656, 0.07589857036507931, 0.037949285182539656,
       0.4015297435617977, 0.04924778446830736},
      {1.0, 2.0, 1.0, 0.43285629050874586, 0.13110799658499447},
      {1.0, 2.0, 1.0, 0.5057668649158772, 0.3216325091214368},
      {1.0, 2.0, 1.0, 0.6484841164395344, 0.6945706597009513}};
  static const double kLp10k48k[4][5] = {
      {0.0029413737313347026, 0.005882747462669405, 0.0029413737313347026,
       -0.26581450778095567, 0.02702839227176638},
      {1.0, 2.0, 1.0, -0.28707625160012495, 0.10917746213927707},
      {1.0, 2.0, 1.0, -0.33686368485246093, 0.3015413325515749},
      {1.0, 2.0, 1.0, -0.4355599602276923, 0.6828744579254692}};
  struct LpCase {
    double fs, fc;
    const double (*want)[5];
  };
  for (const LpCase &c : {LpCase{48000.0, 15000.0, kLp15k48k},
                          LpCase{24000.0, 7500.0, kLp15k48k},
                          LpCase{48000.0, 10000.0, kLp10k48k}}) {
    const auto sos = quartz::design_butterworth_lowpass8(c.fs, c.fc);
    check(sos.has_value(), "lp8 design succeeds");
    if (!sos) {
      continue;
    }
    char what[64];
    std::snprintf(what, sizeof what, "LP8 max |coef - scipy| fc=%g fs=%g",
                  c.fc, c.fs);
    near(worst_coef(sos->data(), c.want, 4u), 0.0, 1e-12, what);
  }
  check(!quartz::design_butterworth_lowpass8(48000.0, 24000.0),
        "lp8 fc at Nyquist rejected");

  struct NotchCase {
    double fs, f0, q;
    double want[1][5];
  };
  const std::array<NotchCase, 3> notches = {{
      {24000.0, 2500.0, 20.0,
       {{0.9838995444653996, -1.561159980225299, 0.9838995444653996,
         -1.561159980225299, 0.9677990889307992}}},
      {48000.0, 21500.0, 20.0,
       {{0.9341648139161358, 1.7691776164227553, 0.9341648139161358,
         1.7691776164227553, 0.8683296278322716}}},
      {48000.0, 1000.0, 5.0,
       {{0.9870784354608405, -1.9572676852211013, 0.9870784354608405,
         -1.9572676852211013, 0.974156870921681}}},
  }};
  for (const NotchCase &c : notches) {
    const auto b = quartz::design_iirnotch(c.fs, c.f0, c.q);
    check(b.has_value(), "notch design succeeds");
    if (!b) {
      continue;
    }
    char what[64];
    std::snprintf(what, sizeof what, "notch max |coef - scipy| f0=%g fs=%g",
                  c.f0, c.fs);
    near(worst_coef(&*b, c.want, 1u), 0.0, 1e-12, what);
  }
  check(!quartz::design_iirnotch(48000.0, 0.0, 20.0), "notch f0 = 0 rejected");
  check(!quartz::design_iirnotch(48000.0, 1000.0, 0.0), "notch Q = 0 rejected");
}

/** Measured |H| of the float32 cascade at f: 1 s settle, 0.5 s measured. */
double measured_gain(quartz::MotorFilter &mf, double f, double fs) {
  mf.reset();
  const auto ratio = quartz::reduce_ratio(
      {static_cast<uint32_t>(f * 2.0), 2u}, static_cast<uint32_t>(fs));
  const auto settle = static_cast<std::size_t>(fs);
  const auto measure = static_cast<std::size_t>(fs / 2.0);
  std::vector<float> x(settle + measure);
  constexpr double kAmp = 1e6;
  for (std::size_t n = 0; n < x.size(); n++) {
    x[n] = static_cast<float>(kAmp * std::cos(2.0 * kPi * f * n / fs));
  }
  mf.process(x.data(), x.data(), x.size());
  const auto z = quartz::single_bin_dft(x.data() + settle, measure, *ratio,
                                        settle);
  return 2.0 * std::abs(z) / static_cast<double>(measure) / kAmp;
}

void test_motor_filter_response() {
  std::printf("MotorFilter response at 48 kHz (HP4 400 Hz + LP8 15 kHz)\n");
  constexpr double kFs = 48000.0;
  static quartz::MotorFilter mf;
  quartz::MotorFilterConfig cfg{};
  cfg.lowpass_hz = 15000.0;
  check(mf.configure(kFs, cfg), "configure HP4 + LP8");
  check(mf.section_count() == 6u, "6 sections");
  auto db = [](double g) { return 20.0 * std::log10(g); };
  char what[80];
  for (double f : {1000.0, 10000.0}) {
    std::snprintf(what, sizeof what, "measured dB at %5.0f Hz", f);
    near(db(measured_gain(mf, f, kFs)), 0.0, 0.05, what);
  }
  near(db(measured_gain(mf, 15000.0, kFs)), -3.0, 0.1,
       "measured dB at 15000 Hz");
  const double g215 = db(measured_gain(mf, 21500.0, kFs));
  std::printf("  measured dB at 21500 Hz: %.1f\n", g215);
  check(g215 < -90.0, "21.5 kHz below -90 dB");
  near(db(sections_gain(mf.sections().data(), mf.section_count(), 21500.0,
                        kFs)),
       -97.1, 0.1, "designed dB at 21500 Hz");

  cfg.notch_hz = 2500.0;
  cfg.notch_q = 20.0;
  check(mf.configure(kFs, cfg), "configure HP4 + LP8 + notch");
  check(mf.section_count() == 7u, "7 sections");
  const double gn = db(measured_gain(mf, 2500.0, kFs));
  std::printf("  measured dB at the notch (2500 Hz): %.1f\n", gn);
  check(gn < -40.0, "notch centre below -40 dB");
  near(db(measured_gain(mf, 1000.0, kFs)), 0.0, 0.1,
       "1 kHz still passes with the notch");

  // HP4 only: identical output to Highpass4, sample for sample.
  static quartz::Highpass4 hp;
  check(hp.configure(kFs, 400.0), "Highpass4");
  check(mf.configure(kFs, quartz::MotorFilterConfig{}), "HP4 only");
  check(mf.section_count() == 2u, "2 sections");
  Noise noise(7u);
  std::vector<float> a(4800);
  for (auto &v : a) {
    v = static_cast<float>(1e5 * noise.next());
  }
  std::vector<float> b = a;
  hp.process(a.data(), a.data(), a.size());
  mf.process(b.data(), b.data(), b.size());
  check(a == b, "HP4-only MotorFilter == Highpass4 bit for bit");

  check(!mf.configure(kFs, quartz::MotorFilterConfig{400.0, 30000.0, 0.0,
                                                     20.0}),
        "LP8 above Nyquist refused");
  check(mf.section_count() == 2u, "refused configure keeps the old one");
}

/**
 * The settle period: no detection and no sigma contribution in the first
 * {@code settle} samples. A pulse inside it is not reported; the same pulse
 * after settle + calibration is.
 */
void test_motor_settle() {
  std::printf("Motor settle period\n");
  near(quartz::motor_settle_s(0.0, 20.0), 0.02, 0.0, "no notch: 20 ms");
  near(quartz::motor_settle_s(2500.0, 20.0), 0.05, 1e-12,
       "notch 2.5 kHz Q 20: 50 ms floor");
  near(quartz::motor_settle_s(450.0, 50.0), 10.0 * 50.0 / (kPi * 450.0),
       1e-12, "notch 450 Hz Q 50: 10 time constants");

  constexpr uint32_t kFs = 48000u;
  auto run = [&](double pulse_s, double notch_hz) {
    static quartz::MotorTiming mt;
    quartz::MotorTiming::Config cfg{};
    cfg.filter.notch_hz = notch_hz;
    cfg.filter.notch_q = 20.0;
    check(mt.configure(kFs, cfg), "configure");
    Noise noise(3u);
    std::vector<int32_t> x(kFs / 2u);
    const auto p0 = static_cast<std::size_t>(pulse_s * kFs);
    for (std::size_t n = 0; n < x.size(); n++) {
      double v = 1000.0 * noise.next();
      if (n >= p0 && n < p0 + 240u) {
        v += 200000.0; // 5 ms rectangle, 200 sigma
      }
      x[n] = static_cast<int32_t>(std::lround(v));
    }
    mt.process(x.data(), x.size());
    return mt.pulse_count();
  };
  // Detection arms after settle + 80 ms of calibration.
  check(run(0.01, 0.0) == 0u, "pulse at 10 ms (inside 20 ms settle): none");
  check(run(0.30, 0.0) == 1u, "pulse at 300 ms: detected");
  check(run(0.04, 2500.0) == 0u, "notch: pulse at 40 ms (inside 50 ms): none");
  check(run(0.30, 2500.0) == 1u, "notch: pulse at 300 ms: detected");
  // A notch switched on at stream start rings; with the settle no false
  // pulse appears on noise alone.
  {
    static quartz::MotorTiming mt;
    quartz::MotorTiming::Config cfg{};
    cfg.filter.notch_hz = 2500.0;
    check(mt.configure(kFs, cfg), "configure notch");
    Noise noise(5u);
    std::vector<int32_t> x(kFs);
    for (auto &v : x) {
      v = static_cast<int32_t>(std::lround(300000.0 + 1000.0 * noise.next()));
    }
    mt.process(x.data(), x.size());
    check(mt.pulse_count() == 0u, "DC step + notch: no false pulse");
  }
}

/**
 * Lead lobe (bench watch): each drive pulse starts with a lobe of the
 * opposite polarity that peaks 3 samples in and ends by sample 10, then the
 * main lobe, 14.6-15.4 samples after the onset for + pulses and two samples
 * later still for - pulses, i.e. either side of the reference's 16-sample
 * peak search.
 * Run with the pulse gate off, so neither the gate nor the detector restart
 * can hide the effect: with the reference peak search some pulses are timed
 * on one lobe and some on the other (same polarity twice, false jumps);
 * timing the first lobe always picks the same one.
 *
 * @return {same-polarity neighbours, inhibition events, residual (us)}.
 */
std::array<double, 3> run_lead_lobe(double main_off, double lead_amp,
                                    quartz::MotorTiming::LobeSelect lobe,
                                    float gate) {
  constexpr double kFs = 48000.0;
  static quartz::MotorTiming mt;
  quartz::MotorTiming::Config cfg{};
  cfg.method = quartz::TimestampMethod::kXcorr;
  cfg.filter.lowpass_hz = 15000.0;
  cfg.gate_ratio = gate;
  cfg.lobe = lobe;
  check(mt.configure(48000u, cfg), "configure lead-lobe run");
  Noise noise(9u);
  const double period = kFs * (1.0 - 2.0 / 86400.0);
  const double t0 = 0.5 * kFs + 0.37;
  std::array<int32_t, 240> l{};
  for (uint64_t i0 = 0; i0 < static_cast<uint64_t>(20 * kFs); i0 += 240) {
    for (std::size_t j = 0; j < 240; j++) {
      const auto i = static_cast<double>(i0 + j);
      double x = 1000.0 * noise.next();
      const double k = std::floor((i - t0) / period);
      if (k >= 0.0) {
        const double d = i - (t0 + k * period);
        const double pol = (static_cast<uint64_t>(k) % 2u) == 0u ? 1.0 : -1.0;
        // Lead lobe shaped like the bench watch's first lobe: rises to its
        // peak 3 samples in, back to zero by sample 10 (before the main lobe).
        if (d > 0.0 && d < 10.0) {
          const double shape = d < 3.0 ? d / 3.0 : (10.0 - d) / 7.0;
          x -= pol * lead_amp * 200000.0 * shape;
        }
        const double dm = d - (pol > 0.0 ? main_off : main_off + 2.0);
        if (dm > 0.0 && dm < 240.0) {
          x += pol * 200000.0 * std::min(dm, 1.0);
        }
      }
      l[j] = static_cast<int32_t>(std::lround(x));
    }
    mt.process(l.data(), l.size());
  }
  int same = 0;
  int prev = 0;
  const auto n = static_cast<int>(
      std::min<uint32_t>(mt.pulse_count(), quartz::MotorTiming::kRecentPulses));
  for (int i = n - 1; i >= 0; i--) {
    const auto p = mt.recent(static_cast<std::size_t>(i));
    if (p && prev != 0 && p->polarity == prev) {
      same++;
    }
    prev = p ? p->polarity : prev;
  }
  const auto r = mt.solve();
  return {static_cast<double>(same),
          r ? static_cast<double>(r->inhibition_events) : -1.0,
          r ? r->residual_rms_us : -1.0};
}

/**
 * Bench case (an older watch without inhibition, 2026-12): each drive pulse
 * starts with a ~1 M lobe 0.1 ms in, rings for ~3 ms, then a turn-off spike
 * 3.5x as strong 7.8 ms after onset; a 5 Hz interferer from another device
 * on the bench (its own clock, 73 ppm off) adds bursts about a third as
 * strong, some ~19 ms before a drive pulse. Before the fix the detector jumped to the turn-off spike on
 * some pulses and the interference bursts reached the fit: rates of
 * +300 000 s/d and false inhibition events. Now: every drive pulse is timed
 * on its start, no event, and the rate is right.
 *
 * @param watch_s Seconds of watch signal; after that only interference
 *        (the watch was taken off the stand).
 * @param total_s Seconds fed.
 */
struct BenchRun {
  uint32_t pulses;
  uint32_t events;
  double rate;
  double resid;
  bool relock;
};
BenchRun run_bench(double watch_s, double total_s) {
  constexpr double kFs = 48000.0;
  static quartz::MotorTiming mt;
  quartz::MotorTiming::Config cfg{};
  cfg.method = quartz::TimestampMethod::kXcorr;
  cfg.filter.lowpass_hz = 15000.0;
  cfg.gate_ratio = 0.25f;
  cfg.lobe = quartz::MotorTiming::LobeSelect::kAuto;
  check(mt.configure(48000u, cfg), "configure bench run");
  Noise noise(21u);
  const double rate = 4.75; // s/d, watch fast
  const double period = kFs / (1.0 + rate / 86400.0);
  const double t0 = 0.6667 * kFs;
  const double ip = 0.2 * kFs / (1.0 + 73e-6); // interferer period
  const double i0 = t0 - 0.019 * kFs;          // 19 ms before a pulse
  // A decaying ring: amplitude a, frequency f (Hz), time constant tau (s).
  const auto ring = [&](double d, double a, double f, double tau) {
    return d < 0.0 ? 0.0
                   : a * std::exp(-d / (tau * kFs)) *
                         std::sin(2.0 * 3.14159265358979 * f * d / kFs);
  };
  bool relock = false;
  std::array<int32_t, 240> l{};
  for (uint64_t b0 = 0; b0 < static_cast<uint64_t>(total_s * kFs); b0 += 240) {
    for (std::size_t j = 0; j < 240; j++) {
      const auto i = static_cast<double>(b0 + j);
      double x = 12000.0 * noise.next();
      const double k = std::floor((i - t0) / period);
      if (k >= 0.0 && i < watch_s * kFs) {
        const double d = i - (t0 + k * period);
        const double pol = (static_cast<uint64_t>(k) % 2u) == 0u ? 1.0 : -1.0;
        x += pol * ring(d, 1.0e6, 2500.0, 1.0e-3);        // drive pulse
        x -= pol * ring(d - 0.0078 * kFs, 3.5e6, 2500.0, 0.3e-3); // turn-off
      }
      const double ki = std::floor((i - i0) / ip);
      if (ki >= 0.0) {
        x -= ring(i - (i0 + ki * ip), 0.45e6, 4000.0, 0.15e-3);
      }
      l[j] = static_cast<int32_t>(std::lround(x));
    }
    mt.process(l.data(), l.size());
    relock = mt.take_relock() || relock;
  }
  const auto r = mt.solve();
  return BenchRun{mt.pulse_count(), r ? r->inhibition_events : 99u,
                  r ? r->rate_without_inhibition_s_per_day : 0.0,
                  r ? r->residual_rms_us : -1.0, relock};
}

void test_bench_interference() {
  std::printf("Bench watch: turn-off spike and 5 Hz interference\n");
  const BenchRun r = run_bench(60.0, 60.0);
  std::printf("  pulses %u events %u rate %+.4f s/d resid %.2f us\n", r.pulses,
              r.events, r.rate, r.resid);
  check(r.pulses >= 55u && r.pulses <= 60u, "about one pulse per second");
  check(r.events == 0u, "no false inhibition event");
  near(r.rate, 4.75, 0.01, "rate (s/d)");
  check(r.resid < 5.0, "residual under 5 us");
  check(!r.relock, "grid kept");
  // Watch removed after 20 s: only interference; the grid is lost.
  const BenchRun g = run_bench(20.0, 45.0);
  check(g.relock, "watch removed: new measurement requested");
}

void test_lead_lobe() {
  std::printf("Two-lobe drive pulses: lobe selection\n");
  using LS = quartz::MotorTiming::LobeSelect;
  int failures_ref = 0;
  for (double amp : {0.45, 0.6}) {
    for (double off : {14.6, 15.0, 15.4}) {
      const auto ref = run_lead_lobe(off, amp, LS::kReference, 0.f);
      const auto sec = run_lead_lobe(off, amp, LS::kSecond, 0.f);
      const auto aut = run_lead_lobe(off, amp, LS::kAuto, 0.25f);
      std::printf("  lead %.2f main +%.1f: reference same-pol %.0f events %.0f "
                  "resid %.2f | second %.0f/%.0f/%.2f | auto %.0f/%.0f/%.2f us\n",
                  amp, off, ref[0], ref[1], ref[2], sec[0], sec[1], sec[2],
                  aut[0], aut[1], aut[2]);
      failures_ref += (ref[0] > 0.0 || ref[1] > 0.0) ? 1 : 0;
      check(sec[0] == 0.0 && sec[1] == 0.0 && sec[2] < 1.5,
            "second lobe: the same lobe every time");
      check(aut[0] == 0.0 && aut[1] == 0.0 && aut[2] < 1.5,
            "auto: the same lobe every time");
    }
  }
  check(failures_ref >= 4, "reference peak search flips between lobes "
                           "(negative control)");
}

// ----------------------------------------------------------- DFT helpers

void test_reduce_ratio() {
  std::printf("Exact frequency ratios\n");
  const auto a = quartz::reduce_ratio({1024u, 3u}, 48000u);
  check(a && a->a == 8u && a->b == 1125u, "1024/3 Hz @ 48k = 8/1125");
  const auto a96 = quartz::reduce_ratio({1024u, 3u}, 96000u);
  check(a96 && a96->a == 4u && a96->b == 1125u, "1024/3 Hz @ 96k = 4/1125");
  const auto b = quartz::reduce_ratio({32768u, 1u}, 96000u);
  check(b && b->a == 128u && b->b == 375u, "32768 Hz @ 96k = 128/375");
  const auto c = quartz::reduce_ratio({360u, 1u}, 48000u);
  check(c && c->a == 3u && c->b == 400u, "360 Hz @ 48k = 3/400");
  check(!quartz::reduce_ratio({48000u, 1u}, 48000u), "f = fs rejected");
}

/**
 * Closed-form {@code Σ_{j<n} A·cos(ω(m0+j) + φ)·e^{-iω(m0+j)}} for
 * {@code ω = 2π·a/b}: the positive-frequency term is {@code n·e^{iφ}} for
 * any m0; the image term carries {@code e^{-2iω·m0}}, whose phase is taken
 * exactly from {@code (2a·m0) mod b}.
 */
std::complex<double> closed_form(double amp, quartz::FrequencyRatio r,
                                 double phi, std::size_t n, uint64_t m0 = 0) {
  using cd = std::complex<double>;
  const double w = 2.0 * kPi * r.a / r.b;
  const cd e2 = std::polar(1.0, -2.0 * w);
  const cd geo = (1.0 - std::pow(e2, static_cast<double>(n))) / (1.0 - e2);
  const uint64_t k = (2u * static_cast<uint64_t>(r.a) * (m0 % r.b)) % r.b;
  const cd image = std::polar(1.0, -2.0 * kPi * static_cast<double>(k) / r.b);
  return 0.5 * amp *
         (static_cast<double>(n) * std::polar(1.0, phi) +
          std::polar(1.0, -phi) * image * geo);
}

void test_goertzel_phase() {
  std::printf("Goertzel / single-bin DFT phase vs closed form\n");
  const quartz::FrequencyRatio r{37u, 480u}; // not a whole number of cycles
  const double w = 2.0 * kPi * r.a / r.b;
  constexpr std::size_t kN = 1000u;
  constexpr double kAmp = 1e5;
  for (double phi : {0.3, -2.0, 3.0}) {
    std::vector<float> x(kN);
    for (std::size_t j = 0; j < kN; j++) {
      x[j] = static_cast<float>(kAmp * std::cos(w * j + phi));
    }
    const auto want = closed_form(kAmp, r, phi, kN);
    const auto g = quartz::goertzel(x.data(), kN, r);
    const auto d = quartz::single_bin_dft(x.data(), kN, r, 0u);
    char what[80];
    std::snprintf(what, sizeof what, "goertzel phase, phi=%+.1f", phi);
    near(std::arg(g / want), 0.0, 2e-5, what);
    std::snprintf(what, sizeof what, "single-bin DFT phase, phi=%+.1f", phi);
    near(std::arg(d / want), 0.0, 2e-6, what);
    std::snprintf(what, sizeof what, "single-bin DFT |Z| ratio, phi=%+.1f",
                  phi);
    near(std::abs(d) / std::abs(want), 1.0, 1e-5, what);
  }

  // Absolute phase reference at a huge index: x[j] = cos(ω(m0+j) + φ) has
  // the same closed form when the carrier is referenced to index 0.
  constexpr uint64_t kM0 = 1000000000123ull; // ~240 days at 48 kHz
  constexpr double kPhi = 0.7;
  std::vector<float> x(kN);
  for (std::size_t j = 0; j < kN; j++) {
    const uint64_t idx = (r.a * ((kM0 + j) % r.b)) % r.b;
    x[j] = static_cast<float>(kAmp * std::cos(2.0 * kPi * idx / r.b + kPhi));
  }
  const auto d = quartz::single_bin_dft(x.data(), kN, r, kM0);
  near(std::arg(d / closed_form(kAmp, r, kPhi, kN, kM0)), 0.0, 2e-6,
       "single-bin DFT phase at index 1e12 (exact ref)");
}

void test_unwrap() {
  std::printf("Phase unwrap\n");
  quartz::PhaseUnwrapper u;
  double worst = 0.0;
  for (int b = 0; b < 200; b++) {
    const double truth = 0.1 + 2.5 * b; // wraps every ~2.5 blocks
    const double wrapped = std::arg(std::polar(1.0, truth));
    worst = std::max(worst, std::fabs(u.push(wrapped) - truth));
  }
  near(worst, 0.0, 1e-9, "unwrap of +2.5 rad/block over 200 blocks");
  u.reset();
  worst = 0.0;
  for (int b = 0; b < 200; b++) {
    const double truth = -0.4 - 3.0 * b;
    worst = std::max(
        worst, std::fabs(u.push(std::arg(std::polar(1.0, truth))) - truth));
  }
  near(worst, 0.0, 1e-9, "unwrap of -3.0 rad/block over 200 blocks");
  near(quartz::wrap_phase_difference(kPi), kPi, 0.0, "wrap(+pi) = +pi");
  near(quartz::wrap_phase_difference(-kPi), -kPi, 0.0, "wrap(-pi) = -pi");
  near(quartz::wrap_phase_difference(3.0 * kPi / 2.0), -kPi / 2.0, 1e-15,
       "wrap(3pi/2) = -pi/2");
}

// ----------------------------------------------------------- timestamps

void test_threshold_timestamp() {
  std::printf("Threshold timestamp\n");
  quartz::PulseWindow w{};
  w.start = 1000u;
  w.len = 64u;
  // A negative pulse: quiet, then a linear edge to -1000 at index 40.
  for (std::size_t j = 0; j < w.len; j++) {
    w.y[j] = 0.f;
  }
  w.y[38] = -100.f;
  w.y[39] = -400.f;
  w.y[40] = -1000.f;
  w.y[41] = -600.f;
  w.i_peak = w.start + 40u;
  w.polarity = -1;
  w.peak = 1000.f;
  // Half = 500, crossed between 39 (400) and 40 (1000): 39 + 100/600.
  near(quartz::threshold_timestamp(w), 1000.0 + 39.0 + 100.0 / 600.0, 1e-12,
       "50 % crossing, negative pulse");
}

void test_xcorr() {
  std::printf("Cross-correlation timestamps\n");
  constexpr std::size_t kN = 24u;
  constexpr double kCentre = 9.0;
  constexpr double kWidth = 2.0;
  const std::array<double, 5> delay = {0.0, 0.31, -0.22, 0.47, 0.123};
  // Smooth, near band-limited pulse delayed by d samples.
  const auto make = [&](double d, std::array<float, kN> &s) {
    for (std::size_t t = 0; t < kN; t++) {
      const double u = (static_cast<double>(t) - kCentre - d) / kWidth;
      s[t] = static_cast<float>(1e5 * std::exp(-u * u));
    }
  };
  static quartz::XcorrTimestamper x;
  check(x.configure(kN), "configure 24-sample segments");
  std::array<float, kN> seg{};
  for (std::size_t i = 0; i < quartz::XcorrTimestamper::kTemplatePulses; i++) {
    make(delay[i], seg);
    x.add_template_pulse(seg.data(), 0.0);
  }
  check(x.fixed(), "template fixed after four pulses");
  double worst = 0.0;
  for (std::size_t i = 1; i < 4; i++) {
    const double d = x.pending_timestamp(i) - x.pending_timestamp(0);
    worst = std::max(worst, std::fabs(d - (delay[i] - delay[0])));
  }
  near(worst, 0.0, 2e-3, "pending pulses: relative delay error (samples)");
  make(delay[4], seg);
  const double t5 = x.timestamp(seg.data(), 100.0);
  near(t5 - 100.0 - x.pending_timestamp(0), delay[4] - delay[0], 2e-3,
       "fifth pulse against the fixed template");

  // Fractional shift round trip: shifting by +d then -d restores the input.
  make(0.0, seg);
  std::array<float, kN> a{};
  std::array<float, kN> b{};
  x.fractional_shift(seg.data(), 0.37, a.data());
  x.fractional_shift(a.data(), -0.37, b.data());
  double err = 0.0;
  for (std::size_t t = 0; t < kN; t++) {
    err = std::max(err, std::fabs(static_cast<double>(b[t] - seg[t])));
  }
  // Not exact: numpy's irfft drops the imaginary part of the Nyquist bin,
  // and this Gaussian still has ~5e-5 of its peak spectrum there.
  near(err / 1e5, 0.0, 1e-4, "fractional shift +d then -d (relative)");
}

// ------------------------------------------------------------ motor fit

/** Builds a fit from synthetic pulses and solves it. */
std::optional<quartz::MotorRate>
fit_synthetic(quartz::MotorRateFit &fit, std::size_t pulses, double period_s,
              double pol_offset_s, double jump_s, std::size_t jump_every,
              const std::vector<std::size_t> &missing, double noise_s = 0.0) {
  constexpr uint32_t kFs = 48000u;
  fit.configure(kFs, {});
  Noise rng(7u);
  double delay = 0.0;
  for (std::size_t k = 0; k < pulses; k++) {
    if (jump_every != 0u && k > 0u && k % jump_every == 0u) {
      delay += jump_s; // inhibition: the next steps all come later
    }
    bool skip = false;
    for (std::size_t m : missing) {
      skip = skip || m == k;
    }
    const int8_t pol = (k & 1u) ? -1 : 1;
    const double t =
        0.29 + k * period_s + delay + pol_offset_s * pol + noise_s * rng.next();
    if (!skip) {
      fit.push(t * kFs + 1e9, pol); // large absolute origin
    }
  }
  return fit.solve();
}

void test_motor_fit() {
  std::printf("Segmented motor fit\n");
  static quartz::MotorRateFit fit;
  // Odd count, polarity offset, watch +0.5 s/d.
  const double p = 1.0 / (1.0 + 0.5 / 86400.0);
  auto r = fit_synthetic(fit, 31u, p, 3e-6, 0.0, 0u, {});
  check(r.has_value(), "solve");
  if (r) {
    near(r->rate_without_inhibition_s_per_day, 0.5, 1e-7,
         "rate, 31 pulses + 3 us polarity offset");
    near(r->polarity_offset_us, 3.0, 1e-6, "polarity offset c (us)");
    near(r->residual_rms_us, 0.0, 1e-6, "residual (us)");
    check(r->status == quartz::InhibitionStatus::kMayIncludeInhibition,
          "short gate, no jump: may_include_inhibition");
  }
  // Missed pulses cost nothing.
  r = fit_synthetic(fit, 31u, p, 3e-6, 0.0, 0u, {5u, 6u, 17u});
  if (r) {
    near(r->rate_without_inhibition_s_per_day, 0.5, 1e-7,
         "rate with pulses 5, 6, 17 missing");
    check(r->pulses == 28u && r->step_s == 1.0, "28 pulses, step 1 s");
  }
  // Inhibition: crystal +14 ppm, one 8192 Hz pulse removed every 10 s.
  const double jump = 1.0 / 8192.0;
  const double pc = 1.0 / (1.0 + 14e-6);
  r = fit_synthetic(fit, 35u, pc, 2e-6, jump, 10u, {});
  if (r) {
    const double raw = quartz::rate_s_per_day(1.0, pc);
    const double corr = quartz::rate_s_per_day(1.0, pc + jump / 10.0);
    near(r->rate_without_inhibition_s_per_day, raw, 1e-6,
         "raw rate with 3 inhibition events");
    near(r->rate_with_inhibition_s_per_day, corr, 1e-6,
         "corrected rate over whole cycles");
    check(r->inhibition_period_s && *r->inhibition_period_s == 10.0,
          "inhibition period exactly 10 s");
    check(r->inhibition_events == 3u, "three events");
    // dev_k (as in motor_rate()) does not remove the polarity term, so a
    // jump across an odd-to-even interval also carries 2c = +4 us here
    // (the jump test's polarity model starts at |d| = 5 us).
    near(r->jump_mean_us, 122.0703125 + 4.0, 1e-4,
         "jump size (us), incl. 2c polarity term");
    check(r->n_at_8192 == 1u, "n at 8192 Hz = 1");
    check(r->status == quartz::InhibitionStatus::kCorrected,
          "status corrected");
  }
  // Same with noise and a missed pulse straddling nothing in particular.
  r = fit_synthetic(fit, 130u, 1.0 / (1.0 + 10.453e-6), 0.0, 4.0 * jump, 60u,
                    {33u}, 1.5e-6);
  if (r) {
    check(r->inhibition_period_s && *r->inhibition_period_s == 60.0,
          "60 s period exact with noise and a missed pulse");
    check(r->n_at_8192 == 4u, "n at 8192 Hz = 4");
  }
  // One event: need one more cycle.
  r = fit_synthetic(fit, 15u, pc, 0.0, jump, 10u, {});
  check(r && r->status == quartz::InhibitionStatus::kNeedOneMoreCycle,
        "one event: need_one_more_cycle");
  // Two events, but the only pulse after the last has the other polarity.
  // Events after pulses 8 and 17; i = 9 is odd, and the only pulse after
  // the last event (18) is even.
  r = fit_synthetic(fit, 19u, pc, 0.0, jump, 9u, {});
  check(r && r->status == quartz::InhibitionStatus::kCorrectionPending,
        "two events, no same-polarity pulse after: correction_pending");
  // Long gate, no events.
  r = fit_synthetic(fit, 130u, p, 0.0, 0.0, 0u, {});
  check(r && r->status == quartz::InhibitionStatus::kNoJumpLongGate,
        "130 s without a jump: no_jump_long_gate");
  // A 20 s stepper snaps to 20.
  r = fit_synthetic(fit, 4u, 20.0 / (1.0 + 0.5 / 86400.0), 0.0, 0.0, 0u, {});
  check(r && r->step_s == 20.0, "20 s step snapped");
  if (r) {
    near(r->rate_without_inhibition_s_per_day, 0.5, 1e-7, "20 s step rate");
  }
  // Too few pulses.
  fit.configure(48000u, {});
  fit.push(1.0, 1);
  fit.push(48001.0, -1);
  check(!fit.solve(), "two pulses: no rate");
}

// ------------------------------------------------ incremental motor fit

/** Parameters of one synthetic pulse train. */
struct Train {
  std::size_t pulses = 0;    /**< Steps generated (before misses). */
  double step = 1.0;         /**< Nominal step (s). */
  double ppm = 0.0;          /**< Oscillator error (+ = fast). */
  double pol_offset = 0.0;   /**< Polarity term c (s). */
  double noise = 0.0;        /**< Timing noise sigma (s). */
  double miss = 0.0;         /**< Probability of a missed pulse. */
  std::size_t inh_every = 0; /**< Steps per inhibition cycle (0 = none). */
  double jump = 0.0;         /**< Delay per inhibition event (s). */
  std::size_t inh_phase = 0; /**< Step of the first event. */
};

/** Uniform [0, 1) from an LCG. */
double uniform(uint32_t &state) {
  state = state * 1664525u + 1013904223u;
  return static_cast<double>(state >> 8) / 16777216.0;
}

/**
 * Pushes a train into a fit, calling solve_incremental() after each pulse
 * (and occasionally skipping calls, as a caller that solves once a second
 * would), then drains any rebuild.
 *
 * @return Number of inhibition events between pushed pulses (the truth).
 */
uint32_t push_train(quartz::MotorRateFit &fit, const Train &tr, uint32_t seed,
                    bool skip_some) {
  fit.configure(48000u, {});
  Noise rng(seed);
  uint32_t u = seed * 7u + 1u;
  double delay = 0.0;
  const double period = tr.step / (1.0 + 1e-6 * tr.ppm);
  uint32_t events = 0;
  bool pending_event = false; // a jump since the last pushed pulse
  bool pushed_any = false;
  for (std::size_t k = 0; k < tr.pulses; k++) {
    if (tr.inh_every != 0u && k >= tr.inh_phase &&
        (k - tr.inh_phase) % tr.inh_every == 0u && k > 0u) {
      delay += tr.jump;
      pending_event = true;
    }
    const bool missed = uniform(u) < tr.miss && k > 0u;
    const int8_t pol = (k & 1u) ? -1 : 1;
    const double t =
        0.3 + k * period + delay + tr.pol_offset * pol + tr.noise * rng.next();
    if (missed) {
      continue;
    }
    fit.push(t * 48000.0 + 1e7, pol);
    if (pending_event && pushed_any) {
      events++;
    }
    pending_event = false;
    pushed_any = true;
    if (!skip_some || uniform(u) < 0.6) {
      static_cast<void>(fit.solve_incremental());
    }
  }
  do {
    static_cast<void>(fit.solve_incremental());
  } while (fit.rebuilding());
  return events;
}

/** @return {@code true} if the incremental and batch results agree. */
bool same_result(const std::optional<quartz::MotorRate> &inc,
                 const std::optional<quartz::MotorRate> &bat, double tol,
                 double *worst) {
  if (inc.has_value() != bat.has_value()) {
    return false;
  }
  if (!inc) {
    return true;
  }
  const double d1 = std::fabs(inc->rate_without_inhibition_s_per_day -
                              bat->rate_without_inhibition_s_per_day);
  const double d2 = std::fabs(inc->rate_with_inhibition_s_per_day -
                              bat->rate_with_inhibition_s_per_day);
  *worst = std::max(*worst, std::max(d1, d2));
  return d1 <= tol && d2 <= tol && inc->step_s == bat->step_s &&
         inc->pulses == bat->pulses &&
         inc->inhibition_events == bat->inhibition_events &&
         inc->inhibition_period_s == bat->inhibition_period_s &&
         inc->status == bat->status && inc->n_at_8192 == bat->n_at_8192 &&
         std::fabs(inc->residual_rms_us - bat->residual_rms_us) <= 1e-3 &&
         std::fabs(inc->polarity_offset_us - bat->polarity_offset_us) <= 1e-3;
}

/**
 * Random trains: incremental vs batch.
 *
 * @param label Sweep name.
 * @param c_max Largest |polarity offset| (s).
 * @param noise_max Largest timing noise sigma (s).
 * @param strict Every train must match; otherwise only trains where a
 *        solver's event count departs from the truth may differ.
 */
void incremental_sweep(const char *label, double c_max, double noise_max,
                       bool strict) {
  static quartz::MotorRateFit fit;
  constexpr std::array<double, 8> kSteps = {1.0, 1.0,  1.0,  2.0,
                                            5.0, 10.0, 20.0, 60.0};
  constexpr std::array<std::size_t, 5> kCycles = {10u, 20u, 30u, 60u, 0u};
  uint32_t u = strict ? 12345u : 777u;
  int mismatches = 0;
  int explained = 0;
  int with_events = 0;
  double worst = 0.0;
  constexpr int kTrials = 400;
  for (int trial = 0; trial < kTrials; trial++) {
    Train tr{};
    // Log-uniform length 3..2048 (never overflows the store).
    tr.pulses = static_cast<std::size_t>(
        std::lround(3.0 * std::pow(2048.0 / 3.0, uniform(u))));
    tr.step = kSteps[static_cast<std::size_t>(uniform(u) * kSteps.size())];
    tr.ppm = 100.0 * (uniform(u) - 0.5);
    tr.pol_offset = 2.0 * c_max * (uniform(u) - 0.5);
    tr.noise = noise_max * uniform(u);
    tr.miss = 0.05 * uniform(u);
    tr.inh_every = kCycles[static_cast<std::size_t>(uniform(u) * 5.0)];
    tr.jump = (1.0 + std::floor(8.0 * uniform(u))) / 8192.0;
    tr.inh_phase = tr.inh_every
                       ? static_cast<std::size_t>(
                             uniform(u) * static_cast<double>(tr.inh_every))
                       : 0u;
    const uint32_t truth =
        push_train(fit, tr, static_cast<uint32_t>(trial + 1), (trial & 1) != 0);
    const auto inc = fit.solve_incremental();
    const auto bat = fit.solve();
    if (bat && bat->inhibition_events >= 2u) {
      with_events++;
    }
    double w = 0.0;
    if (same_result(inc, bat, 1e-4, &w)) {
      worst = std::max(worst, w);
      continue;
    }
    mismatches++;
    // A legitimate difference: the 20 µs event test misfired (or missed)
    // in at least one solver. The global and windowed medians then sit on
    // different sides of a borderline interval. Or the fit has no residual
    // degrees of freedom (3 pulses, 3 parameters): the batch residual is
    // exactly 0 and the incremental identity leaves round-off.
    const bool legit =
        inc && bat &&
        (inc->inhibition_events != truth || bat->inhibition_events != truth ||
         bat->pulses <= 3u);
    explained += legit ? 1 : 0;
    std::printf("  %s trial %d: N=%zu step=%g c=%+.2f us noise=%.2f us "
                "events truth %u inc %u batch %u, raw %+.6f / %+.6f\n",
                legit ? "explained" : "UNEXPLAINED", trial, tr.pulses, tr.step,
                tr.pol_offset * 1e6, tr.noise * 1e6, truth,
                inc ? inc->inhibition_events : 0u,
                bat ? bat->inhibition_events : 0u,
                inc ? inc->rate_without_inhibition_s_per_day : 0.0,
                bat ? bat->rate_without_inhibition_s_per_day : 0.0);
  }
  std::printf("  %s: %d trials (%d with >= 2 events), %d differ (%d with a "
              "misfired event test), worst |d rate| of the rest %.2e s/d\n",
              label, kTrials, with_events, mismatches, explained, worst);
  if (strict) {
    check(mismatches == 0, "incremental equals batch on every train");
  } else {
    check(explained == mismatches,
          "every difference comes from a misfired event test");
  }
  near(worst, 0.0, 1e-4, "worst rate difference of matching trains (s/d)");
}

void test_incremental_random() {
  std::printf("Incremental motor fit vs batch solve(): randomised trains\n");
  // Realistic: |c| <= 1 us (vectors: <= 0.74 us), sigma <= 2 us (handoff:
  // 0.01-2.6 us). The 20 us event test then has >= 5 sigma of margin.
  incremental_sweep("realistic", 1e-6, 2e-6, true);
  // Stress: |c| up to 5 us and sigma up to 3 us. Per-step intervals then
  // split into two clusters 4c apart, so the median sits in one of them
  // and the other cluster's intervals reach the 20 us threshold. The
  // batch reference misfires too; the two medians just misfire on
  // different intervals.
  incremental_sweep("stress", 5e-6, 3e-6, false);
}

void test_long_gate_boundary() {
  std::printf("§5 long gate: 120 s boundary (P_max = 60 s)\n");
  static quartz::MotorRateFit fit;
  struct Case {
    double step;
    std::size_t pulses;
    bool long_gate;
  };
  // 120 pulses at 1 s span 119 s but cover 120 step intervals.
  const std::array<Case, 4> cases = {{{1.0, 119u, false},
                                      {1.0, 120u, true},
                                      {20.0, 5u, false},
                                      {20.0, 6u, true}}};
  for (const Case &c : cases) {
    fit.configure(48000u, {});
    for (std::size_t k = 0; k < c.pulses; k++) {
      fit.push((0.4 + c.step * static_cast<double>(k)) * 48000.0,
               (k & 1u) ? -1 : 1);
      static_cast<void>(fit.solve_incremental());
    }
    const auto bat = fit.solve();
    const auto inc = fit.solve_incremental();
    const auto want = c.long_gate
                          ? quartz::InhibitionStatus::kNoJumpLongGate
                          : quartz::InhibitionStatus::kMayIncludeInhibition;
    char what[96];
    std::snprintf(what, sizeof what,
                  "%2zu pulses at %2.0f s: %s (batch and "
                  "incremental)",
                  c.pulses, c.step, quartz::to_string(want));
    check(bat && inc && bat->status == want && inc->status == want, what);
    std::printf("  %-4s %s\n",
                (bat && inc && bat->status == want && inc->status == want)
                    ? "ok"
                    : "FAIL",
                what);
  }
}

/**
 * Past the 2048-pulse store: 5000 pulses at 1 Hz. The incremental state is
 * cumulative, so it must stay finite and keep using the first event as its
 * anchor (held as a scalar, not a store index). A later run of missed
 * pulses would re-snap the step to 2 s, but the overflow policy suppresses
 * the rebuild.
 */
void test_incremental_overflow() {
  std::printf("Incremental motor fit past the store (5000 pulses)\n");
  static quartz::MotorRateFit fit;
  constexpr std::size_t kPulses = 5000u;
  const double jump = 4.0 / 8192.0;
  const double pc = 1.0 / (1.0 + 10.453e-6);
  struct Case {
    bool inhibition;
    const char *what;
  };
  for (const Case c :
       {Case{true, "60 s inhibition"}, Case{false, "no inhibition"}}) {
    fit.configure(48000u, {});
    Noise rng(11u);
    double delay = 0.0;
    double last_t = 0.0;
    bool finite = true;
    for (std::size_t k = 0; k < kPulses; k++) {
      if (c.inhibition && k > 0u && k % 60u == 17u) {
        delay += jump;
      }
      last_t = 0.44 + static_cast<double>(k) * pc + delay + 1e-6 * rng.next();
      fit.push(last_t * 48000.0, (k & 1u) ? -1 : 1);
      const auto r = fit.solve_incremental();
      if (r) {
        finite = finite &&
                 std::isfinite(r->rate_without_inhibition_s_per_day) &&
                 std::isfinite(r->rate_with_inhibition_s_per_day) &&
                 std::isfinite(r->residual_rms_us);
      }
    }
    // A run of 40 missed-every-other pulses: the window snaps to 2 s.
    for (int k = 0; k < 40; k++) {
      last_t += 2.0 * pc;
      fit.push(last_t * 48000.0, 1);
      static_cast<void>(fit.solve_incremental());
    }
    const auto r = fit.solve_incremental();
    check(finite, "every intermediate result finite");
    check(r.has_value() && !fit.rebuilding(), "result, no rebuild");
    if (!r) {
      continue;
    }
    char what[96];
    std::snprintf(what, sizeof what, "%s: pulses cumulative (5040)", c.what);
    check(r->pulses == kPulses + 40u && fit.size() == 2048u, what);
    std::snprintf(what, sizeof what, "%s: step stays 1 s", c.what);
    check(r->step_s == 1.0, what);
    std::snprintf(what, sizeof what, "%s: raw rate (s/d)", c.what);
    near(r->rate_without_inhibition_s_per_day, quartz::rate_s_per_day(1.0, pc),
         2e-4, what);
    if (c.inhibition) {
      const double corr = quartz::rate_s_per_day(1.0, pc + jump / 60.0);
      near(r->rate_with_inhibition_s_per_day, corr, 2e-4,
           "60 s inhibition: corrected rate (s/d)");
      check(r->status == quartz::InhibitionStatus::kCorrected &&
                r->inhibition_period_s && *r->inhibition_period_s == 60.0 &&
                r->inhibition_events == 84u && r->n_at_8192 == 4u,
            "60 s inhibition: 84 events, period 60 s, n = 4, corrected");
      check(fit.stream_jump_count() == 84u, "84 jumps kept");
    } else {
      check(r->status == quartz::InhibitionStatus::kNoJumpLongGate &&
                r->inhibition_events == 0u,
            "no inhibition: no_jump_long_gate");
    }
  }
}

void test_incremental_step_change() {
  std::printf("Incremental motor fit: step re-snap and spread rebuild\n");
  static quartz::MotorRateFit fit;
  fit.configure(48000u, {});
  // 40 pulses two steps apart, then 300 consecutive 1 s steps: the early
  // snap says 2 s; the window later says 1 s, which forces a rebuild.
  const double p = 1.0 / (1.0 + 8e-6);
  std::size_t calls_rebuilding = 0;
  double t = 0.5;
  for (int k = 0; k < 340; k++) {
    t += (k < 40) ? 2.0 * p : p;
    fit.push(t * 48000.0, (k & 1) ? -1 : 1);
    static_cast<void>(fit.solve_incremental());
    calls_rebuilding += fit.rebuilding() ? 1u : 0u;
  }
  while (fit.rebuilding()) {
    static_cast<void>(fit.solve_incremental());
    calls_rebuilding++;
  }
  const auto inc = fit.solve_incremental();
  const auto bat = fit.solve();
  double worst = 0.0;
  std::printf("  calls spent rebuilding: %zu\n", calls_rebuilding);
  check(calls_rebuilding > 0u, "a rebuild happened");
  check(inc && inc->step_s == 1.0, "re-snapped to 1 s");
  check(same_result(inc, bat, 1e-6, &worst), "equal to batch after rebuild");
  if (inc) {
    near(inc->rate_without_inhibition_s_per_day, 0.6912, 1e-6,
         "rate +8 ppm after rebuild (s/d)");
  }
}

void test_incremental_timing() {
  std::printf("Host time per call, 2048 pulses (10 s inhibition)\n");
  static quartz::MotorRateFit fit;
  Train tr{};
  tr.pulses = 2048u;
  tr.ppm = 14.0;
  tr.noise = 1e-6;
  tr.inh_every = 10u;
  tr.jump = 1.0 / 8192.0;
  using clock = std::chrono::steady_clock;
  fit.configure(48000u, {});
  Noise rng(3u);
  double delay = 0.0;
  double inc_total = 0.0;
  double inc_max = 0.0;
  double inc_max_steady = 0.0;
  for (std::size_t k = 0; k < tr.pulses; k++) {
    if (k > 0u && k % tr.inh_every == 0u) {
      delay += tr.jump;
    }
    const double t = 0.3 + k / (1.0 + 14e-6) + delay + 1e-6 * rng.next();
    const auto t0 = clock::now();
    fit.push(t * 48000.0, (k & 1u) ? -1 : 1);
    static_cast<void>(fit.solve_incremental());
    const double us =
        std::chrono::duration<double, std::micro>(clock::now() - t0).count();
    inc_total += us;
    inc_max = std::max(inc_max, us);
    if (k > 40u) {
      inc_max_steady = std::max(inc_max_steady, us);
    }
  }
  const auto t1 = clock::now();
  constexpr int kBatchRuns = 50;
  for (int i = 0; i < kBatchRuns; i++) {
    static_cast<void>(fit.solve());
  }
  const double batch_us =
      std::chrono::duration<double, std::micro>(clock::now() - t1).count() /
      kBatchRuns;
  std::printf("  incremental push+solve: mean %.2f us, max %.2f us (max %.2f "
              "us after warm-up)\n  batch solve() at N = 2048: %.1f us\n",
              inc_total / static_cast<double>(tr.pulses), inc_max,
              inc_max_steady, batch_us);
  double worst = 0.0;
  check(same_result(fit.solve_incremental(), fit.solve(), 1e-4, &worst),
        "2048-pulse train: incremental equals batch");
}

// --------------------------------------------------- streaming pipelines

/** Synthetic LEFT signal: noise, hum, and motor-like pulses. */
std::vector<int32_t> synthetic_motor(double seconds) {
  constexpr double kFs = 48000.0;
  // Onsets on exact integer samples (0.3 s + k s), so an exact watch.
  constexpr std::size_t kOnset = 14400u;
  constexpr std::size_t kStep = 48000u;
  constexpr std::size_t kWidth = 192u; // 4 ms
  std::vector<int32_t> x(static_cast<std::size_t>(seconds * kFs));
  Noise rng(42u);
  for (std::size_t n = 0; n < x.size(); n++) {
    double v =
        10000.0 * rng.next() + 16000.0 * std::sin(2 * kPi * 60 * n / kFs);
    if (n >= kOnset && (n - kOnset) % kStep < kWidth) {
      // Leading spike (decaying) plus a 1024 Hz chopped tail.
      const std::size_t k = (n - kOnset) / kStep;
      const double tp = static_cast<double>((n - kOnset) % kStep) / kFs;
      const double s = (k & 1u) ? -1.0 : 1.0;
      v += s * 600000.0 * std::exp(-tp / 60e-6);
      if (std::fmod(tp, 1.0 / 1024.0) < 0.5 / 1024.0) {
        v += s * 50000.0;
      }
    }
    x[n] = static_cast<int32_t>(std::lround(v));
  }
  return x;
}

void test_motor_block_invariance() {
  std::printf("Motor pipeline: block size does not change the result\n");
  const auto x = synthetic_motor(12.0);
  static quartz::MotorTiming a;
  static quartz::MotorTiming b;
  check(a.configure(48000u, {}) && b.configure(48000u, {}), "configure");
  for (std::size_t i = 0; i < x.size(); i++) {
    a.process(&x[i], 1u); // one sample at a time
  }
  for (std::size_t i = 0; i < x.size(); i += 240u) {
    b.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
  }
  check(a.pulse_count() == 12u && b.pulse_count() == 12u, "12 pulses");
  bool same = a.fit().size() == b.fit().size();
  for (std::size_t i = 0; same && i < a.fit().size(); i++) {
    same = a.fit().time_samples(i) == b.fit().time_samples(i);
  }
  check(same, "bit-identical timestamps for 1- and 240-sample blocks");
  const auto r = b.solve();
  check(r && r->extra_pulses == 0u && !r->clipped, "no extras, no clip");
  if (r) {
    near(r->rate_without_inhibition_s_per_day, 0.0, 0.01,
         "rate of an exact synthetic watch");
  }
}

void test_tone_unwrap() {
  std::printf("Tone tracker: unwrap across blocks, exact rational f\n");
  static quartz::ToneTiming tt;
  struct Case {
    quartz::Rational f;
    double ppm;
    const char *what;
  };
  const std::array<Case, 3> cases = {{
      {{480u, 1u}, 2000.0, "480 Hz +2000 ppm (1.5 rad/block, wraps)"},
      {{1024u, 3u}, 5.0, "1024/3 Hz +5 ppm (fold b = 1125)"},
      {{300u, 1u}, -40.0, "300 Hz -40 ppm"},
  }};
  constexpr uint32_t kFs = 48000u;
  for (const Case &c : cases) {
    check(tt.configure(kFs, {c.f, quartz::ToneTiming::kForkBlockSeconds}),
          "configure");
    const double f = c.f.hz() * (1.0 + 1e-6 * c.ppm);
    std::array<int32_t, 240> blk{};
    std::size_t n = 0;
    for (std::size_t b = 0; b < 10u * kFs / 240u; b++) {
      for (auto &v : blk) {
        v = static_cast<int32_t>(
            std::lround(1e6 * std::sin(2.0 * kPi * f * n / kFs + 0.4)));
        n++;
      }
      tt.process(blk.data(), blk.size());
    }
    const auto r = tt.result();
    check(r.has_value(), "tone result");
    if (r) {
      // f_meas/f_nom - 1 = ppm·1e-6 exactly.
      near(r->rate_s_per_day, 0.0864 * c.ppm, 2e-4, c.what);
    }
  }
}

/**
 * LCD-like spike train: one spike per transition of a square wave, sign
 * alternating. Each spike is a Gaussian (σ = 50 µs), i.e. band-limited, so
 * its sampled harmonics carry the transition time exactly; a spike that
 * starts abruptly on a sample would alias and bias the phase as the edges
 * drift across sample boundaries.
 */
std::vector<int32_t> synthetic_lcd(uint32_t pattern_hz, double ppm,
                                   double seconds) {
  constexpr double kFs = 48000.0;
  std::vector<double> y(static_cast<std::size_t>(seconds * kFs), 0.0);
  const double half_period = 1.0 / (2.0 * pattern_hz * (1.0 + 1e-6 * ppm));
  constexpr double kSigma = 50e-6;
  for (int e = 0;; e++) {
    const double te = 0.0123 + e * half_period;
    if (te >= seconds) {
      break;
    }
    const double s = (e & 1) ? 1.0 : -1.0;
    const auto nc = static_cast<long>(std::lround(te * kFs));
    for (long n = nc - 24; n <= nc + 24; n++) {
      if (n >= 0 && static_cast<std::size_t>(n) < y.size()) {
        const double u = (static_cast<double>(n) / kFs - te) / kSigma;
        y[static_cast<std::size_t>(n)] += s * 1e6 * std::exp(-0.5 * u * u);
      }
    }
  }
  Noise rng(9u);
  std::vector<int32_t> x(y.size());
  for (std::size_t n = 0; n < y.size(); n++) {
    x[n] = static_cast<int32_t>(std::lround(
        y[n] + 300.0 * rng.next() + 5000.0 * std::sin(2 * kPi * 60 * n / kFs)));
  }
  return x;
}

/**
 * Multiplexed (1/commons-duty) drive: 2·commons slots per frame, commons-1
 * spikes per half frame (at the slot boundaries inside it), the sign
 * inverting each half frame. As seen on the bench: a Casio, 2026-12-09, 1/3
 * duty, frame 32768/1152 = 28.44 Hz (six slots of 32768/192 Hz); a G-Shock,
 * 2026-12-10, 1/5 duty, frame 32768/1280 = 25.6 Hz (ten slots of
 * 32768/128 Hz). Same band-limited spikes, noise and hum as synthetic_lcd().
 * {@code weights} (commons-1 entries, default all 1) scales the spikes of
 * each half frame: on a real watch each slot's spike depends on which
 * segments switch there, so equal spikes are self-similar at lags a real
 * pattern is not.
 */
std::vector<int32_t>
synthetic_lcd_multiplexed(uint32_t divider, uint32_t commons, double ppm,
                          double seconds,
                          const std::vector<double> &weights = {}) {
  constexpr double kFs = 48000.0;
  std::vector<double> y(static_cast<std::size_t>(seconds * kFs), 0.0);
  const double frame = divider / (32768.0 * (1.0 + 1e-6 * ppm));
  const double slot = frame / (2.0 * commons);
  constexpr double kSigma = 50e-6;
  for (int h = 0;; h++) {
    const double t_half = 0.0123 + h * 0.5 * frame;
    if (t_half >= seconds) {
      break;
    }
    const double s = (h & 1) ? 1.0 : -1.0;
    for (uint32_t k = 1; k < commons; k++) {
      const double wk = weights.empty() ? 1.0 : weights[k - 1u];
      const double te = t_half + k * slot;
      const auto nc = static_cast<long>(std::lround(te * kFs));
      for (long n = nc - 24; n <= nc + 24; n++) {
        if (n >= 0 && static_cast<std::size_t>(n) < y.size()) {
          const double u = (static_cast<double>(n) / kFs - te) / kSigma;
          y[static_cast<std::size_t>(n)] +=
              s * wk * 1e6 * std::exp(-0.5 * u * u);
        }
      }
    }
  }
  Noise rng(11u);
  std::vector<int32_t> x(y.size());
  for (std::size_t n = 0; n < y.size(); n++) {
    x[n] = static_cast<int32_t>(std::lround(
        y[n] + 300.0 * rng.next() + 5000.0 * std::sin(2 * kPi * 60 * n / kFs)));
  }
  return x;
}

/**
 * Non-power-of-two frames: 1/3 duty at 32768/1152 (the bench Casio) and
 * 32768/768; 1/5 duty at 32768/1280 (the bench G-Shock), 32768/640 and
 * 32768/320.
 */
void test_lcd_crystal_dividers() {
  std::printf("LCD pipeline: multiplexed frames at 32768/N Hz, N not 2^k\n");
  static quartz::LcdTiming lt;
  struct Case {
    uint32_t divider;
    uint32_t commons;
  };
  for (const Case c : {Case{1152u, 3u}, Case{768u, 3u}, Case{1280u, 5u},
                       Case{640u, 5u}, Case{320u, 5u}}) {
    const uint32_t div = c.divider;
    const auto x = synthetic_lcd_multiplexed(div, c.commons, 3.0, 20.0);
    check(lt.configure(48000u), "configure");
    for (std::size_t i = 0; i < x.size(); i += 240u) {
      lt.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
    }
    const auto r = lt.result();
    char what[80];
    std::snprintf(what, sizeof what, "pattern 32768/%u Hz detected", div);
    check(r.pattern.num == 32768u && r.pattern.den == div &&
              r.status == quartz::LcdStatus::kTracking,
          what);
    std::printf("    pattern %u/%u (%u Hz shown), status %s\n", r.pattern.num,
                r.pattern.den, r.pattern_hz, quartz::to_string(r.status));
    if (r.rate) {
      std::snprintf(what, sizeof what, "32768/%u Hz frame, +3 ppm (s/d)", div);
      near(r.rate->rate_s_per_day, 0.2592, 0.002, what);
    } else {
      check(false, "LCD rate available");
    }
  }
}

/**
 * Interference on an even harmonic (the bench G-Shock, 2026-12-10): a
 * ~462 Hz component on k = 18 of 25.6 Hz, fading over the first seconds,
 * outranked every odd harmonic on the block the harmonics are chosen on.
 * The drive has no even harmonics, so ranking odd k only must ignore it.
 */
void test_lcd_even_interference() {
  std::printf("LCD pipeline: fading interference on an even harmonic\n");
  static quartz::LcdTiming lt;
  auto x = synthetic_lcd_multiplexed(1280u, 5u, 3.0, 20.0);
  constexpr double kFs = 48000.0;
  for (std::size_t n = 0; n < x.size(); n++) {
    const double t = static_cast<double>(n) / kFs;
    x[n] += static_cast<int32_t>(
        std::lround(3e5 * std::exp(-t / 4.0) * std::sin(2 * kPi * 462.36 * t)));
  }
  check(lt.configure(48000u), "configure");
  for (std::size_t i = 0; i < x.size(); i += 240u) {
    lt.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
  }
  const auto r = lt.result();
  check(r.pattern.den == 1280u, "pattern 32768/1280 Hz detected");
  if (r.rate) {
    bool odd = r.rate->harmonic_count > 0u;
    std::printf("    harmonics");
    for (std::size_t i = 0; i < r.rate->harmonic_count; i++) {
      std::printf(" %u", r.rate->harmonics[i]);
      odd = odd && (r.rate->harmonics[i] % 2u) == 1u;
    }
    std::printf("\n");
    check(odd, "only odd harmonics tracked");
    near(r.rate->rate_s_per_day, 0.2592, 0.002,
         "32768/1280 Hz frame with interference, +3 ppm (s/d)");
  } else {
    check(false, "LCD rate available");
  }
}

/**
 * Mains harmonics (60.01 Hz × 5, 7, 9, 13, as on the bench G-Shock
 * recording, 2026-12-10), amplitude {@code amp} codes each, plus noise.
 * At 3e4 against the weighted 1/5-duty pattern below, r at the true lag
 * falls to about 0.77: under the strong threshold, inside the fallback.
 */
std::vector<int32_t> lcd_hum(double amp, std::size_t n) {
  constexpr double kFs = 48000.0;
  Noise rng(23u);
  std::vector<int32_t> x(n);
  for (std::size_t i = 0; i < n; i++) {
    const double t = static_cast<double>(i) / kFs;
    double v = 3000.0 * rng.next();
    for (int m : {5, 7, 9, 13}) {
      v += amp * std::sin(2 * kPi * 60.01 * m * t + m);
    }
    x[i] = static_cast<int32_t>(std::lround(v));
  }
  return x;
}

/** @return Index of divider {@code div} in the candidate list. */
std::size_t lcd_candidate_index(uint32_t div) {
  const auto &d = quartz::LcdTiming::kCandidateDividers;
  for (std::size_t i = 0; i < d.size(); i++) {
    if (d[i] == div) {
      return i;
    }
  }
  return d.size();
}

/**
 * Weak-pattern fallback: a pattern under hum strong enough that no
 * candidate reaches 0.8 is still found when it is unambiguous; hum alone
 * and a single tone are not taken for a pattern.
 */
void test_lcd_weak_pattern() {
  std::printf("LCD pipeline: weak pattern under hum, and hum alone\n");
  static quartz::LcdTiming lt;
  const auto run = [](const std::vector<int32_t> &x) {
    check(lt.configure(48000u), "configure");
    for (std::size_t i = 0; i < x.size(); i += 240u) {
      lt.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
    }
    return lt.result();
  };
  {
    auto x =
        synthetic_lcd_multiplexed(1280u, 5u, 3.0, 20.0, {1.0, -0.35, 0.6, 0.2});
    const auto hum = lcd_hum(3e4, x.size());
    for (std::size_t i = 0; i < x.size(); i++) {
      x[i] += hum[i];
    }
    const auto r = run(x);
    const double r1280 =
        static_cast<double>(r.autocorr[lcd_candidate_index(1280u)]);
    std::printf("    r(32768/1280) = %.3f, pattern %u/%u, status %s\n", r1280,
                r.pattern.num, r.pattern.den, quartz::to_string(r.status));
    check(r1280 < quartz::LcdTiming::kPeriodThreshold &&
              r1280 >= quartz::LcdTiming::kWeakFloor,
          "the hum puts r between the weak floor and 0.8");
    check(r.pattern.den == 1280u && r.status == quartz::LcdStatus::kTracking,
          "weak pattern 32768/1280 Hz detected");
    if (r.rate) {
      std::printf("    harmonics");
      for (std::size_t i = 0; i < r.rate->harmonic_count; i++) {
        std::printf(" %u", r.rate->harmonics[i]);
      }
      std::printf("\n");
      /* Looser than the clean cases: the 540.09 Hz hum line is 2.5 Hz from
       * k = 21 (537.6 Hz), inside a 0.5 s block's resolution, and its
       * leakage both inflates k = 21 in the ranking and bends its phase
       * (about +0.02 s/d here). The bench recordings, with and without
       * hum, agreed within 0.03 s/d. */
      near(r.rate->rate_s_per_day, 0.2592, 0.05,
           "weak 32768/1280 Hz frame under hum, +3 ppm (s/d)");
    } else {
      check(false, "LCD rate available");
    }
  }
  {
    const auto r = run(lcd_hum(3e4, 48000u * 3u));
    check(r.status == quartz::LcdStatus::kNoPattern, "hum alone: no pattern");
  }
  {
    std::vector<int32_t> x(48000u * 3u);
    for (std::size_t i = 0; i < x.size(); i++) {
      x[i] = static_cast<int32_t>(
          std::lround(2e5 * std::sin(2 * kPi * 438.85 * i / 48000.0)));
    }
    /* 438.85 Hz: r peaks at about 0.63, below the strong threshold, so
     * this exercises the fallback's margin test. */
    const auto r = run(x);
    float r_max = -1.f;
    for (const float v : r.autocorr) {
      r_max = std::max(r_max, v);
    }
    check(r_max < quartz::LcdTiming::kPeriodThreshold &&
              r_max >= quartz::LcdTiming::kWeakFloor,
          "the tone's best r lies in the fallback's range");
    check(r.status == quartz::LcdStatus::kNoPattern, "single tone: no pattern");
  }
}

void test_lcd_candidates() {
  std::printf("LCD pipeline: 128 and 16 Hz patterns (not in the vectors)\n");
  static quartz::LcdTiming lt;
  for (uint32_t hz : {128u, 16u}) {
    // 20 s at 0.5 pF-like spikes: noise-limited sigma ~0.0003 s/d at 16 Hz.
    const auto x = synthetic_lcd(hz, 3.0, 20.0);
    check(lt.configure(48000u), "configure");
    for (std::size_t i = 0; i < x.size(); i += 240u) {
      lt.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
    }
    const auto r = lt.result();
    char what[64];
    std::snprintf(what, sizeof what, "pattern %u Hz detected", hz);
    check(r.pattern_hz == hz && r.status == quartz::LcdStatus::kTracking, what);
    if (r.rate) {
      std::snprintf(what, sizeof what, "%u Hz pattern, +3 ppm (s/d)", hz);
      near(r.rate->rate_s_per_day, 0.2592, 0.002, what);
    } else {
      check(false, "LCD rate available");
    }
  }
}

// --------------------------------------------------------- variant reuse

static_assert(std::is_nothrow_default_constructible_v<quartz::MotorTiming>,
              "MotorTiming must be noexcept default-constructible");
static_assert(std::is_nothrow_default_constructible_v<quartz::LcdTiming>,
              "LcdTiming must be noexcept default-constructible");
static_assert(std::is_nothrow_default_constructible_v<quartz::ToneTiming>,
              "ToneTiming must be noexcept default-constructible");

/** The Phase 3 storage: one pipeline at a time, in place. */
using Engine = std::variant<std::monostate, quartz::MotorTiming,
                            quartz::LcdTiming, quartz::ToneTiming>;

/** Feeds a signal in 240-frame blocks. */
template <typename Pipeline>
void feed(Pipeline &p, const std::vector<int32_t> &x) {
  for (std::size_t i = 0; i < x.size(); i += 240u) {
    p.process(&x[i], std::min<std::size_t>(240u, x.size() - i));
  }
}

/** A clean sine tone as codes. */
std::vector<int32_t> synthetic_tone(double hz, double seconds) {
  std::vector<int32_t> x(static_cast<std::size_t>(seconds * 48000.0));
  for (std::size_t n = 0; n < x.size(); n++) {
    x[n] = static_cast<int32_t>(
        std::lround(1e6 * std::sin(2.0 * kPi * hz * n / 48000.0 + 0.4)));
  }
  return x;
}

void test_variant_cycle() {
  std::printf("std::variant reuse: Motor -> LCD -> Tone, twice\n");
  const auto motor_x = synthetic_motor(12.0);
  const auto lcd_x = synthetic_lcd(64u, 3.0, 20.0);
  const auto tone_x = synthetic_tone(480.0 * (1.0 + 5e-6), 10.0);
  const quartz::ToneTiming::Config tone_cfg{
      {480u, 1u}, quartz::ToneTiming::kForkBlockSeconds};

  // Reference results from stand-alone instances.
  static quartz::MotorTiming ref_m;
  static quartz::LcdTiming ref_l;
  static quartz::ToneTiming ref_t;
  check(ref_m.configure(48000u, {}) && ref_l.configure(48000u) &&
            ref_t.configure(48000u, tone_cfg),
        "configure stand-alone pipelines");
  feed(ref_m, motor_x);
  feed(ref_l, lcd_x);
  feed(ref_t, tone_x);
  const auto want_m = ref_m.solve();
  const auto want_l = ref_l.result().rate;
  const auto want_t = ref_t.result();
  check(want_m && want_l && want_t, "stand-alone results exist");
  if (!want_m || !want_l || !want_t) {
    return;
  }

  static Engine engine; // starts as std::monostate
  std::printf("  sizeof(Engine) = %zu bytes\n", sizeof(Engine));
  for (int round = 0; round < 2; round++) {
    auto &m = engine.emplace<quartz::MotorTiming>();
    check(m.configure(48000u, {}), "motor configure in variant");
    feed(m, motor_x);
    const auto got_m = m.solve();
    check(got_m && m.pulse_count() == 12u &&
              got_m->rate_without_inhibition_s_per_day ==
                  want_m->rate_without_inhibition_s_per_day,
          "motor in variant: 12 pulses, identical rate");

    auto &l = engine.emplace<quartz::LcdTiming>();
    check(l.configure(48000u), "LCD configure in variant");
    feed(l, lcd_x);
    const auto got_l = l.result();
    check(got_l.pattern_hz == 64u && got_l.rate &&
              got_l.rate->rate_s_per_day == want_l->rate_s_per_day,
          "LCD in variant: 64 Hz, identical rate");

    auto &t = engine.emplace<quartz::ToneTiming>();
    check(t.configure(48000u, tone_cfg), "tone configure in variant");
    feed(t, tone_x);
    const auto got_t = t.result();
    check(got_t && got_t->rate_s_per_day == want_t->rate_s_per_day,
          "tone in variant: identical rate");
    if (got_l.rate && got_t) {
      std::printf("  round %d: motor %+.5f  lcd %+.5f  tone %+.5f s/d\n", round,
                  got_m ? got_m->rate_without_inhibition_s_per_day : 0.0,
                  got_l.rate->rate_s_per_day, got_t->rate_s_per_day);
    }
  }
  near(want_l->rate_s_per_day, 0.2592, 0.002, "LCD 64 Hz +3 ppm (s/d)");
  near(want_t->rate_s_per_day, 0.432, 2e-4, "tone 480 Hz +5 ppm (s/d)");
  engine.emplace<std::monostate>();
}

// ---------------------------------------------------------- calibration

void test_ppm() {
  std::printf("Calibration helper\n");
  // Exact watch, board clock fast by 1 ppm: the watch's 1 s period lasts
  // 1 + 1e-6 board seconds and reads as losing.
  const double board = quartz::rate_s_per_day(1.0, 1.0 + 1e-6);
  near(board, -0.0864, 1e-6, "exact watch on a +1 ppm board reads -0.0864");
  near(quartz::apply_timebase_ppm(board, 1.0), 0.0, 1e-9,
       "apply_timebase_ppm(+1 ppm) restores 0");
  near(quartz::apply_timebase_ppm(0.5, 0.0), 0.5, 0.0, "0 ppm is identity");
  near(quartz::apply_timebase_ppm(0.0, -2.0), -0.1728, 1e-9,
       "board slow by 2 ppm: subtract 0.1728");
}

} // namespace

int main() {
  test_hpf_coefficients();
  test_hpf_magnitude();
  test_lpf_notch_coefficients();
  test_motor_filter_response();
  test_motor_settle();
  test_lead_lobe();
  test_bench_interference();
  test_reduce_ratio();
  test_goertzel_phase();
  test_unwrap();
  test_threshold_timestamp();
  test_xcorr();
  test_motor_fit();
  test_incremental_random();
  test_long_gate_boundary();
  test_incremental_overflow();
  test_incremental_step_change();
  test_incremental_timing();
  test_motor_block_invariance();
  test_tone_unwrap();
  test_lcd_candidates();
  test_lcd_crystal_dividers();
  test_lcd_even_interference();
  test_lcd_weak_pattern();
  test_variant_cycle();
  test_ppm();
  std::printf("\n%s: %d failure(s)\n", g_failures == 0 ? "PASS" : "FAIL",
              g_failures);
  return g_failures == 0 ? 0 : 1;
}
