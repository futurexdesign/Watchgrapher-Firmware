/**
 * @file beat_fit.cpp
 * @brief Least-squares beat timing fit.
 *
 * @see mechanical/beat_fit.h
 */

#include "mechanical/beat_fit.h"

#include <math.h>

namespace {

uint32_t ring_index(const beat_fit_t *f, uint32_t i) {
  return (f->head + i) % BEAT_FIT_CAP;
}

void start_at(beat_fit_t *f, double t, double nominal) {
  f->origin = t;
  f->grid_origin = t;
  f->k_base = 0;
  f->nominal = nominal;
  f->head = 0;
  f->n = 1;
  f->k[0] = 0;
  f->u[0] = 0.f;
  f->last_k = 0;
  f->last_t = t;
  f->rejects = 0;
}

/** Drops the oldest point and rebases the rest on the new oldest point. */
void drop_oldest(beat_fit_t *f) {
  f->head = (f->head + 1u) % BEAT_FIT_CAP;
  f->n--;
  const int32_t k0 = f->k[f->head];
  const float u0 = f->u[f->head];
  f->origin += static_cast<double>(k0) * f->nominal + static_cast<double>(u0);
  for (uint32_t i = 0; i < f->n; i++) {
    const uint32_t j = ring_index(f, i);
    f->k[j] -= k0;
    f->u[j] -= u0;
  }
  f->last_k -= k0;
  f->k_base += k0;
}

/**
 * Fills {@code pt} (if any) for a point at grid-absolute index {@code k_abs}.
 */
void set_point(const beat_fit_t *f, beat_fit_point_t *pt, int32_t k_abs,
               double t) {
  if (!pt) {
    return;
  }
  pt->valid = true;
  pt->k = k_abs;
  pt->rel = t - f->grid_origin;
  pt->nominal = f->nominal;
  pt->u = pt->rel - static_cast<double>(k_abs) * f->nominal;
}

/** {@code (-1)^k} as +1 / -1. */
float parity(int32_t k) { return (k & 1) ? -1.f : 1.f; }

/**
 * Fits u = a + d*k + c*s over points where {@code use[i]} is set (all if
 * {@code use} is null). Centred two-pass sums keep float error small.
 *
 * @return Number of points used.
 */
uint32_t fit(const beat_fit_t *f, const bool *use, float *d, float *c,
             bool *alt_valid) {
  uint32_t m = 0;
  float kbar = 0.f, sbar = 0.f, ubar = 0.f;
  for (uint32_t i = 0; i < f->n; i++) {
    if (use && !use[i]) {
      continue;
    }
    const uint32_t j = ring_index(f, i);
    kbar += static_cast<float>(f->k[j]);
    sbar += parity(f->k[j]);
    ubar += f->u[j];
    m++;
  }
  if (m < 2u) {
    *d = 0.f;
    *c = 0.f;
    *alt_valid = false;
    return m;
  }
  const float inv_m = 1.f / static_cast<float>(m);
  kbar *= inv_m;
  sbar *= inv_m;
  ubar *= inv_m;

  float skk = 0.f, sss = 0.f, sks = 0.f, sku = 0.f, ssu = 0.f;
  for (uint32_t i = 0; i < f->n; i++) {
    if (use && !use[i]) {
      continue;
    }
    const uint32_t j = ring_index(f, i);
    const float dk = static_cast<float>(f->k[j]) - kbar;
    const float ds = parity(f->k[j]) - sbar;
    const float du = f->u[j] - ubar;
    skk += dk * dk;
    sss += ds * ds;
    sks += dk * ds;
    sku += dk * du;
    ssu += ds * du;
  }

  const float det = skk * sss - sks * sks;
  /* Both parities present (and not perfectly confounded with k) → 2-param. */
  if (sss > 0.1f * static_cast<float>(m) && det > 1e-6f * skk * sss) {
    *d = (sku * sss - ssu * sks) / det;
    *c = (ssu * skk - sku * sks) / det;
    *alt_valid = true;
  } else {
    *d = skk > 0.f ? sku / skk : 0.f;
    *c = 0.f;
    *alt_valid = false;
  }
  return m;
}

} // namespace

void beat_fit_reset(beat_fit_t *f) {
  f->n = 0;
  f->head = 0;
  f->rejects = 0;
}

beat_fit_push_result_t beat_fit_push(beat_fit_t *f, double t,
                                     double nominal_half_period,
                                     double max_span, beat_fit_point_t *pt) {
  if (pt) {
    *pt = {};
  }
  if (nominal_half_period <= 0.0) {
    return BEAT_FIT_REJECTED;
  }
  if (f->n == 0u || nominal_half_period != f->nominal) {
    start_at(f, t, nominal_half_period);
    set_point(f, pt, 0, t);
    return BEAT_FIT_STARTED;
  }

  const double steps = (t - f->last_t) / f->nominal;
  const double whole = floor(steps + 0.5);
  const auto grid_err = static_cast<float>(fabs(steps - whole));
  if (whole > static_cast<double>(BEAT_FIT_MAX_GAP)) {
    start_at(f, t, nominal_half_period);
    set_point(f, pt, 0, t);
    return BEAT_FIT_STARTED;
  }
  if (whole < 1.0 || grid_err > BEAT_FIT_MAX_GRID_ERR) {
    if (++f->rejects >= BEAT_FIT_MAX_REJECTS) {
      start_at(f, t, nominal_half_period);
      set_point(f, pt, 0, t);
      return BEAT_FIT_STARTED;
    }
    set_point(f, pt, f->last_k + static_cast<int32_t>(whole) + f->k_base, t);
    return BEAT_FIT_REJECTED;
  }
  f->rejects = 0;

  if (f->n == BEAT_FIT_CAP) {
    drop_oldest(f);
  }
  const int32_t k = f->last_k + static_cast<int32_t>(whole);
  const uint32_t j = ring_index(f, f->n);
  f->k[j] = k;
  f->u[j] =
      static_cast<float>(t - (f->origin + static_cast<double>(k) * f->nominal));
  f->n++;
  f->last_k = k;
  f->last_t = t;
  const int32_t k_abs = k + f->k_base; /* before any rebase below */
  set_point(f, pt, k_abs, t);

  /* The oldest point is always rebased to k = 0, u = 0, i.e. at origin. */
  while (f->n > 1u && t - f->origin > max_span) {
    drop_oldest(f);
  }
  return BEAT_FIT_ACCEPTED;
}

int32_t beat_fit_predict_k(const beat_fit_t *f, double t,
                           double nominal_half_period, bool *new_grid) {
  *new_grid = true;
  if (nominal_half_period <= 0.0 || f->n == 0u ||
      nominal_half_period != f->nominal) {
    return 0;
  }
  const double steps = (t - f->last_t) / f->nominal;
  const double whole = floor(steps + 0.5);
  if (whole > static_cast<double>(BEAT_FIT_MAX_GAP)) {
    return 0;
  }
  const auto grid_err = static_cast<float>(fabs(steps - whole));
  if (whole < 1.0 || grid_err > BEAT_FIT_MAX_GRID_ERR) {
    if (f->rejects + 1u >= BEAT_FIT_MAX_REJECTS) {
      return 0;
    }
    /* A reject reports the slot nearest to the last accepted point. */
    *new_grid = false;
    return f->last_k + static_cast<int32_t>(whole) + f->k_base;
  }
  *new_grid = false;
  return f->last_k + static_cast<int32_t>(whole) + f->k_base;
}

void beat_fit_shift_points(beat_fit_t *f, double offset_even,
                           double offset_odd) {
  if (f->n == 0u) {
    return;
  }
  auto offset_of = [&](int32_t k_window) {
    return ((k_window + f->k_base) & 1) != 0 ? offset_odd : offset_even;
  };
  const double off0 = offset_of(f->k[f->head]);
  for (uint32_t i = 0; i < f->n; i++) {
    const uint32_t j = ring_index(f, i);
    f->u[j] += static_cast<float>(offset_of(f->k[j]) - off0);
  }
  f->origin += off0;
  f->grid_origin += offset_even;
  f->last_t += offset_of(f->last_k);
}

double beat_fit_residual(const beat_fit_t *f, const beat_fit_result_t &r,
                         double t) {
  if (f->n == 0u) {
    return 0.0;
  }
  const double whole = floor((t - f->last_t) / f->nominal + 0.5);
  const auto k = f->last_k + static_cast<int32_t>(whole);
  const double u = t - (f->origin + static_cast<double>(k) * f->nominal);
  const double line = static_cast<double>(r.intercept) +
                      static_cast<double>(r.half_period_delta) * k +
                      static_cast<double>(r.alt_offset) * parity(k);
  return u - line;
}

double beat_fit_span(const beat_fit_t *f) {
  /* The oldest point is always rebased to sit exactly at origin. */
  return f->n > 1u ? f->last_t - f->origin : 0.0;
}

bool beat_fit_solve(const beat_fit_t *f, beat_fit_result_t *out) {
  *out = {};
  if (f->n < BEAT_FIT_MIN_POINTS) {
    return false;
  }

  float d = 0.f, c = 0.f;
  bool alt = false;
  fit(f, nullptr, &d, &c, &alt);

  /* Residuals of the first fit; intercept from the means. */
  auto residuals = [&](const bool *use, float dd, float cc, float *r,
                       float *rms, float *intercept) {
    float kbar = 0.f, sbar = 0.f, ubar = 0.f;
    uint32_t m = 0;
    for (uint32_t i = 0; i < f->n; i++) {
      if (use && !use[i]) {
        continue;
      }
      const uint32_t j = ring_index(f, i);
      kbar += static_cast<float>(f->k[j]);
      sbar += parity(f->k[j]);
      ubar += f->u[j];
      m++;
    }
    const float inv_m = m ? 1.f / static_cast<float>(m) : 0.f;
    const float a = (ubar - dd * kbar - cc * sbar) * inv_m;
    *intercept = a;
    float ss = 0.f;
    for (uint32_t i = 0; i < f->n; i++) {
      const uint32_t j = ring_index(f, i);
      r[i] = f->u[j] -
             (a + dd * static_cast<float>(f->k[j]) + cc * parity(f->k[j]));
      if (!use || use[i]) {
        ss += r[i] * r[i];
      }
    }
    *rms = m ? sqrtf(ss * inv_m) : 0.f;
  };

  static float r[BEAT_FIT_CAP];
  static bool use[BEAT_FIT_CAP];
  float rms = 0.f;
  float a = 0.f;
  residuals(nullptr, d, c, r, &rms, &a);

  const float gate = fmaxf(3.5f * rms, 1.f);
  uint32_t kept = 0;
  for (uint32_t i = 0; i < f->n; i++) {
    use[i] = fabsf(r[i]) <= gate;
    kept += use[i] ? 1u : 0u;
  }
  uint32_t m = f->n;
  if (kept < f->n && kept >= BEAT_FIT_MIN_POINTS) {
    m = fit(f, use, &d, &c, &alt);
    residuals(use, d, c, r, &rms, &a);
  }

  out->half_period = f->nominal + static_cast<double>(d);
  out->half_period_delta = d;
  out->alt_offset = c;
  out->intercept = a;
  out->resid_rms = rms;
  out->points = m;
  out->alt_valid = alt;
  return true;
}

void beat_sums_clear(beat_sums_t *b) { *b = beat_sums_t{}; }

void beat_sums_add(beat_sums_t *b, int32_t k, int32_t s, double t) {
  const auto kd = static_cast<double>(k);
  const auto sd = static_cast<double>(s);
  b->n++;
  b->sk += kd;
  b->skk += kd * kd;
  b->ss += sd;
  b->sks += kd * sd;
  b->st += t;
  b->skt += kd * t;
  b->sst += sd * t;
}

void beat_sums_merge(beat_sums_t *b, const beat_sums_t &o) {
  b->n += o.n;
  b->sk += o.sk;
  b->skk += o.skk;
  b->ss += o.ss;
  b->sks += o.sks;
  b->st += o.st;
  b->skt += o.skt;
  b->sst += o.sst;
}

void beat_sums_rebase(beat_sums_t *b, int32_t dk, double dt) {
  const auto n = static_cast<double>(b->n);
  const auto k = static_cast<double>(dk);
  /* Every right-hand side uses the old sums; assign in dependency order. */
  const double skt = b->skt - dt * b->sk - k * b->st + n * k * dt;
  const double skk = b->skk - 2.0 * k * b->sk + n * k * k;
  b->skt = skt;
  b->skk = skk;
  b->sks -= k * b->ss;
  b->sst -= dt * b->ss;
  b->sk -= n * k;
  b->st -= n * dt;
}

void beat_sums_shift_sides(beat_sums_t *b, double off_even, double off_odd) {
  const auto n = static_cast<double>(b->n);
  const double n_even = 0.5 * (n + b->ss);
  const double n_odd = 0.5 * (n - b->ss);
  const double k_even = 0.5 * (b->sk + b->sks);
  const double k_odd = 0.5 * (b->sk - b->sks);
  b->st += off_even * n_even + off_odd * n_odd;
  b->skt += off_even * k_even + off_odd * k_odd;
  b->sst += off_even * n_even - off_odd * n_odd;
}

bool beat_sums_solve(const beat_sums_t &b, beat_sums_result_t *out) {
  *out = {};
  out->points = b.n;
  if (b.n < 2u) {
    return false;
  }
  const auto n = static_cast<double>(b.n);
  /* Centred sums: the means are subtracted once, in double. */
  const double skk = b.skk - b.sk * b.sk / n;
  const double sss = n - b.ss * b.ss / n;
  const double sks = b.sks - b.sk * b.ss / n;
  const double skt = b.skt - b.sk * b.st / n;
  const double sst = b.sst - b.ss * b.st / n;
  if (!(skk > 0.0)) {
    return false;
  }
  const double det = skk * sss - sks * sks;
  double p = 0.0, c = 0.0;
  /* Same rule as fit(): both parities, and not confounded with k. */
  if (sss > 0.1 * n && det > 1e-6 * skk * sss) {
    p = (skt * sss - sst * sks) / det;
    c = (sst * skk - skt * sks) / det;
    out->alt_valid = true;
  } else {
    p = skt / skk;
  }
  out->half_period = p;
  out->alt_offset = c;
  out->intercept = (b.st - p * b.sk - c * b.ss) / n;
  return true;
}

namespace {

/** Ring slot of block number {@code block} (block numbers are not negative). */
uint32_t span_slot(int32_t block) {
  return static_cast<uint32_t>(block) % kBeatSpanBlockCap;
}

/** Applies {@code fn} to every block held, oldest first. */
template <typename Fn> void span_each(beat_span_t *s, Fn fn) {
  for (int32_t b = s->first; b <= s->last; b++) {
    fn(&s->blocks[span_slot(b)]);
  }
}

/**
 * Sums blocks {@code lo..hi} (clipped to what the ring holds).
 *
 * @return Beats summed.
 */
uint32_t span_sum_range(const beat_span_t *s, int32_t lo, int32_t hi,
                        beat_sums_t *out) {
  *out = beat_sums_t{};
  if (lo < s->first) {
    lo = s->first;
  }
  if (hi > s->last) {
    hi = s->last;
  }
  for (int32_t b = lo; b <= hi; b++) {
    beat_sums_merge(out, s->blocks[span_slot(b)]);
  }
  return out->n;
}

} // namespace

void beat_span_reset(beat_span_t *s) {
  for (beat_sums_t &b : s->blocks) {
    b = beat_sums_t{};
  }
  s->started = false;
  s->first = 0;
  s->last = 0;
  s->k0 = 0;
  s->t0 = 0.0;
}

void beat_span_add(beat_span_t *s, int32_t block, int32_t k_abs, double t) {
  if (block < 0) {
    block = 0;
  }
  if (!s->started) {
    s->started = true;
    s->first = block;
    s->last = block;
    s->k0 = k_abs;
    s->t0 = t;
  } else if (block > s->last) {
    const int32_t gap = block - s->last;
    if (gap >= static_cast<int32_t>(kBeatSpanBlockCap)) {
      for (beat_sums_t &b : s->blocks) {
        b = beat_sums_t{};
      }
      s->first = block;
    } else {
      for (int32_t b = s->last + 1; b <= block; b++) {
        s->blocks[span_slot(b)] = beat_sums_t{};
      }
    }
    s->last = block;
    const auto cap = static_cast<int32_t>(kBeatSpanBlockCap);
    if (s->last - s->first + 1 > cap) {
      s->first = s->last - cap + 1;
    }
  }
  if (k_abs - s->k0 > kBeatSpanRebaseBeats) {
    const int32_t dk = k_abs - s->k0;
    const double dt = t - s->t0;
    span_each(s, [&](beat_sums_t *b) { beat_sums_rebase(b, dk, dt); });
    s->k0 = k_abs;
    s->t0 = t;
  }
  /* The newest block is now at least block: a late beat joins it. */
  beat_sums_add(&s->blocks[span_slot(s->last)], k_abs - s->k0,
                (k_abs & 1) != 0 ? -1 : 1, t - s->t0);
}

void beat_span_shift_sides(beat_span_t *s, double off_even, double off_odd) {
  if (!s->started) {
    return;
  }
  span_each(
      s, [&](beat_sums_t *b) { beat_sums_shift_sides(b, off_even, off_odd); });
}

void beat_span_discard_through(beat_span_t *s, int32_t block) {
  if (!s->started || block < s->first) {
    return;
  }
  if (block >= s->last) {
    beat_span_reset(s); /* everything held is older: start over */
    return;
  }
  for (int32_t b = s->first; b <= block; b++) {
    s->blocks[span_slot(b)] = beat_sums_t{};
  }
  s->first = block + 1;
}

bool beat_span_sum(const beat_span_t *s, uint32_t complete_blocks,
                   beat_sums_t *out) {
  *out = beat_sums_t{};
  if (!s->started) {
    return false;
  }
  if (complete_blocks > kBeatSpanMaxBlocks) {
    complete_blocks = kBeatSpanMaxBlocks;
  }
  span_sum_range(s, s->last - static_cast<int32_t>(complete_blocks), s->last,
                 out);
  return true;
}

uint32_t beat_span_windows(const beat_span_t *s, uint32_t complete_blocks,
                           uint32_t min_beats, beat_span_window_t *out,
                           uint32_t cap) {
  if (!s->started) {
    return 0;
  }
  if (complete_blocks > kBeatSpanMaxBlocks) {
    complete_blocks = kBeatSpanMaxBlocks;
  }
  if (cap > kBeatSpanMaxWindows) {
    cap = kBeatSpanMaxWindows;
  }
  /* Windows end on the newest complete block; the open block is left out. */
  const int32_t newest = s->last - 1;
  const int32_t oldest_allowed =
      newest - static_cast<int32_t>(complete_blocks) + 1;
  const int32_t lowest = oldest_allowed > s->first ? oldest_allowed : s->first;
  uint32_t n = 0;
  const auto width = static_cast<int32_t>(kBeatSpanWindowBlocks);
  for (uint32_t i = 0; n < cap; i++) {
    const int32_t hi = newest - static_cast<int32_t>(i * kBeatSpanGroupBlocks);
    const int32_t lo = hi - width + 1;
    if (lo < lowest) {
      break;
    }
    beat_sums_t sum;
    beat_sums_result_t r;
    if (span_sum_range(s, lo, hi, &sum) >= min_beats &&
        beat_sums_solve(sum, &r)) {
      out[n].half_period = r.half_period;
      out[n].independent = (i & 1u) == 0u;
      n++;
    }
  }
  return n;
}

void beat_span_rate_stats(const double *rate, const bool *independent,
                          uint32_t n, beat_span_stats_t *out) {
  *out = {};
  if (n > kBeatSpanMaxWindows) {
    n = kBeatSpanMaxWindows;
  }
  out->windows = n;
  double sorted[kBeatSpanMaxWindows];
  double sum = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    sorted[i] = rate[i];
    if (independent[i]) {
      out->independent++;
      sum += rate[i];
    }
  }
  if (out->independent >= 2u) {
    const double mean = sum / static_cast<double>(out->independent);
    double ss = 0.0;
    for (uint32_t i = 0; i < n; i++) {
      if (independent[i]) {
        ss += (rate[i] - mean) * (rate[i] - mean);
      }
    }
    const auto m = static_cast<double>(out->independent);
    out->uncertainty = sqrt(ss / (m - 1.0) / m);
    out->uncertainty_valid = true;
  }
  if (n >= 2u) {
    /* Insertion sort: at most 11 values. */
    for (uint32_t i = 1; i < n; i++) {
      const double key = sorted[i];
      auto j = static_cast<int32_t>(i) - 1;
      while (j >= 0 && sorted[j] > key) {
        sorted[j + 1] = sorted[j];
        j--;
      }
      sorted[j + 1] = key;
    }
    auto percentile = [&](double q) {
      const double pos = q * static_cast<double>(n - 1u);
      const auto lo = static_cast<uint32_t>(pos);
      const uint32_t hi = lo + 1u < n ? lo + 1u : lo;
      return sorted[lo] +
             (pos - static_cast<double>(lo)) * (sorted[hi] - sorted[lo]);
    };
    out->p5 = percentile(0.05);
    out->p95 = percentile(0.95);
    out->spread_valid = true;
  }
}
