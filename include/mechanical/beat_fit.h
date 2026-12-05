/**
 * @file beat_fit.h
 * @brief Least-squares beat timing: rate and beat error from tick timestamps.
 *
 * Each accepted tick is assigned an integer half-beat number {@code k} on the
 * nominal grid (so missed ticks leave gaps rather than doubling an interval)
 * and the window is fitted with
 *
 *   t_k = a + P * k + c * (-1)^k
 *
 * where {@code P} is the measured half-period and {@code c} the TIC/TAC
 * offset. Rate follows from {@code P} against the nominal half-period, and
 * beat error is {@code 2|c|}. Fitting many beats instead of taking medians of
 * whole-sample intervals gives sub-sample resolution: a 1-sample step at
 * 24 kHz on one 28,800 A/h period is ~167 ppm (~14 s/d), while the fit over a
 * few seconds resolves well under 1 s/d.
 *
 * Timestamps are stored as small float offsets from the nominal grid (rebased
 * on the oldest point), so the solve runs in single precision on the M33 FPU
 * without losing sub-sample resolution on long runs.
 *
 * <b>Span fit (item 5 of {@code docs/plans/TIMING_ENGINE_PLAN.md}).</b> The
 * same model is linear least squares, so the exact fit over any set of beats
 * follows from a handful of sums ({@link beat_sums_t}). {@link beat_span_t}
 * keeps one such record per 1 s block of a stretch in a fixed ring, and the
 * rate over the averaging span is one solve of the summed blocks, with no
 * point storage. Two adjacent 5 s groups of blocks give a 10 s window rate;
 * {@link beat_span_rate_stats} turns the window rates into the uncertainty
 * and the 5-95 % spread.
 *
 * Pure C++ (no Arduino / Pico SDK) so it is host-testable.
 *
 * @see mechanical/beat_analysis.cpp, tests/test_beat_fit.cpp
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/** Max ticks held; at 57,600 A/h (16 Hz) this is 16 s of history. */
#define BEAT_FIT_CAP          256u
/** Fewest ticks for a rate solution. */
#define BEAT_FIT_MIN_POINTS   8u
/**
 * A gap longer than this many half-beats restarts the fit. 32 half-beats is
 * 2 s at the fastest rate in the lock table (57,600 A/h), the gap beyond which
 * {@code beat_analysis} cuts the stretch itself; at slower rates the analysis
 * cut comes first.
 */
#define BEAT_FIT_MAX_GAP      32
/** Ticks further than this fraction of a half-beat off-grid are rejected. */
#define BEAT_FIT_MAX_GRID_ERR 0.3f
/** This many consecutive off-grid rejects restarts the fit at the new tick. */
#define BEAT_FIT_MAX_REJECTS  4u

typedef struct {
  double origin; /**< Absolute sample time of k = 0 on the (rebased) window. */
  double grid_origin; /**< Origin of the grid when it STARTED; never rebased. */
  int32_t k_base;     /**< Added to window k to get the grid-absolute k. */
  double nominal;     /**< Nominal half-period (samples) the grid uses. */
  int32_t k[BEAT_FIT_CAP];
  float u[BEAT_FIT_CAP]; /**< t_k - (origin + k * nominal), samples. */
  uint32_t head;         /**< Index of the oldest point. */
  uint32_t n;
  int32_t last_k;
  double last_t;
  uint32_t rejects; /**< Consecutive off-grid rejects. */
} beat_fit_t;

typedef enum {
  BEAT_FIT_ACCEPTED = 0,
  BEAT_FIT_STARTED,  /**< First point, or fit restarted at this point. */
  BEAT_FIT_REJECTED, /**< Off-grid or non-increasing; fit unchanged. */
} beat_fit_push_result_t;

/**
 * Where the most recent push landed on the grid, whatever its outcome.
 * k and rel are grid-absolute: they do not change when the window slides.
 */
typedef struct {
  bool valid;     /**< False only if the push was refused (nominal <= 0). */
  int32_t k;      /**< Grid index since {@code grid_origin} (nearest slot). */
  double rel;     /**< t - grid_origin, samples. */
  double u;       /**< rel - k * nominal, samples (raw, uncorrected). */
  double nominal; /**< Nominal half-period of the grid (samples). */
} beat_fit_point_t;

typedef struct {
  double half_period;      /**< Fitted half-period P (samples). */
  float half_period_delta; /**< P minus the nominal half-period (samples). */
  float alt_offset;        /**< TIC/TAC offset c (samples); BE = 2|c|. */
  float intercept;         /**< Intercept a (samples, at the window origin). */
  float resid_rms;         /**< RMS residual of inliers (samples). */
  uint32_t points;         /**< Inliers used in the final solve. */
  bool alt_valid;          /**< False when the window holds only one parity. */
} beat_fit_result_t;

/** Clears all points; the next push starts a new grid. */
void beat_fit_reset(beat_fit_t *f);

/**
 * Adds one tick timestamp.
 *
 * @param t Absolute tick time in samples (may carry a sub-sample fraction).
 * @param nominal_half_period Nominal half-period in samples. A change from
 *        the value the current grid was started with restarts the fit.
 * @param max_span Points older than {@code t - max_span} samples are dropped.
 * @param pt Optional; receives the grid index and residual of this point
 *        for every outcome. For STARTED, k = 0 and u = 0. For REJECTED, k is
 *        the nearest slot to the last accepted point and u the miss.
 */
beat_fit_push_result_t beat_fit_push(beat_fit_t *f, double t,
                                     double nominal_half_period,
                                     double max_span,
                                     beat_fit_point_t *pt = nullptr);

/**
 * Predicts the grid slot {@link beat_fit_push} would report for a tick at
 * {@code t}, without changing the fit. Callers that need the half-beat parity
 * of a tick before choosing the timestamp to push (the drop-timing stage keeps
 * one template per parity) use it; it applies the same gap, grid-error and
 * reject rules as the push.
 *
 * @param t Absolute tick time in samples.
 * @param nominal_half_period Nominal half-period in samples.
 * @param new_grid Receives {@code true} when the push would start a new grid
 *        (empty fit, new nominal period, long gap, or the reject limit); the
 *        returned index is then 0. Must not be {@code nullptr}.
 * @return Grid-absolute half-beat index, as {@link beat_fit_point_t#k}.
 */
int32_t beat_fit_predict_k(const beat_fit_t *f, double t,
                           double nominal_half_period, bool *new_grid);

/**
 * Solves the current window. Two passes: a full fit, then a refit without
 * points more than 3.5 sigma (and more than 1 sample) from the first line.
 *
 * @return {@code false} if fewer than {@link BEAT_FIT_MIN_POINTS} points.
 */
bool beat_fit_solve(const beat_fit_t *f, beat_fit_result_t *out);

/**
 * Moves every stored point onto another time base by adding a per-side
 * offset to its time. The drop-timing stage uses it at the handover from
 * unlock times to drop times: each side's running mean of (drop - unlock) is
 * added, so the fit continues without restarting and the rate stays
 * continuous.
 *
 * The side of a point is the parity of its grid-absolute slot
 * ({@code k + k_base}, as {@link beat_fit_point_t#k} reports it), not of the
 * window index, which changes parity whenever the window slides by an odd
 * number of points. The oldest point stays at {@code origin} with u = 0
 * (origin moves by its own offset), {@code grid_origin} moves by the even
 * side's offset so that slot 0 keeps its place, and the newest time moves by
 * its side's offset. Does nothing for an empty window.
 *
 * @param offset_even Samples added to points on even grid-absolute slots.
 * @param offset_odd Samples added to points on odd grid-absolute slots.
 */
void beat_fit_shift_points(beat_fit_t *f, double offset_even,
                           double offset_odd);

/**
 * Residual of a tick time against the solved line, whatever the tick's
 * outcome in {@link beat_fit_push}. The tick is placed on the grid slot
 * nearest to the newest accepted point (the slot a reject reports) and the
 * line's value there is subtracted.
 *
 * @param r Result of {@link beat_fit_solve} on {@code f}, taken after the
 *        push of {@code t} (accepted points are then inside the line).
 * @param t Absolute tick time in samples.
 * @return Signed residual in samples (+ = later than the line); 0 for an
 *         empty window.
 */
double beat_fit_residual(const beat_fit_t *f, const beat_fit_result_t &r,
                         double t);

/**
 * Time the current window covers: newest minus oldest point.
 *
 * @return Span in samples; 0 for an empty or one-point window.
 */
double beat_fit_span(const beat_fit_t *f);

/** Complete 1 s blocks the span ring can hold for the longest span (60 s). */
constexpr uint32_t kBeatSpanMaxBlocks = 60u;
/** Ring slots: the complete blocks plus the block still filling. */
constexpr uint32_t kBeatSpanBlockCap = kBeatSpanMaxBlocks + 1u;
/** Blocks in one group; a 10 s window is two adjacent groups. */
constexpr uint32_t kBeatSpanGroupBlocks = 5u;
/** Blocks in one rate window (opentimegrapher M6: 10 s). */
constexpr uint32_t kBeatSpanWindowBlocks = 2u * kBeatSpanGroupBlocks;
/** Most windows a full span holds: one per group step, 10 s wide, 60 s span. */
constexpr uint32_t kBeatSpanMaxWindows =
    (kBeatSpanMaxBlocks - kBeatSpanWindowBlocks) / kBeatSpanGroupBlocks + 1u;
/**
 * The span ring re-references its sums to the newest beat once the beat index
 * has moved this far from the reference. It bounds {@code k} and {@code t'}
 * in the sums, so a stretch of hours loses no precision in the cross sums.
 */
constexpr int32_t kBeatSpanRebaseBeats = 4096;

/**
 * Sufficient statistics of the least-squares fit {@code t = a + P·k + c·s}
 * over the beats of one block. {@code s} is +1 on even and -1 on odd
 * grid-absolute slots, so {@code Σs² = n} is not stored. {@code k} and
 * {@code t} are relative to the reference of the owning {@link beat_span_t}
 * (small numbers: the sums stay accurate in double over hours). All sums
 * are additive, so blocks combine by plain addition. 64 B.
 */
typedef struct {
  uint32_t n; /**< Beats in the block. */
  double sk;  /**< Σk. */
  double skk; /**< Σk². */
  double ss;  /**< Σs. */
  double sks; /**< Σk·s. */
  double st;  /**< Σt (samples relative to the reference time). */
  double skt; /**< Σk·t. */
  double sst; /**< Σs·t. */
} beat_sums_t;

/** Result of {@link beat_sums_solve}. */
typedef struct {
  double half_period; /**< Fitted half-period P (samples). */
  double alt_offset;  /**< TIC/TAC offset c (samples, + on even slots). */
  double intercept;   /**< Intercept a (samples, at the sums' reference). */
  uint32_t points;    /**< Beats in the solve. */
  bool alt_valid;     /**< False when only one parity is present. */
} beat_sums_result_t;

/** Sums over no beats. */
void beat_sums_clear(beat_sums_t *b);

/**
 * Adds one beat.
 *
 * @param k Half-beat index relative to the reference.
 * @param s +1 on an even grid-absolute slot, -1 on an odd one.
 * @param t Beat time relative to the reference (samples).
 */
void beat_sums_add(beat_sums_t *b, int32_t k, int32_t s, double t);

/** Adds the beats of {@code o} to {@code b}; same reference required. */
void beat_sums_merge(beat_sums_t *b, const beat_sums_t &o);

/**
 * Moves the reference: afterwards the sums describe the same beats with
 * {@code dk} subtracted from every {@code k} and {@code dt} from every
 * {@code t}. The parity {@code s} of a beat does not change. Exact algebra
 * (parallel-axis shift), so no beat is revisited.
 *
 * @param dk Beats to subtract from {@code k}.
 * @param dt Samples to subtract from {@code t}.
 */
void beat_sums_rebase(beat_sums_t *b, int32_t dk, double dt);

/**
 * Adds a per-side offset to the time of every beat, as
 * {@link beat_fit_shift_points} does for stored points: {@code off_even} to
 * the beats on even slots and {@code off_odd} to those on odd slots. Needs
 * only the sums, because {@code n}, {@code Σk} of each side follow from
 * {@code n, Σk, Σs, Σk·s}.
 */
void beat_sums_shift_sides(beat_sums_t *b, double off_even, double off_odd);

/**
 * Solves the sums exactly (no outlier pass; the beats were vetted before
 * they entered). Same two-parameter / one-parameter rule as
 * {@link beat_fit_solve}: {@code c} only when both parities are present and
 * not confounded with {@code k}.
 *
 * @return {@code false} with fewer than 2 beats or when all {@code k} agree.
 */
bool beat_sums_solve(const beat_sums_t &b, beat_sums_result_t *out);

/**
 * Block sums of the open stretch: 1 s blocks numbered from the stretch
 * start, in a fixed ring. 61 × 64 B ≈ 3.9 KB.
 */
typedef struct {
  beat_sums_t blocks[kBeatSpanBlockCap];
  bool started;  /**< A beat has been added since the reset. */
  int32_t first; /**< Oldest block held. */
  int32_t last;  /**< Newest block (the one still filling). */
  int32_t k0;    /**< Reference slot of the sums (grid-absolute). */
  double t0;     /**< Reference time of the sums (absolute samples). */
} beat_span_t;

/** One 10 s window of the span, from {@link beat_span_windows}. */
typedef struct {
  double half_period; /**< Window fit's half-period (samples). */
  bool independent;   /**< On the non-overlapping subset (every second one). */
} beat_span_window_t;

/** Summary of window rates from {@link beat_span_rate_stats}. */
typedef struct {
  uint32_t windows;       /**< Window rates given. */
  uint32_t independent;   /**< Of those, on the non-overlapping subset. */
  bool uncertainty_valid; /**< At least 2 non-overlapping windows. */
  double uncertainty;     /**< Standard error of their mean (units of input). */
  bool spread_valid;      /**< At least 2 windows. */
  double p5;              /**< 5th percentile of all window rates. */
  double p95;             /**< 95th percentile of all window rates. */
} beat_span_stats_t;

/** Empties the ring; the next add starts a new reference. */
void beat_span_reset(beat_span_t *s);

/**
 * Adds one vetted beat to its block.
 *
 * @param block Block number from the stretch start; a number below the
 *        newest block (a late beat) joins the newest. Blocks skipped since
 *        the last beat stay empty; a jump of more than the ring clears it.
 * @param k_abs Grid-absolute half-beat index ({@link beat_fit_point_t#k}).
 * @param t Absolute beat time (samples), on the time base of the fit.
 */
void beat_span_add(beat_span_t *s, int32_t block, int32_t k_abs, double t);

/**
 * Applies {@link beat_sums_shift_sides} to every block: the handover from
 * unlock to drop times moves the beats already added onto the drop time
 * base, as it does the fit's points. Does nothing for an empty ring.
 */
void beat_span_shift_sides(beat_span_t *s, double off_even, double off_odd);

/**
 * Forgets every block up to and including {@code block}. The drop-timing
 * handover uses it once the beats timed at the drop alone cover a reading:
 * the earlier beats carry unlock timestamps (shifted by a mean lift), which
 * are far noisier. Blocks after {@code block} are untouched; the ring's
 * {@code first} moves past it. Discarding the newest block or later empties
 * the ring ({@link beat_span_reset}). Does nothing if no block is that old.
 *
 * @param block Newest block to forget.
 */
void beat_span_discard_through(beat_span_t *s, int32_t block);

/**
 * Sums the newest {@code complete_blocks} blocks and the one still filling
 * (so a span of between {@code complete_blocks} and {@code complete_blocks +
 * 1} s of beats), clipped to what the ring holds.
 *
 * @param complete_blocks Complete blocks to include, at most
 *        {@link kBeatSpanMaxBlocks}.
 * @param out Receives the summed sums.
 * @return {@code false} if the ring is empty.
 */
bool beat_span_sum(const beat_span_t *s, uint32_t complete_blocks,
                   beat_sums_t *out);

/**
 * Rate windows of the span: 10 s wide, ending on the newest complete block
 * and stepping back 5 s at a time, kept while they lie inside the newest
 * {@code complete_blocks} complete blocks. Each is one solve of ten blocks.
 * A window with fewer than {@code min_beats} beats, or no solution, is
 * skipped. Windows {@code i = 0, 2, 4, ...} (counting from the newest, skipped
 * ones included) do not overlap and are marked {@code independent}.
 *
 * @param complete_blocks As for {@link beat_span_sum}.
 * @param min_beats Fewest beats a window may hold.
 * @param out Receives the windows, newest first.
 * @param cap Capacity of {@code out}; at most {@link kBeatSpanMaxWindows}
 *        are produced.
 * @return Windows written.
 */
uint32_t beat_span_windows(const beat_span_t *s, uint32_t complete_blocks,
                           uint32_t min_beats, beat_span_window_t *out,
                           uint32_t cap);

/**
 * Uncertainty and spread of a set of window rates (opentimegrapher M2 / M6):
 * the uncertainty is the sample standard deviation of the non-overlapping
 * rates divided by the square root of their count (the standard error of
 * their mean), the spread the 5th and 95th percentile of all rates by
 * linear interpolation between order statistics.
 *
 * @param rate Window rate of each window (any unit).
 * @param independent Marks the non-overlapping windows.
 * @param n Number of windows, at most {@link kBeatSpanMaxWindows}.
 * @param out Result in the units of {@code rate}.
 */
void beat_span_rate_stats(const double *rate, const bool *independent,
                          uint32_t n, beat_span_stats_t *out);
