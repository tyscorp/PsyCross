#include "../PsyX_main.h"
#include "PsyX_SPUFeed.h"

#include <AL/al.h>
#include <AL/alc.h>
#include <AL/alext.h>
#include <atomic>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* Sizing. The producer pushes once per guest VBL (737.14 frames at the
 * guest's 59.826 Hz); measured on a windowed run its pushes arrive with gaps
 * of p50 16.3 ms, p99 18.5 ms and max 45 ms, and the catch-up after a stall
 * raises the queued depth by up to 3440 frames in one burst. The device
 * consumes in periods (OpenAL Soft mixes 1024 frames per update). The
 * depth target is that burst plus one device period plus one VBL's frames:
 * 3440 + 1024 + 737 = 5201, rounded to 5200 frames (118 ms). */
#define FEED_RATE          44100
#define FEED_BURST         3440           /* largest catch-up burst after a stall, frames */
#define FEED_TARGET        5200
#define FEED_PERIOD        1024           /* device period, frames */
#define FEED_FIFO_FRAMES   (FEED_RATE * 2)
#define FEED_BUFFERS       48
#define FEED_BUF_FRAMES    256            /* frames per queued device buffer */
#define FEED_SILENCE_MIN   (2 * FEED_PERIOD) /* queued while no data plays */
/* Consumer wake period: the consumer thread reclaims and refills every
 * 5 ms of its clock (wall time for OpenAL, virtual time for the synthetic
 * device), under a quarter of one 1024-frame device period. */
#define FEED_WAKE_NS       5000000LL
/* Wakes per VBL rounded up (16.7 ms / 5 ms): the window over which the
 * latency bound takes the depth's top. */
#define FEED_TOP_WAKES     4
/* Ratio controller. Every move of the ratio is a pitch change. On the PSX
 * the SPU plays at 44.1 kHz whatever the game's load, so the ratio is fixed
 * by the tick scale and the device's drift and never follows the
 * producer's speed:
 *
 *   ratio = nominal * drift * (1 + trim)
 *
 * nominal is the tick scale, drift the measured producer-time frames per
 * device frame (update_speed), and trim a depth correction limited to
 * FEED_TRIM_MAX (3.5 cents). A producer slower than real time therefore
 * plays at its pitch and the depth falls: the underrun backstop (starve)
 * plays silence and restarts data at the target, a gap with the pitch held.
 *
 * Depth: frames of data queued at the device plus the FIFO in output frames;
 * queued silence never counts. Data starts behind the queued silence once
 * the silence and the FIFO together reach the target (refill), so the data
 * depth reaches the target as the silence plays out. The depth is smoothed with
 * time constant FEED_DEPTH_TAU of device time and seeded at the target when
 * data starts, so the error starts at 0. The error to the target is 0 within
 * FEED_DEADBAND, which spans the sawtooth the depth runs between a device
 * period's consumption and a VBL's push; past it the error trims the ratio
 * proportionally (FEED_KP) and through an integral (FEED_KI per device
 * second), the sum and the integral each limited to FEED_TRIM_MAX.
 *
 * Slew: the ratio moves toward its target by at most FEED_SLEW of itself
 * per device second (1.7 cents), so a refit drift or a trim moves the pitch
 * slowly. While no data plays the ratio is set directly; it is then
 * inaudible.
 *
 * Nominal-rate change (step_nominal): the producer's speed steps (the host
 * runs its guest faster or slower), so the ratio steps with it by the
 * new/old factor at once. Below nominal 1 one VBL's
 * push is 737/nominal output frames: the deadband grows by the push's
 * excess over 737 frames and the target by twice that, so the depth's low
 * edge keeps the push gap covered; at or above 1 both keep their values.
 * A depth the step leaves over the new target is dropped.
 * Any depth more than one catch-up burst over the target is dropped
 * (bound_latency). A drop cuts frames out at the resampler's read position
 * and crossfades the cut (drop_input). */
#define FEED_DEPTH_TAU     (FEED_RATE * 0.25)
#define FEED_DEADBAND      (FEED_PERIOD + 737)
#define FEED_VBL_FRAMES    737            /* frames of one guest VBL at nominal rate 1 */
#define FEED_EXCESS_MUL    2              /* target growth per frame of push excess below nominal 1 */
#define FEED_KP            0.02
#define FEED_KI            0.0005
#define FEED_TRIM_MAX      0.002
#define FEED_SLEW          0.001
/* Latency bound: a smoothed depth more than one catch-up burst over the
 * target is a surplus the bounded trim would take minutes to drain (a
 * producer catching up after a slow stretch, a device faster than the
 * drift clamp); the depth over the target is dropped from the oldest frames
 * at once, so the depth stays within target + deadband +
 * one burst (the deadband covers the sawtooth above the smoothed depth and
 * the smoothing's lag behind a growing depth).
 * Cut: the frames after it fade in from the first dropped frames over
 * FEED_FADE frames (a linear crossfade, 5.8 ms). */
#define FEED_FADE          256
/* Pitch instrument: the ratio at every pump while data plays, in cents
 * (1200 log2 ratio), binned at FEED_PITCH_RES cents over +-FEED_PITCH_SPAN. */
#define FEED_PITCH_RES     0.05
#define FEED_PITCH_SPAN    400.0
#define FEED_PITCH_BINS    16000
/* Producer speed and drift. The host's slip clamp discards whole sim
 * periods of wall time a slow producer could not keep up with, and between
 * slips its deadline lags real time by up to the clamp's 4 periods; the
 * host publishes the sum, the periods the producer is behind real time
 * (PsyX_SPUFeed_NoteSimLag). Each such period is FEED_SLIP_FRAMES producer
 * frames not pushed (737.14 at every tick scale, since the sim period is
 * scaled). At every consumer wake the feed samples three cumulative counts:
 * frames the device consumed (x), frames pushed divided by the tick scale
 * in force (p), and that plus the behind frames divided by the tick scale
 * (t), which runs continuous with real time. The fits:
 *   drift = the least-squares slope of t against x over every sample
 *           since the drift window restarted, first taken once it spans
 *           FEED_DRIFT_SPAN, its noise then falling as the window grows (a
 *           real device's buffer reclaims and the host's frame pacing make
 *           an 8 s fit wander +-0.15%, 2.6 cents; from 20 s the fit stays
 *           within 0.25 cents):
 *           producer-time frames per device frame (1 / (1 + the device's
 *           drift against the host clock));
 *   speed = the slope of p against x over the slope of t over the last
 *           FEED_SPEED_WIN: the fraction of real time the producer kept up
 *           with.
 * FEED_SPEED_WIN spans the interval between slip lumps (at least 4
 * periods each, every 4 / (1/s - 1) VBLs at speed s): 6.6 s at 0.99x,
 * 3.3 s at 0.98x. The drift window restarts at a hold edge, a tick-scale
 * step and a slip, and the prior drift is kept until
 * the window spans FEED_DRIFT_SPAN, so the drift is measured while
 * the producer keeps up and held through a slow stretch; the speed window
 * restarts at a hold edge. An underrun or a drop moves neither t (pushed
 * and behind frames) nor x (consumed frames, silence included), so the
 * drift window runs through them.
 * Behind periods the host counts while held, and in the FEED_SLIP_GUARD
 * wakes after a release, are discarded. The drift is clamped to
 * +-FEED_DRIFT_MAX. Both fits are refreshed every FEED_FIT_EVERY wakes. */
#define FEED_SLIP_FRAMES   (44100.0 * 37609.0 / 2250000.0)
#define FEED_SPEED_WIN     (FEED_RATE * 8.0)
#define FEED_DRIFT_SPAN    (FEED_RATE * 20.0)
#define FEED_SPEED_RING    4096
#define FEED_FIT_EVERY     50
#define FEED_SLIP_GUARD    20
#define FEED_DRIFT_MAX     0.005
/* Time stretch (WSOLA) between the FIFO and the resampler, so a producer
 * slower than real time keeps its pitch and plays without gaps. The stage
 * emits output in hops of FEED_ST_HOP frames; hop k is the falling half of
 * segment k-1 overlap-added to the rising half of segment k (periodic Hann
 * windows of FEED_ST_N frames, which sum to 1 at half overlap). Segment k
 * starts near a nominal input position that advances FEED_ST_HOP times the
 * stretch rate per hop; the start is the offset within +-FEED_ST_SEARCH
 * whose first half best matches, by normalized cross-correlation, the
 * input that continues segment k-1, so the waveform runs on in phase.
 * While disengaged segment k starts where segment k-1 continues, which is
 * the input copied unchanged; the stage then copies frame by frame and adds
 * no latency.
 * Engagement: the measured producer speed below FEED_ST_ENGAGE engages the
 * stretch, above FEED_ST_RELEASE releases it. The speed lags its 8 s
 * window, so a host turning slow would empty the depth before it engaged;
 * the host's lag engages it sooner, on a second lag (note_lag). The host
 * is late at a consumer wake that finds a slip since the last wake, or the
 * largest deadline lag the host published since the last wake over
 * FEED_ST_LAG periods (a slip on its way). A lag episode opens at a late
 * wake and closes at the first wake that finds the host on time, so the
 * late deadlines a host catches up after one stall are one episode. One
 * episode leaves the stretch alone: a stall the host catches up costs no
 * frames (the depth dips by the stall and the catch-up pushes refill it),
 * and engaging would play the music slower for a stall that is over. The
 * second lag marks the host slow: an episode that opens within
 * FEED_ST_LAG_PAIR of the previous one's start, or an episode still open
 * FEED_ST_LAG_HOLD after its start (the host is not catching up: each
 * further deadline is late again). A slip is a second lag of its own: the
 * periods it discards are frames the catch-up never pushes, so the depth
 * stays that much lower until the stretch refills it. A second lag within FEED_ST_SLIP_RECENT
 * while the smoothed depth is below the target engages the stretch. Lags
 * while held, at the wake that applies a release, or in the slip guard
 * after it are not counted. The
 * release waits until no slip or lag lies inside the speed's window.
 * Engaged, the stretch rate
 * (input frames per output frame) is the producer speed plus FEED_ST_KD
 * times the smoothed depth error over the target, within [FEED_ST_FLOOR,
 * FEED_ST_CEIL]: the speed estimate lags its 8 s window, and the depth
 * term, which moves no pitch, holds the depth at the target meanwhile. Below the floor
 * the depth falls and the underrun backstop leaves gaps. */
#define FEED_ST_N          882            /* segment, 20 ms */
#define FEED_ST_HOP        441            /* output frames per hop */
#define FEED_ST_SEARCH     256            /* search span either side, frames */
#define FEED_ST_RING       1024           /* stage ring, output frames */
#define FEED_ST_LEAD       64             /* the stage is filled to at least this many frames */
#define FEED_ST_ENGAGE     0.99
#define FEED_ST_RELEASE    0.995
#define FEED_ST_FLOOR      0.75
#define FEED_ST_KD         1.0
#define FEED_ST_LAG         3.0           /* sim periods the host's deadline lags (under the slip clamp's 4 behind the next deadline) that make the host late */
#define FEED_ST_SLIP_RECENT (FEED_RATE * 2.0) /* a second lag this recent with the depth below the target engages */
/* Second lag, a pair: a lag episode opening within 2 s of device time of
 * the previous episode's start (120 VBLs) is a host stalling again before
 * a stall's catch-up and the depth's dip are behind it. */
#define FEED_ST_LAG_PAIR    (FEED_RATE * 2.0)
/* Second lag, a held episode: a lag episode still open 6 sim periods
 * (100 ms) after its start. A host catching up a stall clears its lag over
 * FEED_ST_LAG within this while each catch-up tick takes up to 12 ms of
 * the 16.7 ms period (from the slip clamp's 5 periods late, down 0.28 of a
 * period per tick); a host slower than real time never clears it. */
#define FEED_ST_LAG_HOLD    (6.0 * FEED_SLIP_FRAMES)
#define FEED_ST_QUIET      64.0           /* splice-quality instrument: continuations below this RMS (channel sum) are not scored */
#define FEED_ST_CEIL       1.05           /* engaged, a depth over the target is drained by compressing up to this rate */
/* Trim freeze: below this measured producer speed the depth trim is 0 (the
 * stretch owns the depth), so a slow producer never moves the pitch. */
#define FEED_TRIM_SPEED    0.995
/* Test tone (PsyX_SPUFeed_SetTone): amplitude of the sine that replaces
 * every pushed frame. */
#define FEED_TONE_AMP      12000.0
/* Event ring slot: the sequence word, wall ns, consumed, pushed, slips,
 * kind/phase/flags/tag, fifo/underruns, then ratio, speed, drift, depth,
 * stretch rate, behind and the kind's value as double bits. */
#define FEED_EV_WORDS      14
#define FEED_TWO_PI        6.283185307179586

namespace {

struct Feed {
	SDL_Mutex* mx = nullptr;
	/* FIFO of producer frames. pos is the resampler's fractional read
	 * position past the tail frame; prev is the frame before the tail. */
	int16_t*  fifo = nullptr;
	uint32_t  head = 0, tail = 0, count = 0;
	double    pos = 0.0;
	int16_t   prev[2] = {0, 0};

	double    ratio = 1.0;   /* input frames per output frame */
	double    rate = 1.0;    /* nominal * drift: the ratio without its trim */
	double    nominal = 1.0; /* the producer's nominal rate (the host's speed) */
	int       target = FEED_TARGET;     /* depth target at the nominal rate, output frames */
	int       deadband = FEED_DEADBAND; /* depth deadband at the nominal rate, output frames */
	uint32_t  skip_in = 0;              /* pushed frames still to drop after a cut */
	/* Crossfade at a cut: the first dropped frames, faded out under the
	 * first frames after the cut. */
	int16_t   fade_src[FEED_FADE * 2] = {};
	uint32_t  fade_n = 0;               /* dropped frames held for the fade */
	uint32_t  fade_pos = 0;             /* frames after the cut faded in so far */
	double    depth_s = 0.0; /* smoothed depth, output frames */
	/* The depth near the top of the push sawtooth: the largest depth over
	 * the consumer's wakes in the last VBL (FEED_TOP_WAKES), since the depth
	 * peaks at a push and falls as the device consumes until the next. */
	double    top_ring[4] = {};  /* depth at the last FEED_TOP_WAKES wakes, output frames */
	uint32_t  top_i = 0;
	double    depth_top = 0.0;   /* the largest of top_ring, output frames */
	double    depth_top_s = 0.0; /* depth_top smoothed like depth_s; the latency bound reads it */
	double    integ = 0.0;   /* integral trim */
	uint64_t  ctl_consumed = 0;  /* consumed frames at the last controller update */
	/* Producer-to-consumer requests. The producer writes them without
	 * waiting for the consumer; the consumer applies them at its next wake
	 * (apply_requests). */
	std::atomic<int>      hold{1};        /* the producer is not real-time; the feed starts held */
	std::atomic<unsigned> hold_gen{0};    /* bumped at every hold edge */
	unsigned              hold_seen = 0;  /* the last edge the consumer applied */
	std::atomic<double>   nominal_req{1.0};       /* the nominal rate the producer asked for */
	std::atomic<unsigned long long> sim_slips{0}; /* the host's sim slip periods so far */
	std::atomic<double>   sim_behind{0.0};        /* sim periods the producer is behind real time: slipped plus the deadline's lag */
	std::atomic<double>   sim_lag_peak{0.0};      /* the largest deadline lag (behind less slipped) published since the consumer's last wake */
	int       playing = 0;   /* data (not silence) is being queued */

	/* Device: an OpenAL streaming source, or the synthetic device. */
	ALuint    source = 0;
	ALuint    buffers[FEED_BUFFERS] = {};
	int       buf_frames[FEED_BUFFERS] = {};
	int       buf_busy[FEED_BUFFERS] = {};
	uint32_t  queue_order[FEED_BUFFERS] = {};  /* busy buffers, oldest first */
	int       queue_n = 0;
	int       open = 0;

	int       sim = 0;
	double    sim_drift = 0.0;
	uint64_t  sim_rng = 1;
	int       sim_started = 0;         /* the clock has reached the synthetic device */
	double    sim_now = 0.0;           /* the device clock at the current wake, s */
	long long sim_wake_next = 0;       /* clock instant of the next consumer wake, ns */
	int       sim_stall_armed = 0;     /* the producer model's stall schedule has started */
	double    sim_next_stall = 0.0;    /* producer model: clock instant of the next stall, s */
	double    sim_dev_next = 0.0;      /* device time of the next period, s */
	int       sim_queued = 0;          /* frames queued to the synthetic device */
	double    sim_start_stall = 0.0;   /* device stall at the first release, s */
	/* Device-output tap: every frame the device plays, in order. */
	FILE*     tap = nullptr;
	uint64_t  tap_frames = 0;

	/* Measurement. Input frames: pushed = taken + overflow + discarded +
	 * the FIFO's count. Output frames: consumed = data_out + silence_out
	 * (+ the shortfall of a synthetic period that found too little data). */
	uint64_t  pushed = 0, held = 0, overflow = 0, consumed = 0, pulls = 0, underruns = 0, primes = 0;
	uint64_t  taken = 0, discarded = 0, data_out = 0, silence_out = 0;
	uint64_t  out_hash = 0xcbf29ce484222325ULL;  /* FNV-1a over every data frame queued to the device */
	int       buf_silence[FEED_BUFFERS] = {};
	std::atomic<int> phase{0};
	char      phase_name[PSYX_SPUFEED_PHASES][16] = {};
	PsyX_SPUFeed_PhaseStats ph[PSYX_SPUFEED_PHASES] = {};
	FILE*     log = nullptr;
	uint64_t  log_next = 0;            /* consumed frames at the next periodic line */
	uint64_t  log_t0 = 0;
	uint64_t  log_every = 0;           /* consumed frames between periodic events, 0 for FEED_RATE / 4 (OPENPETE_AUDIO_FEED_LOG_EVERY) */
	std::atomic<int> tag{0};           /* the host's tag (its VBL count) */
	/* Producer speed and drift: samples (x, p, t) at every wake, oldest
	 * first from ring_tail, and the device frame each window starts at. */
	double    ring_x[FEED_SPEED_RING] = {}, ring_p[FEED_SPEED_RING] = {}, ring_t[FEED_SPEED_RING] = {};
	uint32_t  ring_tail = 0, ring_n = 0;
	double    cum_p = 0.0, cum_t = 0.0;   /* cumulative scaled pushed, and pushed plus slipped, frames */
	uint64_t  sp_pushed = 0;              /* pushed at the last sample */
	double    sp_behind = 0.0;            /* sim_behind at the last sample */
	unsigned long long sp_slips = 0;      /* host slip periods at the last sample */
	uint32_t  slip_guard = 0;             /* wakes left in which slips are discarded */
	double    speed_x0 = 0.0, drift_x0 = 0.0; /* device frame each window starts at */
	/* Drift fit since the last refit: running means and (co)variances of
	 * x and t, relative to their values at the refit. */
	double    df_n = 0.0, df_mx = 0.0, df_my = 0.0, df_cxx = 0.0, df_cxy = 0.0, df_t0 = 0.0;
	uint32_t  fit_wakes = 0;
	double    drift = 1.0;   /* producer-time frames per device frame */
	double    speed = 1.0;   /* producer frames pushed per real-time frame */
	uint64_t  drift_fits = 0, drift_refits = 0;
	double    slips_used = 0.0, slips_dropped = 0.0; /* behind periods counted, and discarded */
	/* Stretch stage: output frames for the resampler, and the segment
	 * state in input frames relative to the FIFO's tail. */
	int16_t   st_ring[FEED_ST_RING * 2] = {};
	uint32_t  st_head = 0, st_tail = 0, st_n = 0;
	double    st_prev = -FEED_ST_HOP;   /* start of the last segment (fractional while engaged); its continuation is st_prev + FEED_ST_HOP */
	double    st_nominal = 0.0;         /* nominal start of the last segment */
	int       st_on = 0;                /* the stretch is engaged */
	double    st_slip_x = -1e18;        /* consumed frames at the host's last slip or lag over FEED_ST_LAG */
	double    st_lag2_x = -1e18;        /* consumed frames at the host's last second lag (note_lag) */
	int       st_lag2_by = 0;           /* what marked it: PSYX_SPUFEED_ST_BY_* */
	int       lag_open = 0;             /* a lag episode is open */
	double    lag_x0 = -1e18;           /* consumed frames at the last episode's start */
	uint64_t  lags = 0;                 /* lag episodes opened */
	int       st_single = -1;           /* OPENPETE_AUDIO_FEED_STRETCH_RULE=single, read once on the consumer (-1 unread) */
	double    st_rate = 1.0;            /* input frames per output frame while engaged */
	uint64_t  st_hops = 0, st_engages = 0;
	uint32_t  st_corr_hist[101] = {};   /* best normalized correlation per stretched hop, 0.01 bins */
	double    tone_hz = 0.0;           /* test tone replacing every pushed frame, 0 = off */
	double    tone_phase = 0.0;        /* its phase at the next pushed frame, radians */
	int       overflowing = 0;
	int       depth_min = 1 << 30;
	int       depth_low = 1 << 30;     /* the least device depth at a period since the last periodic event (timeline `low=`) */
	uint32_t  depth_hist[64] = {};     /* depth at a device period, 128-frame bins */
	uint32_t  pitch_hist[FEED_PITCH_BINS] = {};
	uint64_t  pitch_n = 0;
	double    pitch_lo = 0.0, pitch_hi = 0.0;  /* extreme ratios, cents */
	double    tempo_lo = 0.0, tempo_hi = 0.0;  /* extreme content rates (ratio times the engaged stretch rate) over the nominal rate */
	/* Event ring (PsyX_SPUFeed_GetEvents): FEED_EV_WORDS words per slot, the
	 * first a sequence word (2 * index + 1 while the slot is written, 2 *
	 * index + 2 once it holds event `index`); ev_n counts the events
	 * recorded. Written under the mutex, read without it. */
	std::atomic<uint64_t> ev_w[PSYX_SPUFEED_EVENTS][FEED_EV_WORDS];
	std::atomic<uint64_t> ev_n{0};
} g_feed;

int16_t s_fill[FEED_BUF_FRAMES * 2];

uint32_t sim_rand(void)
{
	/* xorshift64*: a seeded, platform-independent sequence. */
	uint64_t x = g_feed.sim_rng;
	x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
	g_feed.sim_rng = x;
	return (uint32_t)((x * 0x2545F4914F6CDD1DULL) >> 32);
}

/** @brief Frames queued at the device and not yet consumed. */
int device_queued(void)
{
	if (g_feed.sim)
		return g_feed.sim_queued;
	int q = 0;
	for (int i = 0; i < g_feed.queue_n; i++)
		q += g_feed.buf_frames[g_feed.queue_order[i]];
	ALint off = 0;
	if (g_feed.queue_n > 0)
		alGetSourcei(g_feed.source, AL_SAMPLE_OFFSET, &off);
	return q - off;
}

/** @brief Frames of data queued at the device and not yet consumed (queued silence excluded). */
int device_queued_data(void)
{
	if (g_feed.sim)
		return g_feed.sim_queued;
	int q = 0;
	for (int i = 0; i < g_feed.queue_n; i++)
		if (!g_feed.buf_silence[g_feed.queue_order[i]])
			q += g_feed.buf_frames[g_feed.queue_order[i]];
	if (g_feed.queue_n > 0 && !g_feed.buf_silence[g_feed.queue_order[0]])
	{
		ALint off = 0;
		alGetSourcei(g_feed.source, AL_SAMPLE_OFFSET, &off);
		q -= off;
	}
	return q;
}

/** @brief Record the depth at one device period while playing. */
void note_depth(int depth)
{
	g_feed.pulls++;
	if (!g_feed.playing) return;
	if (depth < g_feed.depth_min) g_feed.depth_min = depth;
	if (depth < g_feed.depth_low) g_feed.depth_low = depth;
	int bin = depth / 128;
	if (bin < 0) bin = 0;
	if (bin > 63) bin = 63;
	g_feed.depth_hist[bin]++;
}

/** @brief Record the ratio of one pump while data plays into the pitch histogram.
 *
 * The content rate's extremes (the ratio times the engaged stretch rate,
 * over the nominal rate) are kept beside it. */
void note_pitch(void)
{
	if (!g_feed.playing) return;
	const double c = 1200.0 * log2(g_feed.ratio);
	if (!g_feed.pitch_n || c < g_feed.pitch_lo) g_feed.pitch_lo = c;
	if (!g_feed.pitch_n || c > g_feed.pitch_hi) g_feed.pitch_hi = c;
	const double tempo = g_feed.ratio * (g_feed.st_on ? g_feed.st_rate : 1.0) / g_feed.nominal;
	if (!g_feed.pitch_n || tempo < g_feed.tempo_lo) g_feed.tempo_lo = tempo;
	if (!g_feed.pitch_n || tempo > g_feed.tempo_hi) g_feed.tempo_hi = tempo;
	long bin = lrint((c + FEED_PITCH_SPAN) / FEED_PITCH_RES);
	if (bin < 0) bin = 0;
	if (bin >= FEED_PITCH_BINS) bin = FEED_PITCH_BINS - 1;
	g_feed.pitch_hist[bin]++;
	g_feed.pitch_n++;
}

/** @brief Fill the pitch statistics: the median ratio in cents, and the 99th percentile and the extreme of the per-pump deviation from it.
 * @param out The stats to fill. */
void pitch_stats(PsyX_SPUFeed_Stats* out)
{
	out->pitch_n = g_feed.pitch_n;
	if (!g_feed.pitch_n) return;
	uint64_t acc = 0;
	const uint64_t half = (g_feed.pitch_n + 1) / 2;
	int med = 0;
	for (int i = 0; i < FEED_PITCH_BINS; i++)
	{
		acc += g_feed.pitch_hist[i];
		if (acc >= half) { med = i; break; }
	}
	const double med_c = med * FEED_PITCH_RES - FEED_PITCH_SPAN;
	static uint32_t dev[FEED_PITCH_BINS];
	memset(dev, 0, sizeof(dev));
	for (int i = 0; i < FEED_PITCH_BINS; i++)
		dev[abs(i - med)] += g_feed.pitch_hist[i];
	const uint64_t want = (uint64_t)ceil(0.99 * (double)g_feed.pitch_n);
	acc = 0;
	for (int i = 0; i < FEED_PITCH_BINS; i++)
	{
		acc += dev[i];
		if (acc >= want) { out->pitch_p99_c = i * FEED_PITCH_RES; break; }
	}
	out->pitch_med_c = med_c;
	const double lo = g_feed.pitch_lo - med_c, hi = g_feed.pitch_hi - med_c;
	out->pitch_max_c = fabs(lo) > fabs(hi) ? lo : hi;
}

const char* const k_event_names[PSYX_SPUFEED_EV_KINDS] = {
	"tick", "phase", "hold", "release", "prime", "UNDERRUN", "drain", "OVERFLOW", "overflow-end",
	"lag-drop", "step-drop", "stretch", "stretch-end", "slip", "lag",
};

/** @brief The bits of a double, for an event ring word. */
inline uint64_t dbits(double v)
{
	uint64_t u;
	memcpy(&u, &v, sizeof u);
	return u;
}

/** @brief The double whose bits an event ring word holds. */
inline double dfrom(uint64_t u)
{
	double v;
	memcpy(&v, &u, sizeof v);
	return v;
}

/** @brief Record one event into the ring: the sequence word marks the slot odd while its words are stored and even, naming the event, once they are.
 *
 * The caller holds the feed's mutex, which serializes the writers; a
 * reader validates the sequence word around its copy (read_event).
 * @param kind PSYX_SPUFEED_EV_*.
 * @param value The kind's value (PsyX_SPUFeed_Event.value). */
void record_event(int kind, double value)
{
	const uint64_t idx = g_feed.ev_n.load(std::memory_order_relaxed);
	std::atomic<uint64_t>* w = g_feed.ev_w[idx % PSYX_SPUFEED_EVENTS];
	w[0].store(2 * idx + 1, std::memory_order_relaxed);
	std::atomic_thread_fence(std::memory_order_release);
	const int flags = (g_feed.hold.load(std::memory_order_relaxed) ? PSYX_SPUFEED_EVF_HOLD : 0)
	                | (g_feed.playing ? PSYX_SPUFEED_EVF_PLAYING : 0) | (g_feed.st_on ? PSYX_SPUFEED_EVF_STRETCH : 0);
	const uint64_t words[FEED_EV_WORDS - 1] = {
		(uint64_t)SDL_GetTicksNS(), g_feed.consumed, g_feed.pushed, g_feed.sim_slips.load(std::memory_order_relaxed),
		(uint64_t)(kind & 0xff) | (uint64_t)(g_feed.phase.load(std::memory_order_relaxed) & 0xff) << 8
			| (uint64_t)(flags & 0xff) << 16 | (uint64_t)(uint32_t)g_feed.tag.load(std::memory_order_relaxed) << 32,
		(uint64_t)g_feed.count | (uint64_t)(uint32_t)g_feed.underruns << 32,
		dbits(g_feed.ratio), dbits(g_feed.speed), dbits(g_feed.drift), dbits(g_feed.depth_s), dbits(g_feed.st_rate),
		dbits(g_feed.sim_behind.load(std::memory_order_relaxed)), dbits(value),
	};
	for (int i = 0; i < FEED_EV_WORDS - 1; i++)
		w[i + 1].store(words[i], std::memory_order_relaxed);
	w[0].store(2 * idx + 2, std::memory_order_release);
	g_feed.ev_n.store(idx + 1, std::memory_order_release);
}

/** @brief Copy event `idx` out of the ring, unless its slot holds another event or a writer rewrote it during the copy.
 * @param idx The event's index (its number less one).
 * @param out Receives the event.
 * @return 1 when copied, 0 when skipped. */
int read_event(uint64_t idx, PsyX_SPUFeed_Event* out)
{
	std::atomic<uint64_t>* w = g_feed.ev_w[idx % PSYX_SPUFEED_EVENTS];
	const uint64_t s1 = w[0].load(std::memory_order_acquire);
	if (s1 != 2 * idx + 2) return 0;
	uint64_t u[FEED_EV_WORDS];
	for (int i = 1; i < FEED_EV_WORDS; i++)
		u[i] = w[i].load(std::memory_order_relaxed);
	std::atomic_thread_fence(std::memory_order_acquire);
	if (w[0].load(std::memory_order_relaxed) != s1) return 0;
	out->seq = idx + 1;
	out->wall_ns = u[1];
	out->consumed = u[2];
	out->pushed = u[3];
	out->slips = u[4];
	out->kind = (int)(u[5] & 0xff);
	out->phase = (int)((u[5] >> 8) & 0xff);
	out->flags = (int)((u[5] >> 16) & 0xff);
	out->tag = (int)(int32_t)(uint32_t)(u[5] >> 32);
	out->fifo = (unsigned)(u[6] & 0xffffffffu);
	out->underruns = (unsigned)(u[6] >> 32);
	out->ratio = dfrom(u[7]);
	out->speed = dfrom(u[8]);
	out->drift = dfrom(u[9]);
	out->depth_s = dfrom(u[10]);
	out->st_rate = dfrom(u[11]);
	out->behind = dfrom(u[12]);
	out->value = dfrom(u[13]);
	return 1;
}

double queued_depth(void);

/** @brief Record one event into the ring and, while the timeline log is open, write its line: wall milliseconds since the log opened (a genuine wall-time read: the log times the host against the device), the event, the host's tag, the phase, and the counters.
 * @param kind PSYX_SPUFEED_EV_*.
 * @param value The kind's value (PsyX_SPUFeed_Event.value). */
void feed_event(int kind, double value)
{
	record_event(kind, value);
	if (!g_feed.log) return;
	const double ms = (double)(SDL_GetTicksNS() - g_feed.log_t0) / 1e6;
	fprintf(g_feed.log, "%10.3f %-9s tag=%d phase=%s hold=%d playing=%d pushed=%llu held=%llu taken=%llu "
	        "overflow=%llu discarded=%llu fifo=%u dev=%d consumed=%llu data_out=%llu silence_out=%llu "
	        "underruns=%llu ratio=%.5f rate=%.5f slips=%llu drift=%.6f speed=%.4f nominal=%.4f behind=%.3f "
	        "depth=%.0f low=%d stretch=%d st_rate=%.4f value=%.3f\n",
	        ms, k_event_names[kind], g_feed.tag.load(), g_feed.phase_name[g_feed.phase][0] ? g_feed.phase_name[g_feed.phase] : "?",
	        g_feed.hold.load(), g_feed.playing, (unsigned long long)g_feed.pushed, (unsigned long long)g_feed.held,
	        (unsigned long long)g_feed.taken, (unsigned long long)g_feed.overflow,
	        (unsigned long long)g_feed.discarded, g_feed.count, device_queued(),
	        (unsigned long long)g_feed.consumed, (unsigned long long)g_feed.data_out,
	        (unsigned long long)g_feed.silence_out, (unsigned long long)g_feed.underruns,
	        g_feed.ratio, g_feed.rate, g_feed.sim_slips.load(), g_feed.drift, g_feed.speed, g_feed.nominal,
	        g_feed.sim_behind.load(std::memory_order_relaxed), queued_depth(),
	        g_feed.depth_low == (1 << 30) ? -1 : g_feed.depth_low, g_feed.st_on, g_feed.st_rate, value);
	fflush(g_feed.log);
}

/** @brief Record a periodic event every 11025 consumed frames (250 ms of device time), or every log_every frames when set.
 *
 * The event's line carries the least device depth since the previous one,
 * which restarts after it. */
void periodic_event(void)
{
	if (g_feed.consumed < g_feed.log_next) return;
	g_feed.log_next = g_feed.consumed + (g_feed.log_every ? g_feed.log_every : FEED_RATE / 4);
	feed_event(PSYX_SPUFEED_EV_TICK, 0.0);
	g_feed.depth_low = 1 << 30;
}

/** @brief Restart the drift window at the device's current frame; the prior drift holds until the window spans FEED_DRIFT_SPAN. */
void refit_drift(void)
{
	g_feed.drift_x0 = (double)g_feed.consumed;
	g_feed.df_t0 = g_feed.cum_t;
	g_feed.df_n = g_feed.df_mx = g_feed.df_my = g_feed.df_cxx = g_feed.df_cxy = 0.0;
	g_feed.drift_refits++;
}

/** @brief Restart both windows and empty the sample ring (at a hold edge and while held). */
void restart_speed(void)
{
	g_feed.ring_n = 0;
	g_feed.speed_x0 = (double)g_feed.consumed;
	refit_drift();
}

/** @brief The least-squares slope of `y` against the ring's device frames over every sample in the ring.
 * @param y The ring's cumulative counts (ring_p or ring_t).
 * @param out Receives the slope.
 * @return 1 with a slope, 0 when the samples have no spread. */
int ring_slope(const double* y, double* out)
{
	if (g_feed.ring_n < 2) return 0;
	double mx = 0.0, my = 0.0;
	for (uint32_t i = 0; i < g_feed.ring_n; i++)
	{
		const uint32_t k = (g_feed.ring_tail + i) % FEED_SPEED_RING;
		mx += g_feed.ring_x[k];
		my += y[k];
	}
	mx /= g_feed.ring_n;
	my /= g_feed.ring_n;
	double cxx = 0.0, cxy = 0.0;
	for (uint32_t i = 0; i < g_feed.ring_n; i++)
	{
		const uint32_t k = (g_feed.ring_tail + i) % FEED_SPEED_RING;
		const double dx = g_feed.ring_x[k] - mx;
		cxx += dx * dx;
		cxy += dx * (y[k] - my);
	}
	if (cxx <= 0.0) return 0;
	*out = cxy / cxx;
	return 1;
}

/** @brief Mark a second lag at device frame `x` for the stretch's engagement (st_control).
 * @param x Consumed frames.
 * @param by What marked it (PSYX_SPUFEED_ST_BY_*). */
void mark_lag2(double x, int by)
{
	g_feed.st_lag2_x = x;
	g_feed.st_lag2_by = by;
}

/** @brief Follow the host's lag episodes at one consumer wake and mark the second lag that engages the stretch.
 *
 * An episode opens at a late wake and closes at the first wake on time, or
 * at a wake while held or in the slip guard, which counts no lag. Its
 * opening is recorded (PSYX_SPUFEED_EV_LAG). An episode opening within
 * FEED_ST_LAG_PAIR of the previous one's start marks a second lag, as do
 * every wake of an episode open FEED_ST_LAG_HOLD or longer and every slip. Under
 * OPENPETE_AUDIO_FEED_STRETCH_RULE=single every late wake marks one,
 * guarded or not.
 * @param late The host slipped since the last wake, or its largest deadline lag since then is over FEED_ST_LAG.
 * @param slipped The host slipped since the last wake.
 * @param lag That largest deadline lag, sim periods.
 * @param guarded The feed is held, applies a release this wake, or is in the slip guard after one. */
void note_lag(int late, int slipped, double lag, int guarded)
{
	if (g_feed.st_single < 0)
	{
		const char* rule = getenv("OPENPETE_AUDIO_FEED_STRETCH_RULE");
		g_feed.st_single = rule && !strcmp(rule, "single");
	}
	const double x = (double)g_feed.consumed;
	if (g_feed.st_single && late)
		mark_lag2(x, PSYX_SPUFEED_ST_BY_LAG);
	if (!late || guarded)
	{
		g_feed.lag_open = 0;
		return;
	}
	if (!g_feed.lag_open)
	{
		const int pair = x - g_feed.lag_x0 < FEED_ST_LAG_PAIR;
		g_feed.lag_open = 1;
		g_feed.lag_x0 = x;
		g_feed.lags++;
		feed_event(PSYX_SPUFEED_EV_LAG, lag);
		if (pair && !g_feed.st_single)
			mark_lag2(x, PSYX_SPUFEED_ST_BY_SECOND_LAG);
	}
	else if (x - g_feed.lag_x0 >= FEED_ST_LAG_HOLD && !g_feed.st_single)
		mark_lag2(x, PSYX_SPUFEED_ST_BY_HELD_LAG);
	if (slipped && !g_feed.st_single)
		mark_lag2(x, PSYX_SPUFEED_ST_BY_SLIP);
}

/** @brief Sample the producer's pushed and slipped frames against the device's consumed frames, and refit the producer speed and the drift every FEED_FIT_EVERY wakes once their windows span FEED_SPEED_WIN.
 *
 * Runs at every consumer wake before the producer's requests are applied,
 * so the frames pushed since the last wake are scaled by the tick scale
 * they were pushed at. Slips the host counted while held or in the guard
 * after a release are dropped from the producer's time. */
void update_speed(void)
{
	const double behind = g_feed.sim_behind.load(std::memory_order_relaxed);
	double dslip = behind - g_feed.sp_behind;
	g_feed.sp_behind = behind;
	const unsigned long long slips = g_feed.sim_slips.load(std::memory_order_relaxed);
	const double lag = fmax(g_feed.sim_lag_peak.exchange(0.0, std::memory_order_relaxed), behind - (double)slips);
	const int slipped = slips != g_feed.sp_slips;
	/* A hold edge the consumer applies later this wake (apply_requests) also
	 * guards: the slip the host counts across a release reaches this wake. */
	const int guarded = g_feed.hold.load(std::memory_order_relaxed) || g_feed.slip_guard
	                    || g_feed.hold_gen.load(std::memory_order_acquire) != g_feed.hold_seen;
	if (slipped)
		feed_event(PSYX_SPUFEED_EV_SLIP, (double)(slips - g_feed.sp_slips));
	g_feed.sp_slips = slips;
	const uint64_t dpush = g_feed.pushed - g_feed.sp_pushed;
	g_feed.sp_pushed = g_feed.pushed;
	if (g_feed.hold.load(std::memory_order_relaxed) || g_feed.slip_guard)
	{
		g_feed.slips_dropped += dslip;
		dslip = 0.0;
		if (g_feed.slip_guard) g_feed.slip_guard--;
		if (g_feed.hold.load(std::memory_order_relaxed))
		{
			restart_speed();
			return;
		}
	}
	g_feed.slips_used += dslip;
	if (slipped)
		refit_drift();
	const int late = slipped || lag > FEED_ST_LAG;
	if (late)
		g_feed.st_slip_x = (double)g_feed.consumed;
	note_lag(late, slipped, lag, guarded);
	g_feed.cum_p += (double)dpush / g_feed.nominal;
	g_feed.cum_t += ((double)dpush + dslip * FEED_SLIP_FRAMES) / g_feed.nominal;
	const double x = (double)g_feed.consumed;
	if (g_feed.ring_n)
	{
		const uint32_t last = (g_feed.ring_tail + g_feed.ring_n - 1) % FEED_SPEED_RING;
		if (x <= g_feed.ring_x[last]) return;
	}
	if (g_feed.ring_n == FEED_SPEED_RING)
	{
		g_feed.ring_tail = (g_feed.ring_tail + 1) % FEED_SPEED_RING;
		g_feed.ring_n--;
	}
	{
		/* Welford update of the drift fit over every sample since the refit. */
		const double dx = x - g_feed.drift_x0, dy = g_feed.cum_t - g_feed.df_t0;
		g_feed.df_n += 1.0;
		const double ex = dx - g_feed.df_mx, ey = dy - g_feed.df_my;
		g_feed.df_mx += ex / g_feed.df_n;
		g_feed.df_my += ey / g_feed.df_n;
		g_feed.df_cxx += ex * (dx - g_feed.df_mx);
		g_feed.df_cxy += ex * (dy - g_feed.df_my);
	}
	const uint32_t k = (g_feed.ring_tail + g_feed.ring_n++) % FEED_SPEED_RING;
	g_feed.ring_x[k] = x;
	g_feed.ring_p[k] = g_feed.cum_p;
	g_feed.ring_t[k] = g_feed.cum_t;
	while (g_feed.ring_n > 2 && g_feed.ring_x[g_feed.ring_tail] < x - FEED_SPEED_WIN)
	{
		g_feed.ring_tail = (g_feed.ring_tail + 1) % FEED_SPEED_RING;
		g_feed.ring_n--;
	}
	if (++g_feed.fit_wakes < FEED_FIT_EVERY) return;
	g_feed.fit_wakes = 0;
	double st = 0.0, sp = 0.0;
	if (x - g_feed.speed_x0 >= FEED_SPEED_WIN && ring_slope(g_feed.ring_t, &st) && ring_slope(g_feed.ring_p, &sp)
	    && st > 0.0)
		g_feed.speed = sp / st;
	if (x - g_feed.drift_x0 >= FEED_DRIFT_SPAN && g_feed.df_cxx > 0.0)
	{
		g_feed.drift = fmin(fmax(g_feed.df_cxy / g_feed.df_cxx, 1.0 - FEED_DRIFT_MAX), 1.0 + FEED_DRIFT_MAX);
		g_feed.drift_fits++;
	}
}

/** @brief Frames of data queued at the device plus the FIFO in output frames, net of the pushed frames still to drop.
 * @return The queued depth, output frames. */
double queued_depth(void)
{
	const double rem = (double)g_feed.count - (double)g_feed.skip_in - (g_feed.st_prev + FEED_ST_HOP);
	const double k = g_feed.st_on ? 1.0 / g_feed.st_rate : 1.0;
	return device_queued_data() + (g_feed.st_n + (rem > 0.0 ? rem * k : 0.0)) / g_feed.ratio;
}

void st_restart(void);

/** @brief Fade one frame after a cut in from the held dropped frames while the fade lasts.
 * @param f The frame (L, R), rewritten in place. */
void fade_in(int16_t* f)
{
	if (g_feed.fade_pos >= g_feed.fade_n) return;
	const double w = (double)(g_feed.fade_pos + 1) / (double)(g_feed.fade_n + 1);
	for (int c = 0; c < 2; c++)
		f[c] = (int16_t)lrint((1.0 - w) * g_feed.fade_src[g_feed.fade_pos * 2 + c] + w * f[c]);
	g_feed.fade_pos++;
}

/** @brief Append one pushed frame to the FIFO: dropped while a cut still owes frames (the first ones held for the fade), faded in after a cut, and dropping the oldest frame when the FIFO is full.
 * @param f The frame (L, R). */
void fifo_append(const int16_t* f)
{
	if (g_feed.skip_in)
	{
		if (g_feed.fade_n < FEED_FADE)
		{
			g_feed.fade_src[g_feed.fade_n * 2 + 0] = f[0];
			g_feed.fade_src[g_feed.fade_n * 2 + 1] = f[1];
			g_feed.fade_n++;
		}
		g_feed.skip_in--;
		g_feed.discarded++;
		return;
	}
	if (g_feed.count >= FEED_FIFO_FRAMES)
	{
		g_feed.tail = (g_feed.tail + 1) % FEED_FIFO_FRAMES;
		g_feed.count--;
		g_feed.overflow++;
		st_restart();
		g_feed.ph[g_feed.phase].overflow++;
		if (!g_feed.overflowing)
		{
			g_feed.overflowing = 1;
			feed_event(PSYX_SPUFEED_EV_OVERFLOW, (double)g_feed.overflow);
		}
	}
	int16_t* dst = g_feed.fifo + g_feed.head * 2;
	dst[0] = f[0];
	dst[1] = f[1];
	fade_in(dst);
	g_feed.head = (g_feed.head + 1) % FEED_FIFO_FRAMES;
	g_feed.count++;
}

/** @brief Cut `n` input frames out of the stream at the resampler's read position: the FIFO's oldest frames, then the next pushed frames.
 *
 * The device's queue and the resampler's position are untouched, so the
 * frames before the cut play out as queued. The first FEED_FADE dropped
 * frames are held and the frames after the cut fade in from them (the
 * waveform continues from the frame before the cut). Frames already in the
 * FIFO fade at once; the rest fade as they are pushed. Owns no thread: the
 * caller holds the feed's mutex.
 * @param n Input frames to drop. */
void drop_input(uint32_t n)
{
	const uint32_t now = n < g_feed.count ? n : g_feed.count;
	g_feed.fade_n = g_feed.fade_pos = 0;
	for (; g_feed.fade_n < now && g_feed.fade_n < FEED_FADE; g_feed.fade_n++)
	{
		const uint32_t k = (g_feed.tail + g_feed.fade_n) % FEED_FIFO_FRAMES;
		g_feed.fade_src[g_feed.fade_n * 2 + 0] = g_feed.fifo[k * 2 + 0];
		g_feed.fade_src[g_feed.fade_n * 2 + 1] = g_feed.fifo[k * 2 + 1];
	}
	g_feed.tail = (g_feed.tail + now) % FEED_FIFO_FRAMES;
	g_feed.count -= now;
	g_feed.discarded += now;
	st_restart();
	g_feed.skip_in = n - now;
	for (uint32_t i = 0; !g_feed.skip_in && i < g_feed.count && g_feed.fade_pos < g_feed.fade_n; i++)
		fade_in(g_feed.fifo + ((g_feed.tail + i) % FEED_FIFO_FRAMES) * 2);
}

/** @brief Drop the queued depth's `surplus` output frames through drop_input, record event `kind`, and restart the smoothed depth from the depth left.
 * @param surplus Output frames to drop, > 0.
 * @param kind The event (PSYX_SPUFEED_EV_LAG_DROP or PSYX_SPUFEED_EV_STEP_DROP). */
void drop_surplus(double surplus, int kind)
{
	drop_input((uint32_t)(surplus * g_feed.ratio));
	feed_event(kind, surplus);
	g_feed.depth_s = g_feed.depth_top_s = queued_depth();
	memset(g_feed.top_ring, 0, sizeof g_feed.top_ring);
}

/** @brief The input frame `i` past the FIFO's tail, channel `c`. */
inline double in_at(int i, int c)
{
	return g_feed.fifo[((g_feed.tail + (uint32_t)i) % FEED_FIFO_FRAMES) * 2 + c];
}

/** @brief The input at fractional position `x` past the FIFO's tail, channel `c`, linearly interpolated. */
inline double in_at_f(double x, int c)
{
	const double fl = floor(x);
	const double f = x - fl;
	const int i = (int)fl;
	return f > 0.0 ? (1.0 - f) * in_at(i, c) + f * in_at(i + 1, c) : in_at(i, c);
}

/** @brief Release `r` input frames from the FIFO's tail (consumed by the stage) and move the segment state with it. */
void st_release(int r)
{
	if (r <= 0) return;
	if ((uint32_t)r > g_feed.count) r = (int)g_feed.count;
	g_feed.tail = (g_feed.tail + (uint32_t)r) % FEED_FIFO_FRAMES;
	g_feed.count -= (uint32_t)r;
	g_feed.taken += (uint64_t)r;
	g_feed.st_prev -= r;
	g_feed.st_nominal -= r;
}

/** @brief Restart the segment state at the FIFO's tail (after a cut, an overflow or a hold's release): the next output copies from the tail. */
void st_restart(void)
{
	g_feed.st_prev = -FEED_ST_HOP;
	g_feed.st_nominal = (double)g_feed.st_prev;
}

/** @brief Append one frame to the stage ring.
 * @param l Left.
 * @param r Right. */
void st_put(double l, double r)
{
	int16_t* d = g_feed.st_ring + g_feed.st_head * 2;
	d[0] = (int16_t)lrint(fmin(fmax(l, -32768.0), 32767.0));
	d[1] = (int16_t)lrint(fmin(fmax(r, -32768.0), 32767.0));
	g_feed.st_head = (g_feed.st_head + 1) % FEED_ST_RING;
	g_feed.st_n++;
}

/** @brief The segment start within +-FEED_ST_SEARCH of `nominal` whose first half best matches the continuation of the last segment, by normalized cross-correlation of the channel sum; coarse on every second lag and frame, refined by one lag, then to a fraction of a frame by a parabola through the scores at the best lag and its neighbours.
 * @param nominal The nominal start, frames past the tail (>= FEED_ST_SEARCH).
 * @param corr Receives the best normalized correlation, or -1 when the continuation is quieter than FEED_ST_QUIET RMS (no match to measure).
 * @return The start, frames past the tail (fractional). */
double st_search(int nominal, double* corr)
{
	static float ref[FEED_ST_HOP], win[2 * FEED_ST_SEARCH + FEED_ST_HOP];
	const int L = FEED_ST_HOP, base = nominal - FEED_ST_SEARCH;
	const double cont = g_feed.st_prev + FEED_ST_HOP;
	for (int i = 0; i < L; i++)
		ref[i] = (float)(in_at_f(cont + i, 0) + in_at_f(cont + i, 1));
	for (int i = 0; i < 2 * FEED_ST_SEARCH + L; i++)
		win[i] = (float)(in_at(base + i, 0) + in_at(base + i, 1));
	auto score = [&](int off, int step, double* norm) {
		double xy = 0.0, yy = 0.0, xx = 0.0;
		for (int i = 0; i < L; i += step)
		{
			xy += (double)ref[i] * win[off + i];
			yy += (double)win[off + i] * win[off + i];
			xx += (double)ref[i] * ref[i];
		}
		*norm = (xx > 0.0 && yy > 0.0) ? xy / sqrt(xx * yy) : 0.0;
		return yy > 0.0 ? xy / sqrt(yy) : 0.0;
	};
	int best = FEED_ST_SEARCH;
	double bs = -1e300, n = 0.0;
	for (int off = 0; off <= 2 * FEED_ST_SEARCH; off += 2)
	{
		const double v = score(off, 2, &n);
		if (v > bs) { bs = v; best = off; }
	}
	const int c0 = best;
	double v[3] = {}, nv[3] = {};
	int ok[3] = {};
	bs = -1e300;
	for (int d = -1; d <= 1; d++)
	{
		const int off = c0 + d;
		if (off < 0 || off > 2 * FEED_ST_SEARCH) continue;
		v[d + 1] = score(off, 1, &nv[d + 1]);
		ok[d + 1] = 1;
		if (v[d + 1] > bs) { bs = v[d + 1]; best = off; }
	}
	double xx = 0.0;
	for (int i = 0; i < L; i++) xx += (double)ref[i] * ref[i];
	*corr = xx >= FEED_ST_QUIET * FEED_ST_QUIET * L ? nv[best - c0 + 1] : -1.0;
	double frac = 0.0;
	const int k = best - c0 + 1;
	if (k == 1 && ok[0] && ok[2])
	{
		const double den = v[0] - 2.0 * v[1] + v[2];
		if (den < 0.0) frac = fmin(fmax(0.5 * (v[0] - v[2]) / den, -0.5), 0.5);
	}
	return base + best + frac;
}

/** @brief Fill the stage ring to FEED_ST_LEAD frames: copy input frames unchanged while disengaged, or emit stretched hops while engaged, as far as the FIFO holds the input each needs. */
void st_fill(void)
{
	while (g_feed.st_n < FEED_ST_LEAD)
	{
		const double cont = g_feed.st_prev + FEED_ST_HOP;   /* the input that continues the last segment */
		if (!g_feed.st_on)
		{
			const int avail = (int)g_feed.count - (int)g_feed.skip_in - (int)cont;
			int k = FEED_ST_LEAD - (int)g_feed.st_n;
			if (k > avail) k = avail;
			if (k <= 0) return;
			for (int i = 0; i < k; i++)
				st_put(in_at((int)cont + i, 0), in_at((int)cont + i, 1));
			g_feed.st_prev += k;
			g_feed.st_nominal = g_feed.st_prev;
			st_release((int)(g_feed.st_prev + FEED_ST_HOP));
			continue;
		}
		const double nominal = fmax(g_feed.st_nominal + FEED_ST_HOP * g_feed.st_rate, (double)FEED_ST_SEARCH);
		const int nom = (int)lrint(nominal);
		const int need = (int)ceil(fmax(nom + FEED_ST_SEARCH + FEED_ST_HOP, cont + FEED_ST_HOP)) + 2;
		if ((int)g_feed.count - (int)g_feed.skip_in < need) return;
		double corr = 0.0;
		const double cur = st_search(nom, &corr);
		for (int i = 0; i < FEED_ST_HOP; i++)
		{
			const double w = 0.5 - 0.5 * cos(FEED_TWO_PI * i / FEED_ST_N);   /* rising half; the falling half is 1 - w */
			st_put((1.0 - w) * in_at_f(cont + i, 0) + w * in_at_f(cur + i, 0),
			       (1.0 - w) * in_at_f(cont + i, 1) + w * in_at_f(cur + i, 1));
		}
		g_feed.st_hops++;
		if (corr >= 0.0)
			g_feed.st_corr_hist[(int)lrint(fmin(corr, 1.0) * 100.0)]++;
		g_feed.st_prev = cur;
		g_feed.st_nominal = nominal;
		const double keep = fmin(cur + FEED_ST_HOP, nominal + FEED_ST_HOP * FEED_ST_FLOOR - FEED_ST_SEARCH);
		st_release((int)floor(keep));
	}
}

/** @brief Engage or release the stretch from the measured producer speed and the host's second lag, and set the engaged stretch rate from the speed and the smoothed depth error. */
void st_control(void)
{
	const double since_slip = (double)g_feed.consumed - g_feed.st_slip_x;
	const double since_lag2 = (double)g_feed.consumed - g_feed.st_lag2_x;
	const int slow_now = since_lag2 < FEED_ST_SLIP_RECENT && g_feed.depth_s < g_feed.target;
	if (!g_feed.st_on && (g_feed.speed < FEED_ST_ENGAGE || slow_now))
	{
		g_feed.st_on = 1;
		g_feed.st_engages++;
		feed_event(PSYX_SPUFEED_EV_STRETCH, g_feed.speed < FEED_ST_ENGAGE ? PSYX_SPUFEED_ST_BY_SPEED : g_feed.st_lag2_by);
	}
	else if (g_feed.st_on && g_feed.speed > FEED_ST_RELEASE && since_slip > FEED_SPEED_WIN)
	{
		g_feed.st_on = 0;
		g_feed.st_prev = floor(g_feed.st_prev + 0.5);   /* the copy resumes on a whole frame */
		g_feed.st_nominal = g_feed.st_prev;
		feed_event(PSYX_SPUFEED_EV_STRETCH_END, 0.0);
	}
	const double e = g_feed.playing ? (g_feed.depth_s - g_feed.target) / g_feed.target : 0.0;
	g_feed.st_rate = fmin(fmax(g_feed.speed + FEED_ST_KD * e, FEED_ST_FLOOR), FEED_ST_CEIL);
}

/** @brief One output frame from the FIFO at the current ratio (4-point cubic Hermite); 0 when fewer than three frames are queued. */
int resample_frame(int16_t* out)
{
	if (g_feed.st_n < 3) st_fill();
	if (g_feed.st_n < 3) return 0;
	const uint32_t cap = FEED_ST_RING;
	const int16_t* f = g_feed.st_ring;
	const uint32_t i0 = g_feed.st_tail, i1 = (i0 + 1) % cap, i2 = (i0 + 2) % cap;
	const double t = g_feed.pos;
	for (int c = 0; c < 2; c++)
	{
		const double ym1 = g_feed.prev[c], y0 = f[i0 * 2 + c], y1 = f[i1 * 2 + c], y2 = f[i2 * 2 + c];
		const double c0 = y0;
		const double c1 = 0.5 * (y1 - ym1);
		const double c2 = ym1 - 2.5 * y0 + 2.0 * y1 - 0.5 * y2;
		const double c3 = 0.5 * (y2 - ym1) + 1.5 * (y0 - y1);
		double v = ((c3 * t + c2) * t + c1) * t + c0;
		if (v > 32767.0) v = 32767.0;
		if (v < -32768.0) v = -32768.0;
		out[c] = (int16_t)lrint(v);
	}
	g_feed.pos += g_feed.ratio;
	while (g_feed.pos >= 1.0 && g_feed.st_n > 0)
	{
		g_feed.prev[0] = f[g_feed.st_tail * 2 + 0];
		g_feed.prev[1] = f[g_feed.st_tail * 2 + 1];
		g_feed.st_tail = (g_feed.st_tail + 1) % cap;
		g_feed.st_n--;
		g_feed.pos -= 1.0;
		if (g_feed.st_n < 3) st_fill();
	}
	return 1;
}

/** @brief Limit `v` to +-`lim`.
 * @param v The value.
 * @param lim The non-negative limit.
 * @return `v` clamped to [-lim, lim]. */
double clampd(double v, double lim)
{
	return v > lim ? lim : (v < -lim ? -lim : v);
}

/** @brief Set the resampling ratio: the tick scale times the drift, trimmed by the smoothed depth's error past the deadband within FEED_TRIM_MAX, approached at FEED_SLEW; and smooth the top-of-sawtooth depth.
 * @param depth Frames of data queued at the device plus the FIFO in output frames.
 * @param top The depth with the FIFO at its largest count since the last wake, output frames. */
void update_ratio(double depth, double top)
{
	const double dt = (double)(g_feed.consumed - g_feed.ctl_consumed);
	g_feed.ctl_consumed = g_feed.consumed;
	g_feed.rate = g_feed.nominal * g_feed.drift;
	if (!g_feed.playing)
	{
		g_feed.ratio = g_feed.rate;
		return;
	}
	if (dt > 0.0)
	{
		const double a = 1.0 - exp(-dt / FEED_DEPTH_TAU);
		g_feed.depth_s += a * (depth - g_feed.depth_s);
		g_feed.depth_top_s += a * (top - g_feed.depth_top_s);
	}
	const double e = g_feed.depth_s - g_feed.target;
	const double mag = fabs(e) - g_feed.deadband;
	const double e_db = mag > 0.0 ? copysign(mag, e) / g_feed.target : 0.0;
	g_feed.integ = clampd(g_feed.integ + FEED_KI * e_db * dt / FEED_RATE, FEED_TRIM_MAX);
	if (g_feed.speed < FEED_TRIM_SPEED)
		g_feed.integ = 0.0;
	const double trim = g_feed.speed < FEED_TRIM_SPEED ? 0.0 : clampd(FEED_KP * e_db + g_feed.integ, FEED_TRIM_MAX);
	const double want = g_feed.rate * (1.0 + trim);
	const double step = FEED_SLEW * g_feed.ratio * dt / FEED_RATE;
	g_feed.ratio += clampd(want - g_feed.ratio, step);
	if (g_feed.ratio < 0.05) g_feed.ratio = 0.05;
	if (g_feed.ratio > 8.0) g_feed.ratio = 8.0;
}

/** @brief Drop the depth over the target once the smoothed top-of-sawtooth depth is more than one catch-up burst over it, and restart the depth trim.
 *
 * The test and the cut read the depth's top over the last VBL of wakes
 * (depth_top), near the depth right after a push, not the wake-grid
 * sample, which sits about half a push lower on average. Such a depth
 * outlasts the trim, which drains at most FEED_TRIM_MAX of the device's
 * rate. A cut still owed by the next pushes defers the test. */
void bound_latency(void)
{
	if (!g_feed.playing || g_feed.skip_in || g_feed.depth_top_s <= g_feed.target + FEED_BURST)
		return;
	const double surplus = queued_depth() - g_feed.target;
	if (surplus <= 0.0)
		return;
	drop_surplus(surplus, PSYX_SPUFEED_EV_LAG_DROP);
	g_feed.integ = 0.0;
}

/** @brief Fold `n` resampled frames of s_fill into the output hash (FNV-1a over the bytes). */
void hash_frames(int n)
{
	const uint8_t* b = (const uint8_t*)s_fill;
	uint64_t h = g_feed.out_hash;
	for (int i = 0; i < n * 4; i++)
		h = (h ^ b[i]) * 0x100000001b3ULL;
	g_feed.out_hash = h;
}

/** @brief Append `n` frames to the device-output tap: `frames`, or silence when NULL.
 * @param frames Interleaved L, R frames, or NULL for silence.
 * @param n Frames. */
void tap_write(const int16_t* frames, int n)
{
	if (!g_feed.tap || n <= 0) return;
	if (frames)
		fwrite(frames, 4, (size_t)n, g_feed.tap);
	else
	{
		static const int16_t zero[FEED_PERIOD * 2] = {};
		for (int left = n; left > 0; left -= FEED_PERIOD)
			fwrite(zero, 4, (size_t)(left < FEED_PERIOD ? left : FEED_PERIOD), g_feed.tap);
	}
	g_feed.tap_frames += (uint64_t)n;
}

/** @brief Queue one device buffer of `n` frames from s_fill (OpenAL only); 0 when no buffer is free. */
int queue_al(int n, int silence)
{
	int slot = -1;
	for (int i = 0; i < FEED_BUFFERS; i++)
		if (!g_feed.buf_busy[i]) { slot = i; break; }
	if (slot < 0) return 0;
	alBufferData(g_feed.buffers[slot], AL_FORMAT_STEREO16, s_fill, n * 4, FEED_RATE);
	alSourceQueueBuffers(g_feed.source, 1, &g_feed.buffers[slot]);
	g_feed.buf_busy[slot] = 1;
	g_feed.buf_frames[slot] = n;
	g_feed.buf_silence[slot] = silence;
	g_feed.queue_order[g_feed.queue_n++] = (uint32_t)slot;
	tap_write(s_fill, n);
	return 1;
}

/** @brief Queue resampled data up to the target depth, start data once the queued silence plus the FIFO reach the target, and keep the device fed with silence while no data plays.
 *
 * The device never runs dry: while data is not playing (startup, a hold,
 * after an underrun) silence keeps FEED_SILENCE_MIN queued, so the frames
 * it consumes keep measuring its clock. Data starts behind that silence and
 * the producer keeps pushing while it plays out, so data starts once the
 * silence and the FIFO together reach the target: the data depth reaches
 * the target as the silence ends. */
void refill(void)
{
	int queued = device_queued();
	const double depth = queued_depth();
	g_feed.top_ring[g_feed.top_i++ % FEED_TOP_WAKES] = depth;
	g_feed.depth_top = depth;
	for (int i = 0; i < FEED_TOP_WAKES; i++)
		if (g_feed.top_ring[i] > g_feed.depth_top) g_feed.depth_top = g_feed.top_ring[i];
	update_ratio(depth, g_feed.depth_top);
	bound_latency();
	if (!g_feed.playing && !g_feed.hold && queued + (double)g_feed.count / g_feed.ratio >= g_feed.target)
	{
		g_feed.playing = 1;
		g_feed.primes++;
		g_feed.ph[g_feed.phase].primes++;
		g_feed.depth_s = g_feed.depth_top_s = g_feed.target;
		memset(g_feed.top_ring, 0, sizeof g_feed.top_ring);
		g_feed.integ = 0.0;
		feed_event(PSYX_SPUFEED_EV_PRIME, (double)g_feed.target);
	}
	if (g_feed.playing)
	{
		while (queued < g_feed.target + FEED_BUF_FRAMES)
		{
			int n = 0;
			while (n < FEED_BUF_FRAMES && resample_frame(s_fill + n * 2))
				n++;
			if (n == 0) break;
			hash_frames(n);
			if (g_feed.sim)
			{
				g_feed.sim_queued += n;
				tap_write(s_fill, n);
			}
			else if (!queue_al(n, 0))
				break;
			queued += n;
			if (n < FEED_BUF_FRAMES) break;
		}
	}
	else if (!g_feed.sim)
	{
		memset(s_fill, 0, sizeof(s_fill));
		while (queued < FEED_SILENCE_MIN && queue_al(FEED_BUF_FRAMES, 1))
			queued += FEED_BUF_FRAMES;
	}
	if (!g_feed.sim && g_feed.queue_n > 0)
	{
		ALint state = AL_STOPPED;
		alGetSourcei(g_feed.source, AL_SOURCE_STATE, &state);
		if (state != AL_PLAYING)
			alSourcePlay(g_feed.source);
	}
}

/** @brief The device found less data than it consumes: stop data (the next data starts from the target again) and count an underrun unless held. */
void starve(void)
{
	if (!g_feed.playing) return;
	g_feed.playing = 0;
	if (!g_feed.hold)
	{
		g_feed.underruns++;
		g_feed.ph[g_feed.phase].underruns++;
	}
	feed_event(g_feed.hold ? PSYX_SPUFEED_EV_DRAIN : PSYX_SPUFEED_EV_UNDERRUN, 0.0);
}

/** @brief Reclaim the OpenAL buffers the source has processed, counting their frames as consumed; a source found stopped, or a data queue under one period, starves. */
void reclaim_al(void)
{
	ALint processed = 0;
	alGetSourcei(g_feed.source, AL_BUFFERS_PROCESSED, &processed);
	while (processed-- > 0 && g_feed.queue_n > 0)
	{
		ALuint b = 0;
		alSourceUnqueueBuffers(g_feed.source, 1, &b);
		const uint32_t slot = g_feed.queue_order[0];
		memmove(g_feed.queue_order, g_feed.queue_order + 1, (size_t)(g_feed.queue_n - 1) * sizeof(uint32_t));
		g_feed.queue_n--;
		g_feed.consumed += (uint64_t)g_feed.buf_frames[slot];
		(g_feed.buf_silence[slot] ? g_feed.silence_out : g_feed.data_out) += (uint64_t)g_feed.buf_frames[slot];
		g_feed.buf_busy[slot] = 0;
		note_depth(device_queued());
	}
	ALint state = AL_STOPPED;
	alGetSourcei(g_feed.source, AL_SOURCE_STATE, &state);
	if (g_feed.queue_n == 0 || state != AL_PLAYING)
		starve();
}

/** @brief Run the synthetic device's periods that start at or before `to` on its clock: each consumes FEED_PERIOD frames, the shortfall played as silence; a short period while data plays starves.
 * @param to The device clock, s. */
void sim_advance(double to)
{
	const double period = (double)FEED_PERIOD / (FEED_RATE * (1.0 + g_feed.sim_drift));
	while (g_feed.sim_dev_next <= to)
	{
		g_feed.sim_dev_next += period;
		if (g_feed.sim_queued >= FEED_PERIOD)
		{
			g_feed.sim_queued -= FEED_PERIOD;
			g_feed.data_out += FEED_PERIOD;
		}
		else
		{
			g_feed.data_out += (uint64_t)g_feed.sim_queued;
			g_feed.silence_out += (uint64_t)(FEED_PERIOD - g_feed.sim_queued);
			tap_write(nullptr, FEED_PERIOD - g_feed.sim_queued);
			g_feed.sim_queued = 0;
			starve();
		}
		g_feed.consumed += FEED_PERIOD;
		note_depth(g_feed.sim_queued);
	}
}

/** @brief Step the producer's nominal rate to `rate`: rescale the ratio by new/old, size the target for the new push spacing, and drop the depth's surplus over the new target.
 *
 * The measured drift carries over; the ratio steps with the producer (a
 * pitch step, the waveform continuous at the resampler's position). The
 * FIFO is resampled into the device at the new ratio at once, since at a
 * slower rate the next push is further away than the device's queue
 * covers. A depth more than the deadband over the new target (a step up
 * from a slow rate, whose longer push spacing held more queued) is dropped
 * (drop_surplus) from the FIFO's oldest frames and then from the next
 * pushes, so the cut
 * meets the pitch step where the device's queue ends. The smoothed depth
 * restarts from the depth at the new ratio, net of the frames still to
 * drop, which the controller's depth also nets out.
 * @param rate The new nominal rate, > 0. */
void step_nominal(double rate)
{
	const double k = rate / g_feed.nominal;
	g_feed.nominal = rate;
	g_feed.rate = g_feed.nominal * g_feed.drift;
	g_feed.ratio = fmin(fmax(g_feed.ratio * k, 0.05), 8.0);
	const int excess = rate < 1.0 ? (int)ceil(FEED_VBL_FRAMES / rate) - FEED_VBL_FRAMES : 0;
	g_feed.target = FEED_TARGET + FEED_EXCESS_MUL * excess;
	g_feed.deadband = FEED_DEADBAND + excess;
	g_feed.integ = 0.0;
	g_feed.skip_in = 0;
	refit_drift();
	if (!g_feed.open && !g_feed.sim)
		return;
	const double surplus = queued_depth() - g_feed.target;
	if (g_feed.playing && surplus > g_feed.deadband)
		drop_surplus(surplus, PSYX_SPUFEED_EV_STEP_DROP);
	g_feed.depth_s = g_feed.depth_top_s = queued_depth();
	memset(g_feed.top_ring, 0, sizeof g_feed.top_ring);
	refill();
}

/** @brief Apply the producer's requests: a hold edge (stop data, restart the depth trim, the speed and drift windows and, at a release, the slip guard and the synthetic device's start stall) and a nominal-rate change (step_nominal).
 *
 * Runs on the consumer at its wake, under the feed's mutex. The FIFO side
 * of a release (the frames from before the hold are discarded) is done by
 * PsyX_SPUFeed_SetHold itself, so frames the producer pushes after the
 * release are never discarded by a late edge. Two edges between wakes
 * apply as one at the current hold state. */
void apply_requests(void)
{
	const unsigned gen = g_feed.hold_gen.load(std::memory_order_acquire);
	if (gen != g_feed.hold_seen)
	{
		g_feed.hold_seen = gen;
		const int on = g_feed.hold.load(std::memory_order_acquire);
		g_feed.playing = 0;
		g_feed.integ = 0.0;
		restart_speed();
		if (!on)
		{
			g_feed.slip_guard = FEED_SLIP_GUARD;
			if (g_feed.sim && g_feed.sim_start_stall > 0.0)
			{
				g_feed.sim_dev_next = g_feed.sim_now + g_feed.sim_start_stall;
				g_feed.sim_start_stall = 0.0;
			}
		}
		feed_event(on ? PSYX_SPUFEED_EV_HOLD : PSYX_SPUFEED_EV_RELEASE, (double)g_feed.discarded);
	}
	const double want = g_feed.nominal_req.load(std::memory_order_acquire);
	if (want > 0.0 && want != g_feed.nominal)
		step_nominal(want);
}

/** @brief One consumer wake: reclaim the device's finished buffers (OpenAL), sample the producer's speed and drift, apply the producer's requests, queue resampled frames up to the target, and sample the pitch and the timeline.
 *
 * The synthetic device's periods up to the wake are run by the caller
 * (PsyX_SPUFeed_SimRunTo). The caller holds the feed's mutex. */
void consume(void)
{
	if (!g_feed.sim)
		reclaim_al();
	update_speed();
	apply_requests();
	st_control();
	refill();
	note_pitch();
	periodic_event();
}

} // namespace

extern "C" void PsyX_SPUFeed_Prepare(void)
{
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	if (!g_feed.fifo) g_feed.fifo = (int16_t*)calloc(FEED_FIFO_FRAMES * 2, sizeof(int16_t));
}

extern "C" int PsyX_SPUFeed_Open(void)
{
	PsyX_SPUFeed_Prepare();
	/* The open flag is set under the mutex every consumer takes before it
	 * reads it, so a thread that opens the device publishes the source to
	 * the producer and the host loop. */
	SDL_LockMutex(g_feed.mx);
	int ok = 1;
	if (!g_feed.open && !g_feed.sim)
	{
		alGenSources(1, &g_feed.source);
		alGenBuffers(FEED_BUFFERS, g_feed.buffers);
		ok = alGetError() == AL_NO_ERROR;
		if (ok)
		{
			alSourcei(g_feed.source, AL_SOURCE_RELATIVE, AL_TRUE);
			if (alIsExtensionPresent("AL_SOFT_direct_channels"))
				alSourcei(g_feed.source, AL_DIRECT_CHANNELS_SOFT, AL_TRUE);
			alSourcef(g_feed.source, AL_GAIN, 1.0f);
			g_feed.open = 1;
		}
	}
	SDL_UnlockMutex(g_feed.mx);
	return ok;
}

extern "C" void PsyX_SPUFeed_Close(void)
{
	if (!g_feed.mx) return;
	SDL_LockMutex(g_feed.mx);
	if (g_feed.open)
	{
		alSourceStop(g_feed.source);
		alSourcei(g_feed.source, AL_BUFFER, 0);
		alDeleteSources(1, &g_feed.source);
		alDeleteBuffers(FEED_BUFFERS, g_feed.buffers);
		memset(g_feed.buf_busy, 0, sizeof(g_feed.buf_busy));
		g_feed.queue_n = 0;
		g_feed.open = 0;
		g_feed.playing = 0;
	}
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_Simulate(double drift, unsigned int seed, double start_stall)
{
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	if (!g_feed.fifo) g_feed.fifo = (int16_t*)calloc(FEED_FIFO_FRAMES * 2, sizeof(int16_t));
	g_feed.sim = 1;
	g_feed.sim_drift = drift;
	g_feed.sim_rng = seed ? seed : 1;
	g_feed.sim_start_stall = start_stall > 0.0 ? start_stall : 0.0;
}

extern "C" int PsyX_SPUFeed_Simulated(void)
{
	return g_feed.sim;
}

extern "C" long long PsyX_SPUFeed_WakePeriodNs(void)
{
	return FEED_WAKE_NS;
}

extern "C" void PsyX_SPUFeed_Push(const short* frames, int n)
{
	if (!g_feed.mx || !frames || n <= 0 || (!g_feed.open && !g_feed.sim)) return;
	SDL_LockMutex(g_feed.mx);
	const int phase = g_feed.phase.load(std::memory_order_relaxed);
	if (g_feed.hold.load(std::memory_order_relaxed))
	{
		g_feed.held += (uint64_t)n;
		g_feed.ph[phase].held += (uint64_t)n;
		SDL_UnlockMutex(g_feed.mx);
		return;
	}
	for (int i = 0; i < n; i++)
	{
		if (g_feed.tone_hz > 0.0)
		{
			const int16_t v = (int16_t)lrint(FEED_TONE_AMP * sin(g_feed.tone_phase));
			const int16_t f[2] = { v, v };
			g_feed.tone_phase = fmod(g_feed.tone_phase + FEED_TWO_PI * g_feed.tone_hz / FEED_RATE, FEED_TWO_PI);
			fifo_append(f);
		}
		else
			fifo_append(frames + i * 2);
	}
	g_feed.pushed += (uint64_t)n;
	g_feed.ph[phase].pushed += (uint64_t)n;
	if (g_feed.overflowing && g_feed.count < FEED_FIFO_FRAMES)
	{
		g_feed.overflowing = 0;
		feed_event(PSYX_SPUFEED_EV_OVERFLOW_END, (double)g_feed.overflow);
	}
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_Consume(void)
{
	if (!g_feed.mx) return;
	SDL_LockMutex(g_feed.mx);
	if (g_feed.open && !g_feed.sim)
		consume();
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_SimRunTo(long long now_ns)
{
	if (!g_feed.mx || !g_feed.sim) return;
	SDL_LockMutex(g_feed.mx);
	if (!g_feed.sim_started)
	{
		/* The device starts with the clock's first step. */
		g_feed.sim_started = 1;
		g_feed.sim_wake_next = now_ns;
		g_feed.sim_dev_next = (double)now_ns * 1e-9;
	}
	while (g_feed.sim_wake_next <= now_ns)
	{
		g_feed.sim_now = (double)g_feed.sim_wake_next * 1e-9;
		sim_advance(g_feed.sim_now);
		consume();
		g_feed.sim_wake_next += FEED_WAKE_NS;
	}
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" double PsyX_SPUFeed_SimProducerDelay(long long now_ns)
{
	if (!g_feed.mx || !g_feed.sim) return 0.0;
	SDL_LockMutex(g_feed.mx);
	const double t = (double)now_ns * 1e-9;
	if (!g_feed.sim_stall_armed)
	{
		g_feed.sim_stall_armed = 1;
		g_feed.sim_next_stall = t + 1.0;
	}
	double d = (double)(sim_rand() % 1000) * 1e-6;
	if (t >= g_feed.sim_next_stall)
	{
		/* 45 ms, at most 3 VBL periods at the nominal rate: a longer stall
		 * passes the host's slip threshold (4 periods) and the host
		 * discards the time instead of catching up. */
		const double vbl_s = 37609.0 / 2250000.0 / g_feed.nominal_req.load(std::memory_order_acquire);
		d = fmin(0.045, 3.0 * vbl_s);
		g_feed.sim_next_stall = t + 1.5 + (double)(sim_rand() % 1000) * 1e-3;
	}
	SDL_UnlockMutex(g_feed.mx);
	return d;
}

extern "C" void PsyX_SPUFeed_SetHold(int on)
{
	if (!g_feed.mx) return;
	SDL_LockMutex(g_feed.mx);
	on = on ? 1 : 0;
	if (on != g_feed.hold.load(std::memory_order_relaxed))
	{
		if (!on)
		{
			/* Restart from silence: the frames left from before the hold
			 * belong to a timeline the device has already moved past. The
			 * consumer restarts data, the depth trim and the speed and drift windows when
			 * it applies the edge (apply_requests). */
			g_feed.discarded += g_feed.count;
			g_feed.count = 0;
			g_feed.tail = g_feed.head;
			g_feed.pos = 0.0;
			g_feed.st_n = g_feed.st_head = g_feed.st_tail = 0;
			st_restart();
			g_feed.skip_in = 0;
			g_feed.fade_n = g_feed.fade_pos = 0;
		}
		g_feed.hold.store(on, std::memory_order_release);
		g_feed.hold_gen.fetch_add(1, std::memory_order_acq_rel);
	}
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_SetPhase(int phase, const char* name, int tag)
{
	if (phase < 0 || phase >= PSYX_SPUFEED_PHASES) return;
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	SDL_LockMutex(g_feed.mx);
	if (name && !g_feed.phase_name[phase][0])
		snprintf(g_feed.phase_name[phase], sizeof g_feed.phase_name[phase], "%s", name);
	g_feed.tag.store(tag, std::memory_order_relaxed);
	if (phase != g_feed.phase.load(std::memory_order_relaxed))
	{
		g_feed.phase.store(phase, std::memory_order_relaxed);
		feed_event(PSYX_SPUFEED_EV_PHASE, 0.0);
	}
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_SetLog(const char* path)
{
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	SDL_LockMutex(g_feed.mx);
	if (g_feed.log) fclose(g_feed.log);
	g_feed.log = (path && *path) ? fopen(path, "w") : nullptr;
	g_feed.log_t0 = SDL_GetTicksNS();
	g_feed.log_next = 0;
	const char* every = getenv("OPENPETE_AUDIO_FEED_LOG_EVERY");
	g_feed.log_every = every ? strtoull(every, nullptr, 10) : 0;
	if (g_feed.log)
		fputs("# ms event tag phase hold playing pushed held taken overflow discarded fifo dev consumed data_out silence_out underruns ratio rate slips drift speed nominal behind depth low stretch st_rate value\n", g_feed.log);
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_SetTap(const char* path)
{
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	SDL_LockMutex(g_feed.mx);
	if (g_feed.tap) fclose(g_feed.tap);
	g_feed.tap = (path && *path) ? fopen(path, "wb") : nullptr;
	g_feed.tap_frames = 0;
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_SetNominalRate(double rate)
{
	if (rate > 0.0)
		g_feed.nominal_req.store(rate, std::memory_order_release);
}

extern "C" void PsyX_SPUFeed_SetTone(double hz)
{
	if (!g_feed.mx) g_feed.mx = SDL_CreateMutex();
	SDL_LockMutex(g_feed.mx);
	g_feed.tone_hz = hz > 0.0 ? hz : 0.0;
	g_feed.tone_phase = 0.0;
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" void PsyX_SPUFeed_NoteSimSlips(unsigned long long periods)
{
	g_feed.sim_slips.store(periods, std::memory_order_relaxed);
}

extern "C" void PsyX_SPUFeed_NoteSimLag(double periods)
{
	g_feed.sim_behind.store(periods, std::memory_order_relaxed);
	const double lag = periods - (double)g_feed.sim_slips.load(std::memory_order_relaxed);
	double peak = g_feed.sim_lag_peak.load(std::memory_order_relaxed);
	while (lag > peak && !g_feed.sim_lag_peak.compare_exchange_weak(peak, lag, std::memory_order_relaxed))
	{
	}
}
extern "C" void PsyX_SPUFeed_GetStats(PsyX_SPUFeed_Stats* out)
{
	if (!out) return;
	memset(out, 0, sizeof(*out));
	if (!g_feed.mx) return;
	SDL_LockMutex(g_feed.mx);
	out->pushed = g_feed.pushed;
	out->held = g_feed.held;
	out->overflow = g_feed.overflow;
	out->consumed = g_feed.consumed;
	out->pulls = g_feed.pulls;
	out->underruns = g_feed.underruns;
	out->primes = g_feed.primes;
	out->target = g_feed.target;
	out->depth_min = g_feed.depth_min == (1 << 30) ? -1 : g_feed.depth_min;
	uint64_t total = 0;
	for (int i = 0; i < 64; i++) total += g_feed.depth_hist[i];
	const double qs[3] = { 0.01, 0.50, 0.99 };
	int* dst[3] = { &out->depth_p01, &out->depth_p50, &out->depth_p99 };
	for (int q = 0; q < 3; q++)
	{
		*dst[q] = -1;
		if (!total) continue;
		uint64_t acc = 0;
		const uint64_t want = (uint64_t)ceil(qs[q] * (double)total);
		for (int i = 0; i < 64; i++)
		{
			acc += g_feed.depth_hist[i];
			if (acc >= want) { *dst[q] = i * 128; break; }
		}
	}
	out->ratio = g_feed.ratio;
	out->rate = g_feed.rate;
	out->taken = g_feed.taken;
	out->discarded = g_feed.discarded;
	out->fifo = g_feed.count;
	out->data_out = g_feed.data_out;
	out->silence_out = g_feed.silence_out;
	out->out_hash = g_feed.out_hash;
	out->tap_frames = g_feed.tap_frames;
	out->st_hops = g_feed.st_hops;
	out->st_engages = g_feed.st_engages;
	out->st_on = g_feed.st_on;
	{
		uint64_t n = 0, acc = 0;
		for (int i = 0; i <= 100; i++) n += g_feed.st_corr_hist[i];
		out->st_corr_p01 = out->st_corr_p50 = -1.0;
		for (int i = 0; i <= 100 && n; i++)
		{
			acc += g_feed.st_corr_hist[i];
			if (out->st_corr_p01 < 0.0 && acc >= (uint64_t)ceil(0.01 * n)) out->st_corr_p01 = i / 100.0;
			if (out->st_corr_p50 < 0.0 && acc >= (uint64_t)ceil(0.50 * n)) out->st_corr_p50 = i / 100.0;
		}
	}
	out->lags = g_feed.lags;
	out->tempo_lo = g_feed.tempo_lo;
	out->tempo_hi = g_feed.tempo_hi;
	out->drift = g_feed.drift;
	out->speed = g_feed.speed;
	out->drift_fits = g_feed.drift_fits;
	out->drift_refits = g_feed.drift_refits;
	out->slips_used = g_feed.slips_used;
	out->slips_dropped = g_feed.slips_dropped;
	if (g_feed.tap) fflush(g_feed.tap);
	pitch_stats(out);
	for (int i = 0; i < PSYX_SPUFEED_PHASES; i++)
	{
		out->phase[i] = g_feed.ph[i];
		snprintf(out->phase_name[i], sizeof out->phase_name[i], "%s", g_feed.phase_name[i]);
	}
	out->device = g_feed.sim ? PSYX_SPUFEED_DEV_SYNTHETIC : (g_feed.open ? PSYX_SPUFEED_DEV_OPENAL : PSYX_SPUFEED_DEV_NONE);
	out->hold = g_feed.hold.load(std::memory_order_relaxed);
	out->playing = g_feed.playing;
	out->cur_phase = g_feed.phase.load(std::memory_order_relaxed);
	out->tag = g_feed.tag.load(std::memory_order_relaxed);
	out->queued = (g_feed.open || g_feed.sim) ? device_queued_data() : 0;
	out->depth_s = g_feed.depth_s;
	out->st_rate = g_feed.st_rate;
	out->nominal = g_feed.nominal;
	out->slips = g_feed.sim_slips.load(std::memory_order_relaxed);
	out->behind = g_feed.sim_behind.load(std::memory_order_relaxed);
	out->events = g_feed.ev_n.load(std::memory_order_relaxed);
	SDL_UnlockMutex(g_feed.mx);
}

extern "C" const char* PsyX_SPUFeed_EventName(int kind)
{
	return kind >= 0 && kind < PSYX_SPUFEED_EV_KINDS ? k_event_names[kind] : "?";
}

extern "C" int PsyX_SPUFeed_GetEvents(PsyX_SPUFeed_Event* out, int max, unsigned long long* total,
                                      unsigned long long* skipped)
{
	const uint64_t n_all = g_feed.ev_n.load(std::memory_order_acquire);
	uint64_t n = n_all < PSYX_SPUFEED_EVENTS ? n_all : PSYX_SPUFEED_EVENTS;
	if (max < 0) max = 0;
	if (n > (uint64_t)max) n = (uint64_t)max;
	int got = 0;
	unsigned long long miss = 0;
	for (uint64_t idx = n_all - n; idx < n_all && out; idx++)
	{
		if (read_event(idx, &out[got])) got++;
		else miss++;
	}
	if (total) *total = n_all;
	if (skipped) *skipped = miss;
	return got;
}
