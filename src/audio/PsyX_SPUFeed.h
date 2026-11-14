#ifndef PSYX_SPUFEED_H
#define PSYX_SPUFEED_H

/* Device feed: carries a stream of 44.1 kHz stereo frames produced in bursts
 * on the producer's clock (the guest's) to an audio device that consumes on
 * its own clock. Frames queue in a FIFO; a resampler drains it into one
 * OpenAL streaming source at a ratio fixed by the producer's nominal rate
 * (the tick scale) and the device's drift against the host clock, measured
 * from the frames the device has consumed against the frames pushed plus
 * the host's slipped periods, never from a wall clock; a depth trim of at
 * most 0.2% holds the queued depth at a target. Pitch therefore follows the
 * tick scale and never the producer's speed: a producer slower than real
 * time plays at its pitch with gaps (an underrun restarts data at the
 * target). A queued depth more than one catch-up burst over the target is
 * cut out at once with a 256-frame crossfade. A synthetic device
 * (PsyX_SPUFeed_Simulate) replaces OpenAL for measurement without one.
 *
 * Threads: the producer (the SPU render) pushes and sets the hold, the
 * phase and the nominal rate; one consumer thread (the host's) runs
 * PsyX_SPUFeed_Consume or PsyX_SPUFeed_SimRunTo, which alone touch the
 * device, the resampler and the ratio controller. The FIFO is shared under
 * the feed's mutex; the hold, the phase, the nominal rate and the host's
 * slip count cross as atomics the consumer applies at its next wake. */

#ifdef __cplusplus
extern "C" {
#endif

#define PSYX_SPUFEED_PHASES 8

/* Counters of one host phase (PsyX_SPUFeed_SetPhase). */
typedef struct PsyX_SPUFeed_PhaseStats {
	unsigned long long pushed, held, overflow, underruns, primes;
} PsyX_SPUFeed_PhaseStats;

typedef struct PsyX_SPUFeed_Stats {
	unsigned long long pushed;      /* frames the producer pushed (held pushes excluded) */
	unsigned long long held;        /* frames dropped while held */
	unsigned long long overflow;    /* frames dropped on a full FIFO */
	unsigned long long consumed;    /* frames the device consumed */
	unsigned long long pulls;       /* device periods observed (engagement) */
	unsigned long long underruns;   /* data starvations while not held */
	unsigned long long primes;      /* data starts (first, after a hold, after an underrun) */
	int    target;                  /* depth target, frames */
	int    depth_min;               /* least depth seen at a device period while playing */
	int    depth_p01;               /* 1st percentile of that depth */
	int    depth_p50;
	int    depth_p99;
	double ratio;                   /* current input frames per output frame */
	double rate;                    /* nominal rate times drift: the ratio without its trim */
	/* Accounting: pushed = taken + overflow + discarded + fifo (input
	 * frames); consumed = data_out + silence_out (output frames). */
	unsigned long long taken;       /* input frames the resampler consumed */
	unsigned long long discarded;   /* frames dropped at a hold's release and at a cut */
	unsigned int fifo;              /* frames in the FIFO now */
	unsigned long long data_out;    /* output frames of data the device consumed */
	unsigned long long silence_out; /* output frames of silence the device consumed */
	/* Pitch: the ratio at every pump while data plays, in cents. */
	unsigned long long pitch_n;     /* pumps sampled */
	double pitch_med_c;             /* median ratio */
	double pitch_p99_c;             /* 99th percentile of |ratio - median| */
	double pitch_max_c;             /* the sample farthest from the median, signed */
	unsigned long long out_hash;    /* FNV-1a over every data frame queued to the device */
	unsigned long long tap_frames;  /* frames written to the device-output tap */
	PsyX_SPUFeed_PhaseStats phase[PSYX_SPUFEED_PHASES];
	char phase_name[PSYX_SPUFEED_PHASES][16];
	/* Producer speed and drift (the feed's notes at FEED_SLIP_FRAMES). */
	double drift;                   /* producer-time frames per device frame */
	double speed;                   /* producer frames pushed per real-time frame */
	unsigned long long drift_fits;  /* drift fits over a full window */
	unsigned long long drift_refits;/* drift window restarts */
	double slips_used;              /* behind periods counted as producer time */
	double slips_dropped;           /* behind periods discarded (held, or at a release) */
	/* Time stretch. */
	unsigned long long st_hops;     /* stretched hops emitted */
	unsigned long long st_engages;  /* engagements */
	int st_on;                      /* engaged now */
	double st_corr_p01;             /* 1st percentile of the best normalized correlation per hop with signal (-1 without hops) */
	double st_corr_p50;             /* its median */
	unsigned long long lags;        /* lag episodes opened (PSYX_SPUFEED_EV_LAG) */
	/* Content rate: producer frames played per output frame over the
	 * nominal rate (the resampling ratio times the stretch rate while
	 * engaged), its extremes over the consumer's wakes while data plays;
	 * 0 before data plays. */
	double tempo_lo;
	double tempo_hi;
	/* State at the call. */
	int device;                     /* PSYX_SPUFEED_DEV_* */
	int hold;                       /* the producer is held */
	int playing;                    /* data (not silence) is queued */
	int cur_phase;                  /* the host's phase index */
	int tag;                        /* the host's tag (its VBL count) */
	int queued;                     /* frames of data queued at the device */
	double depth_s;                 /* smoothed queued depth, output frames */
	double st_rate;                 /* stretch rate, input frames per output frame */
	double nominal;                 /* the producer's nominal rate */
	unsigned long long slips;       /* the host's sim slip periods */
	double behind;                  /* sim periods the producer is behind real time */
	unsigned long long events;      /* events recorded so far (PsyX_SPUFeed_GetEvents) */
} PsyX_SPUFeed_Stats;

/* PsyX_SPUFeed_Stats.device */
#define PSYX_SPUFEED_DEV_NONE      0   /* no device: pushes are discarded */
#define PSYX_SPUFEED_DEV_OPENAL    1
#define PSYX_SPUFEED_DEV_SYNTHETIC 2

/* Event ring: every timeline event (the kinds below) is recorded into a
 * ring of the last PSYX_SPUFEED_EVENTS events whether or not the timeline
 * log is open. The writer is whichever thread raises the event, always
 * under the feed's mutex (the consumer: periodic samples, primes,
 * underruns, drains, drops, holds, releases, stretch edges, slips; the
 * producer: overflows and phase changes). A reader takes no lock: each
 * slot carries a sequence word, and a slot rewritten during the copy is
 * skipped. Recording allocates nothing and prints nothing. */
#define PSYX_SPUFEED_EVENTS 2048

enum
{
	PSYX_SPUFEED_EV_TICK = 0,      /* periodic sample, every 250 ms of device time */
	PSYX_SPUFEED_EV_PHASE,         /* the host's phase changed */
	PSYX_SPUFEED_EV_HOLD,          /* the consumer applied a hold */
	PSYX_SPUFEED_EV_RELEASE,       /* the consumer applied a release */
	PSYX_SPUFEED_EV_PRIME,         /* data started at the target depth */
	PSYX_SPUFEED_EV_UNDERRUN,      /* data starved while not held */
	PSYX_SPUFEED_EV_DRAIN,         /* data ran out while held */
	PSYX_SPUFEED_EV_OVERFLOW,      /* the FIFO filled; pushes drop its oldest frames */
	PSYX_SPUFEED_EV_OVERFLOW_END,  /* the FIFO is below full again */
	PSYX_SPUFEED_EV_LAG_DROP,      /* the latency bound dropped a surplus */
	PSYX_SPUFEED_EV_STEP_DROP,     /* a nominal-rate step dropped a surplus */
	PSYX_SPUFEED_EV_STRETCH,       /* the time stretch engaged */
	PSYX_SPUFEED_EV_STRETCH_END,   /* the time stretch released */
	PSYX_SPUFEED_EV_SLIP,          /* the host's slip count rose */
	PSYX_SPUFEED_EV_LAG,           /* a lag episode opened: the host slipped or its deadline lagged over 3 periods */
	PSYX_SPUFEED_EV_KINDS
};

/* PsyX_SPUFeed_Event.flags */
#define PSYX_SPUFEED_EVF_HOLD    1
#define PSYX_SPUFEED_EVF_PLAYING 2
#define PSYX_SPUFEED_EVF_STRETCH 4

/* PsyX_SPUFeed_Event.value of PSYX_SPUFEED_EV_STRETCH: what engaged it. */
#define PSYX_SPUFEED_ST_BY_SPEED      1   /* the measured producer speed */
#define PSYX_SPUFEED_ST_BY_SECOND_LAG 2   /* a lag episode opened within the pair window of the last one */
#define PSYX_SPUFEED_ST_BY_HELD_LAG   3   /* a lag episode outlasted the catch-up hold */
#define PSYX_SPUFEED_ST_BY_LAG        4   /* any lag (OPENPETE_AUDIO_FEED_STRETCH_RULE=single) */
#define PSYX_SPUFEED_ST_BY_SLIP       5   /* a slip: discarded periods the catch-up never pushes */

typedef struct PsyX_SPUFeed_Event {
	unsigned long long seq;        /* event number, from 1 */
	unsigned long long wall_ns;    /* SDL_GetTicksNS() at the event */
	unsigned long long consumed;   /* frames the device had consumed (the device clock) */
	unsigned long long pushed;     /* frames the producer had pushed */
	unsigned long long slips;      /* the host's sim slip periods */
	int kind;                      /* PSYX_SPUFEED_EV_* */
	int phase;                     /* the host's phase index */
	int tag;                       /* the host's tag (its VBL count) */
	int flags;                     /* PSYX_SPUFEED_EVF_* */
	unsigned int fifo;             /* FIFO frames */
	unsigned int underruns;        /* underruns so far */
	double ratio;                  /* input frames per output frame */
	double speed;                  /* measured producer speed */
	double drift;                  /* producer-time frames per device frame */
	double depth_s;                /* smoothed queued depth, output frames */
	double st_rate;                /* stretch rate */
	double behind;                 /* sim periods the producer is behind real time */
	double value;                  /* per kind: output frames dropped (LAG_DROP, STEP_DROP), slip periods added
	                                  (SLIP), the depth target (PRIME), frames dropped on overflow so far
	                                  (OVERFLOW, OVERFLOW_END), frames discarded so far (HOLD, RELEASE), the
	                                  largest deadline lag since the last wake in periods (LAG), the trigger
	                                  (STRETCH, PSYX_SPUFEED_ST_BY_*), else 0 */
} PsyX_SPUFeed_Event;

/* The timeline name of an event kind ("tick", "phase", "UNDERRUN", ...),
 * as the log writes it; "?" outside the range. */
const char* PsyX_SPUFeed_EventName(int kind);

/* Copy the newest events, at most `max`, oldest first into `out`; returns
 * the count copied. `total` (may be NULL) receives the events recorded so
 * far and `skipped` (may be NULL) the slots of the copied range that a
 * writer rewrote during the copy. Takes no lock; any thread. */
int PsyX_SPUFeed_GetEvents(PsyX_SPUFeed_Event* out, int max, unsigned long long* total,
                           unsigned long long* skipped);

/* Create the feed's mutex and FIFO. A host that opens the device on another
 * thread calls this first, on the thread that also drives the feed, so the
 * two threads never create them concurrently. */
void PsyX_SPUFeed_Prepare(void);

/* Create the streaming source on the current OpenAL context; returns 1 on
 * success. Without it (and without a simulation) pushes are discarded. May
 * run on any thread: the source is published under the feed's mutex. */
int  PsyX_SPUFeed_Open(void);
void PsyX_SPUFeed_Close(void);

/* Producer side: append `n` stereo frames (interleaved L,R). */
void PsyX_SPUFeed_Push(const short* frames, int n);

/* Consumer side, OpenAL device: reclaim the buffers the device finished,
 * apply the producer's pending hold edge and nominal-rate change, update the
 * depth, producer-speed and drift estimates, and queue resampled frames up
 * to the target.
 * Called by the consumer thread every PsyX_SPUFeed_WakePeriodNs(); a no-op
 * on the synthetic device. */
void PsyX_SPUFeed_Consume(void);

/* The consumer's wake period, ns. */
long long PsyX_SPUFeed_WakePeriodNs(void);

/* Consumer side, synthetic device: run the device and the consumer's wakes
 * (one every wake period, each the work of PsyX_SPUFeed_Consume) up to the
 * clock instant `now_ns`. The first call starts the device's clock. */
void PsyX_SPUFeed_SimRunTo(long long now_ns);

/* 1 when the synthetic device replaces OpenAL. */
int  PsyX_SPUFeed_Simulated(void);

/* The synthetic producer's delay before its next push at clock instant
 * `now_ns`, s: a stall of 45 ms, at most 3 VBL periods at the nominal rate
 * (under the host's 4-period slip threshold), every 1.5-2.5 s (from 1 s
 * after the first call), else 0-1 ms of jitter, from the seeded generator. A push delayed past the next
 * one's schedule holds the ones behind it, which then arrive at once. 0
 * without the synthetic device. */
double PsyX_SPUFeed_SimProducerDelay(long long now_ns);

/* Hold: the producer is not running in real time (boot, paused,
 * fast-forward). The feed starts held. Pushes are dropped and the device plays out its queue, then silence,
 * without counting an underrun; data restarts once the target depth has
 * queued again. While no data plays the device is fed silence, so the
 * frames it consumes keep measuring its clock. */
void PsyX_SPUFeed_SetHold(int on);

/* The producer's nominal rate relative to real time (1.0; 0.5 when the
 * host runs its guest at half speed): a request the consumer applies at its
 * next wake, so it may be made before the consumer starts. A change steps
 * the resampling ratio by new/old at once, so the queued depth holds its
 * target through the change and the pitch steps with the tick scale; the
 * drift window restarts, the prior drift held until it fills. Below 1.0 the depth target grows by twice the excess of one
 * VBL's push (737/rate output frames) over 737 frames; a depth the change
 * leaves more than the deadband over the new target is dropped. */
void PsyX_SPUFeed_SetNominalRate(double rate);

/* The host's phase (an index below PSYX_SPUFEED_PHASES, named on first
 * use) and a tag (its VBL count): pushes, holds, overflows, underruns and
 * primes are counted per phase, and the timeline log names both. */
void PsyX_SPUFeed_SetPhase(int phase, const char* name, int tag);

/* Timeline log: one line per event of the event ring (PSYX_SPUFEED_EV_*:
 * holds, releases, primes, underruns, drains, overflow starts and ends,
 * drops, stretch edges, slips, lag episodes, phase changes, and a sample
 * every 250 ms of device time, or every OPENPETE_AUDIO_FEED_LOG_EVERY
 * device frames when that is set at the call), with the counters, the
 * queued depth and the event's value. NULL or "" closes it. */
void PsyX_SPUFeed_SetLog(const char* path);

/* Device-output tap: every frame the device plays, in order, as raw s16
 * stereo 44.1 kHz (data and silence as queued to OpenAL; on the synthetic
 * device the data as queued and the silence of each short period). NULL or
 * "" closes it. */
void PsyX_SPUFeed_SetTap(const char* path);

/* Test tone: every frame pushed from now on is replaced by a sine of `hz`
 * (both channels, amplitude 12000) whose phase advances one frame per
 * pushed frame, so the tone is in the producer's time and its pitch at the
 * device output reads the ratio (tools/audio_tone_pitch.py over the tap).
 * 0 turns it off. */
void PsyX_SPUFeed_SetTone(double hz);

/* The host's total of sim slip periods (deadline periods of wall time the
 * host discarded); logged on the timeline. */
void PsyX_SPUFeed_NoteSimSlips(unsigned long long periods);

/* The sim periods of real time the producer is behind: the host's slipped
 * periods plus its sim deadline's current lag behind now, published once
 * per sim step as one value. The largest lag (the value less the slipped
 * periods published before it) since the consumer's last wake is kept, so
 * a lag the host's catch-up steps clear between two wakes still reaches the
 * stretch's engagement. Each is 737.14 producer frames not pushed; the
 * consumer adds them to the producer's time to measure the producer's speed
 * and the device's drift against the host clock (logged on the timeline
 * and in the stats). */
void PsyX_SPUFeed_NoteSimLag(double periods);

/* Synthetic device for measurement: no OpenAL; the device consumes one
 * 1024-frame period at a time on the clock PsyX_SPUFeed_SimRunTo advances,
 * at 44.1 kHz times (1 + `drift`) of that clock (drift -0.024 = device 2.4%
 * slow). `seed` seeds the producer model (PsyX_SPUFeed_SimProducerDelay).
 * The device consumes nothing for `start_stall` seconds after the first
 * release from hold. */
void PsyX_SPUFeed_Simulate(double drift, unsigned int seed, double start_stall);

void PsyX_SPUFeed_GetStats(PsyX_SPUFeed_Stats* out);

#ifdef __cplusplus
}
#endif

#endif /* PSYX_SPUFEED_H */
