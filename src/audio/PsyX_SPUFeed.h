#ifndef PSYX_SPUFEED_H
#define PSYX_SPUFEED_H

/* Device feed: carries a stream of 44.1 kHz stereo frames produced in bursts
 * on the producer's clock (the guest's) to an audio device that consumes on
 * its own clock. Frames queue in a FIFO; a resampler drains it into one
 * OpenAL streaming source at a ratio that tracks the producer's rate against
 * the device's and holds the queued depth at a target. The rate and the
 * depth are measured from the frames the device has consumed (buffers
 * processed plus the playing buffer's offset), never from a wall clock.
 * Pitch therefore follows the producer: a producer running at half speed
 * plays half a pitch lower. A queued depth more than one catch-up burst
 * over the target (a rate estimate lagging a producer that sped up) is
 * cut out at once with a 256-frame crossfade, and the rate estimate
 * restarts. A synthetic device (PsyX_SPUFeed_Simulate)
 * replaces OpenAL for measurement without one. */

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
	double rate;                    /* producer/device rate estimate */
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
	PsyX_SPUFeed_PhaseStats phase[PSYX_SPUFEED_PHASES];
	char phase_name[PSYX_SPUFEED_PHASES][16];
} PsyX_SPUFeed_Stats;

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

/* Reclaim the buffers the device finished, update the depth and rate
 * estimates, and queue resampled frames up to the target. Called after
 * every push and by the host loop. */
void PsyX_SPUFeed_Pump(void);

/* Hold: the producer is not running in real time (boot, paused,
 * fast-forward). The feed starts held. Pushes are dropped and the device plays out its queue, then silence,
 * without counting an underrun; data restarts once the target depth has
 * queued again. While no data plays the device is fed silence, so the
 * frames it consumes keep measuring its clock. */
void PsyX_SPUFeed_SetHold(int on);

/* The producer's nominal rate relative to real time (1.0; 0.5 when the
 * host runs its guest at half speed). A change steps the rate estimate and
 * the resampling ratio by new/old at once, so the queued depth holds its
 * target through the change and the pitch steps with the producer; the
 * estimate then tracks the drift between the producer's and the device's
 * clocks. Below 1.0 the depth target grows by twice the excess of one
 * VBL's push (737/rate output frames) over 737 frames; a depth the change
 * leaves more than the deadband over the new target is dropped. */
void PsyX_SPUFeed_SetNominalRate(double rate);

/* The host's phase (an index below PSYX_SPUFEED_PHASES, named on first
 * use) and a tag (its VBL count): pushes, holds, overflows, underruns and
 * primes are counted per phase, and the timeline log names both. */
void PsyX_SPUFeed_SetPhase(int phase, const char* name, int tag);

/* Timeline log: one line per hold, release, prime, underrun, overflow
 * start and end, and every 250 ms of device time, with the counters.
 * NULL or "" closes it. */
void PsyX_SPUFeed_SetLog(const char* path);

/* Synthetic device for measurement: no OpenAL; the device consumes one
 * 1024-frame period at a time on a virtual clock that runs `drift` faster
 * than the producer's 44.1 kHz times its nominal rate (drift -0.024 =
 * device 2.4% slow),
 * and the producer's pushes arrive with jitter and periodic 45 ms stalls
 * followed by catch-up bursts, from a seeded generator. The device consumes
 * nothing for `start_stall` seconds after the first release from hold. */
void PsyX_SPUFeed_Simulate(double drift, unsigned int seed, double start_stall);

void PsyX_SPUFeed_GetStats(PsyX_SPUFeed_Stats* out);

#ifdef __cplusplus
}
#endif

#endif /* PSYX_SPUFEED_H */
