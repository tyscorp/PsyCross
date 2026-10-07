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
 * plays half a pitch lower. A synthetic device (PsyX_SPUFeed_Simulate)
 * replaces OpenAL for measurement without one. */

#ifdef __cplusplus
extern "C" {
#endif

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
} PsyX_SPUFeed_Stats;

/* Create the streaming source on the current OpenAL context; returns 1 on
 * success. Without it (and without a simulation) pushes are discarded. */
int  PsyX_SPUFeed_Open(void);
void PsyX_SPUFeed_Close(void);

/* Producer side: append `n` stereo frames (interleaved L,R). */
void PsyX_SPUFeed_Push(const short* frames, int n);

/* Reclaim the buffers the device finished, update the depth and rate
 * estimates, and queue resampled frames up to the target. Called after
 * every push and by the host loop. */
void PsyX_SPUFeed_Pump(void);

/* Hold: the producer is not running in real time (paused, fast-forward).
 * Pushes are dropped and the device plays out its queue, then silence,
 * without counting an underrun; data restarts once the target depth has
 * queued again. While no data plays the device is fed silence, so the
 * frames it consumes keep measuring its clock. */
void PsyX_SPUFeed_SetHold(int on);

/* The producer's nominal rate relative to real time (1.0; 0.5 when the
 * host runs its guest at half speed). Seeds the rate estimate, which then
 * tracks the drift between the producer's and the device's clocks. */
void PsyX_SPUFeed_SetNominalRate(double rate);

/* Synthetic device for measurement: no OpenAL; the device consumes one
 * 1024-frame period at a time on a virtual clock that runs `drift` faster
 * than the producer's nominal 44.1 kHz (drift -0.024 = device 2.4% slow),
 * and the producer's pushes arrive with jitter and periodic 45 ms stalls
 * followed by catch-up bursts, from a seeded generator. */
void PsyX_SPUFeed_Simulate(double drift, unsigned int seed);

void PsyX_SPUFeed_GetStats(PsyX_SPUFeed_Stats* out);

#ifdef __cplusplus
}
#endif

#endif /* PSYX_SPUFEED_H */
