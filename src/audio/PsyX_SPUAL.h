#ifndef PSYX_SPUAL_H
#define PSYX_SPUAL_H

#include "psx/types.h"
#include "psx/libspu.h"
#include "PsyX/PsyX_config.h"
#include "PsyX/common/pgxp_defs.h"
#include "PsyX_SPUFeed.h"

#if defined(_LANGUAGE_C_PLUS_PLUS)||defined(__cplusplus)||defined(c_plusplus)
extern "C" {
#endif

extern int PsyX_SPUAL_InitSound();
extern void PsyX_SPUAL_ShutdownSound();
/* Start opening the output device on a host thread; returns at once. */
extern void PsyX_SPUAL_OpenDeviceAsync(void);

// Private
extern int PsyX_SPUAL_Alloc(int size);
extern int PsyX_SPUAL_InitAlloc(int num, char* top);
extern void PsyX_SPUAL_Free(u_int addr);
extern u_int PsyX_SPUAL_Write(u_char* addr, u_int size);
extern u_int PsyX_SPUAL_Read(u_char* addr, u_int size);
extern u_int PsyX_SPUAL_SetTransferStartAddr(u_int addr);

extern void PsyX_SPUAL_GetVoiceVolume(int vNum, short* volL, short* volR);
extern void PsyX_SPUAL_GetVoicePitch(int vNum, u_short* pitch);
extern void PsyX_SPUAL_SetVoiceAttr(SpuVoiceAttr* psxAttrib);
extern void PsyX_SPUAL_SetKey(int on_off, u_int voice_bit);

extern int PsyX_SPUAL_GetKeyStatus(u_int voice_bit);
extern void PsyX_SPUAL_GetAllKeysStatus(char* status);

/* Run the software SPU for `samples` output samples (44.1 kHz): every
 * voice's head, envelope and sound, the CD audio input, reverb and the main
 * volume, from SPU RAM. The host calls it with the samples its guest time
 * has advanced by, so the state the guest reads back (key status, ENVX)
 * and the mix advance on one clock. The frames go to the device feed and
 * the capture ring, or to the speculation buffer (PsyX_SPUAL_Speculate).
 * The voice envelopes and the volume sweeps are PsyX_SPUEnvelope.h's. */
extern void PsyX_SPUAL_TickEnvelope(int samples);

/** @brief Set the phase of the two-sample grid key-ons are serviced on.
 *
 * The grid alternates from the sample stated here; without a call it runs
 * from PsyX_SPUAL_InitSound, whose first sample services none. Nothing else
 * changes: a waiting key-on is taken by the next service sample, never by the
 * sample its write falls in, and a voice past its service keeps its timing.
 * The phase is part of the saved state, so a restore replaces it.
 * @param next_services Nonzero when the next sample to be rendered services
 *        key-ons, 0 when the one after it does. */
extern void PsyX_SPUAL_SetKeyOnGrid(int next_services);

/* Speculation: on=1 sends rendered frames to a side buffer (the host has
 * saved the SPU state and will restore it or keep it); on=0 ends it. With
 * `commit` set the speculated samples became the timeline and the side
 * buffer goes to the sinks; otherwise it is dropped and the host-side inputs
 * the speculation advanced (the CD input's read position, the ring-out
 * tails) rewind to its start. A CD input clear during the speculation
 * keeps the read side where it is. */
extern void PsyX_SPUAL_Speculate(int on, int commit);
extern int  PsyX_SPUAL_Speculating(void);

/* Capture ring: on=1 tees every rendered frame (stereo s16 @ 44100) into a
 * ring the host drains with CaptureDrain (a recorder, a dump). */
extern void PsyX_SPUAL_SetCapture(int on);
extern int PsyX_SPUAL_CaptureDrain(short* out, int max_frames);
extern int PsyX_SPUAL_CaptureActive(void);

/* SPU-wide registers (libspu SpuSetCommonAttr): main volume and its mode,
 * CD input volume, CD input and CD reverb enables. */
extern void PsyX_SPUAL_SetCommonAttr(const SpuCommonAttr* attr);
/* Host inputs: host sound added to the SPU's output after its main volume,
 * advanced per output sample in guest time so the device, a recorder and a
 * dump share one mix. Clips: BufferCreate copies PCM (mono or stereo at any
 * rate) and returns an id (0 on failure); HostPlay starts it once at a
 * linear gain on one of eight clip voices (the oldest is taken when all
 * play); `persist` keeps a play made outside the guest timeline (a present
 * hook) through a discarded speculation, which otherwise drops it. Stream: one stream of frames at its own rate (Start sets the
 * format and empties it), pushed as space allows, at a linear gain. */
extern int  PsyX_SPUAL_HostBufferCreate(const short* pcm, int frames, int channels, unsigned int rate);
extern int  PsyX_SPUAL_HostPlay(int buffer, float gain, int persist);
extern void PsyX_SPUAL_HostStopAll(void);
extern void PsyX_SPUAL_HostStreamStart(int channels, unsigned int rate);
extern void PsyX_SPUAL_HostStreamStop(void);
extern int  PsyX_SPUAL_HostStreamSpace(void);
extern int  PsyX_SPUAL_HostStreamPush(const short* pcm, int frames);
extern void PsyX_SPUAL_HostStreamSetGain(float gain);
extern void PsyX_SPUAL_HostStats(unsigned long long* plays, unsigned long long* clip_frames,
                                 unsigned long long* stream_frames);
/* Main volume as a linear gain (current levels, full scale 8000h). */
extern float PsyX_SPUAL_GetMasterVolume(void);
extern float PsyX_SPUAL_GetCDVolume(void);
/* Reverb unit registers: the 32 at 1F801DC0h..1F801DFEh in order, EVOLL,
 * EVOLR, and ESA in 8-byte units. */
extern void PsyX_SPUAL_SetReverbRegisters(const unsigned short* regs32, short evol_l,
                                          short evol_r, unsigned int esa);
/* Noise clock (ATTR step 0..3, shift 0..15), NON and PMON voice masks. */
extern void PsyX_SPUAL_SetNoisePitchMod(int noise_step, int noise_shift,
                                        unsigned int non_mask, unsigned int pmon_mask);
/* 22.05 kHz reverb cycles run (0 while the unit is off). */
extern unsigned long long PsyX_SPUAL_ReverbTicks(void);
/* Engagement counters: reverb cycles run, voice samples fed to the reverb
 * input, voice samples rendered from noise, voice samples with a
 * pitch-modulated step, samples in which a volume sweep ran. */
extern void PsyX_SPUAL_FeatureStats(unsigned long long* reverb_cycles, unsigned long long* reverb_in,
                                    unsigned long long* noise, unsigned long long* pmon,
                                    unsigned long long* sweep);

/* CD audio input: 44.1 kHz frames the CD decoder hands the SPU (mono or
 * stereo), consumed one per output sample and mixed while the input is
 * enabled, scaled by AVOL and by the host gain. Space, pending and push in
 * frames; pending is the frames pushed and not yet consumed. */
extern int  PsyX_SPUAL_CDInputSpace(void);
extern int  PsyX_SPUAL_CDInputPending(void);
extern int  PsyX_SPUAL_CDInputPush(const short* pcm, int frames, int channels);
extern void PsyX_SPUAL_CDInputClear(void);
extern void PsyX_SPUAL_CDInputSetGain(float gain);
extern void PsyX_SPUAL_CDInputStats(unsigned long long* consumed, unsigned long long* starved);

/* One voice's playback position for an instrument: the head (decoder
 * samples from the start block's first to it, the block it is in and the
 * samples into it) and the decode window [decode_lo, decode_hi). */
typedef struct PsyX_SPUAL_VoiceHead {
	unsigned int addr;          /* start address (SPU RAM bytes) */
	unsigned int loop_addr;     /* repeat address the game wrote */
	unsigned int pitch;         /* 4096 = 44.1 kHz */
	unsigned int decode_lo;     /* decode window, SPU RAM bytes */
	unsigned int decode_hi;
	long long    dec;           /* decoder samples from the start block's first to the head */
	int          head;          /* 1 head found, 0 sample ended, -1 walk failed */
	unsigned int head_block;    /* block address of the head (head == 1) */
	unsigned int head_in_block; /* decoder samples into that block */
	int          key_on_pending;
	int          al_state;      /* 0: no per-voice device source exists */
	int          al_offset;     /* -1 */
} PsyX_SPUAL_VoiceHead;
/* Fill `out` for `voice`; returns 1 while its envelope runs, else 0 (out
 * untouched). Takes the SPU mutex. */
extern int PsyX_SPUAL_GetVoiceHead(int voice, PsyX_SPUAL_VoiceHead* out);

extern void PsyX_SPUAL_CaptureStats(unsigned long long* produced,
                                    unsigned long long* dropped);
// Zero the counters; call when discarding the pre-roll backlog at capture start.
extern void PsyX_SPUAL_CaptureResetStats(void);

/* SPU state-export (save states): the whole software SPU (voices, envelopes,
 * heads, decoder history, sweeps, reverb, noise, transfer/alloc cursors)
 * and the SPU sample RAM. Fixed sizes (query first); mismatched sizes
 * return non-zero. */
extern unsigned int PsyX_SPUAL_StateSize(void);
extern int PsyX_SPUAL_SnapshotState(void* dst, unsigned int size);
extern int PsyX_SPUAL_RestoreState(const void* src, unsigned int size);
/* quiet_al=1: a same-timeline restore (runahead, rewind stress); the
 * ring-out tails keep playing. quiet_al=0 stops them. */
extern int PsyX_SPUAL_RestoreStateEx(const void* src, unsigned int size,
                                     int quiet_al);
extern unsigned int PsyX_SPUAL_MemSize(void);
/* Whether an exported state holds only values the SPU can hold, for a state
 * that comes from a file: NULL when it does, else the name of the first field
 * that does not. RestoreState applies what it is given; an address or a head
 * outside its range would index host memory. */
extern const char* PsyX_SPUAL_CheckState(const void* src, unsigned int size);

/* Host-side sample tools over caller-owned SPU-ADPCM bytes: the voice
 * path's own END-flag walk and decoder. Length = bytes up to and
 * including the first END-flagged 16-byte block (max_bytes rounded down
 * to a block when none is found). Decode writes 28 samples per block
 * up to the END block into `out` (size it as (bytes/16)*28) and reports
 * the loop window in samples (loop_len 0 = one-shot). */
/* Read-only view of SPU sample RAM (512 KB): what a voice keyed at
 * `addr` decodes. Host consumers hash/identify samples through it. */
extern const u_char* PsyX_SPUAL_MemPtr(unsigned int* size_out);

/* Sample override (see PsyX_SPUAL_SetSampleOverride). The callback is
 * invoked under the SPU mutex on the thread that keys the voice, with
 * the stock sample sized: `stock_samples` at 44.1 kHz, and whether the
 * stock def loops. It must not block. Return 1 and fill `out` to
 * substitute; `pcm` must stay valid until `done` (if set) is called,
 * which happens right after the PCM is copied. */
typedef struct PsyX_SPUAL_SampleOverride {
	const short* pcm;
	int          count;       /* samples */
	unsigned int rate;        /* Hz the PCM is played at (AL buffer rate) */
	int          loop_start;  /* samples; loop_len 0 = no window of its own */
	int          loop_len;
	int          flat;        /* in: pin playback to `rate` — ignore the game's
	                           * pitch writes for this key-on (audible only) */
	int          rings_out;   /* out: the file outlasts the stock sample; when
	                           * the stock sample ends, the tail keeps
	                           * playing on a tail slot */
	void       (*done)(struct PsyX_SPUAL_SampleOverride*);
	void*        user;
} PsyX_SPUAL_SampleOverride;
/* Silence every ring-out tail now (level load, mute). */
extern void PsyX_SPUAL_StopOrphans(void);
typedef int (*PsyX_SPUAL_SampleOverrideFn)(int voice, unsigned int addr,
                                           int stock_samples, int stock_loops,
                                           PsyX_SPUAL_SampleOverride* out);
extern void PsyX_SPUAL_SetSampleOverride(PsyX_SPUAL_SampleOverrideFn fn);

extern int PsyX_SPUAL_SampleByteLength(const u_char* adpcm, int max_bytes);
extern int PsyX_SPUAL_DecodeSample(const u_char* adpcm, int bytes, short* out,
                                   int* loop_start, int* loop_len);
extern int PsyX_SPUAL_SnapshotMem(void* dst, unsigned int size);
extern int PsyX_SPUAL_RestoreMem(const void* src, unsigned int size);

extern int PsyX_SPUAL_SetMute(int on_off);
extern int PsyX_SPUAL_SetReverb(int on_off);
extern int PsyX_SPUAL_GetReverbState();
extern u_int PsyX_SPUAL_SetReverbVoice(int on_off, u_int voice_bit);
extern u_int PsyX_SPUAL_GetReverbVoice();

#if defined(_LANGUAGE_C_PLUS_PLUS)||defined(__cplusplus)||defined(c_plusplus)
}
#endif

#endif // PSYX_SPUAL_H