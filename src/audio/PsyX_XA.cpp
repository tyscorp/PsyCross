/* XA-ADPCM streaming into the SPU's CD audio input.
 *
 * Spyro's music is XA-ADPCM (file=1, chan=track%8, real-time mode). The
 * PS1 CD decoder decodes matching Mode 2 Form 2 audio sectors and hands
 * the PCM, interpolated to 44.1 kHz, to the SPU's CD input; PsyCross has no
 * equivalent path (its "XA" branch in CdSync advances a sector counter and
 * discards bytes). This file provides the decode and the hand-over.
 *
 * Pump model: the caller owns the drive head and calls PsyX_XA_PumpTo()
 * with the LBA the head has read up to and the head's position at the
 * render's current output sample. Every sector before that LBA is read from
 * g_imageFile; a matching audio sector is decoded and its 44.1 kHz frames
 * pushed to the SPU's CD input (PsyX_SPUAL_CDInputPush), placed so that its
 * first frame plays when the head finishes reading the sector: silence
 * fills a gap ahead of it, and frames the render has already passed are
 * dropped. The decoder therefore advances with the head whether or not the
 * render consumes. A push made while the SPU speculates stays in the input;
 * a discarded speculation rewinds only the input's read side, and the head
 * position the caller passes rewinds with it.
 */

#include "PsyX_XA.h"
#include "../PsyX_main.h"

#include "PsyX_SPUAL.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include <algorithm>
#include <vector>

/* PsyCross internals. LIBCD.C is built as C++ (psyq surface), so
 * vfread/vfseek/vftell have C++ linkage — declare them in the global
 * namespace, not extern "C", so the mangled names match. */
typedef struct _VFILE {
    FILE*           fp;
    unsigned char*  basePtr;
    size_t          pos;
    size_t          size;
} VFILE;
extern VFILE g_imageFile;
size_t vfread(void* buf, size_t es, size_t ec, VFILE* s);
int    vfseek(VFILE* s, int off, int origin);
int    vftell(VFILE* s);
int    PsyX_IsCDImageInit();
extern "C" int g_cdSectorSize;
extern "C" int PsyX_CDFS_SetReadSource(int source);
static const int kReadSourceXA = 1;   /* PSYX_CDFS_READ_XA in psx/libcd.h */

namespace {

constexpr int kSectorSize    = 2352;
/* A head further than this many sectors past the decoder (a stream started
 * late, or the head moved under a rewind) restarts the decode
 * kWarmSectors before the head, the ADPCM history and the interpolator
 * rebuilt from those sectors, whose frames play before the render position
 * and are dropped. */
constexpr int kCatchUpSectors = 48;
constexpr int kWarmSectors    = 24;
/* Placement tolerance: a sector whose first frame lands within this many
 * frames of the input's end is appended as it is. */
constexpr int kAlignFrames    = 64;
/* Frames pushed beyond the input's end by more than this (the render
 * position moved back under a rewind) restart the decode at the head. */
constexpr int kRewindFrames   = 2 * 2352;
/* 44.1 kHz frames one sector yields at most: 18 groups x 8 blocks x 28
 * samples, mono at 18900 Hz doubled to 37800 Hz, times 7/6, plus slack. */
constexpr int kSectorFramesMax = 4032 * 2 * 7 / 6 + 16;

/* XA-ADPCM filter coefficients, scaled by 64. */
const int kFilterK0[5] = { 0,   60,  115,  98, 122 };
const int kFilterK1[5] = { 0,    0,  -52, -55, -60 };

/* Where the decode stands: what the next sector is, where its frames go,
 * and the filters' history. */
struct XAPlace {
    int      playhead    = 0;     /* absolute LBA of the next sector read */
    /* The head position (in frames) at which the frames pushed so far end;
     * valid once a push was made. */
    long long out_end_f  = 0;
    bool     out_valid   = false;

    /* ADPCM history per stereo channel (left=0, right=1). */
    int32_t  hist1[2] = { 0, 0 };
    int32_t  hist2[2] = { 0, 0 };

    /* 37800 -> 44100 zigzag resampler. The ring holds the last 32 input
     * samples per channel and persists across sectors, the stream being
     * continuous; sixstep counts down the six inputs that produce seven
     * outputs. */
    int16_t  zz_ring[2][32] = {};
    int      zz_pos     = 0;
    int      zz_sixstep = 6;
};

struct XAState : XAPlace {
    bool     initialized = false;
    bool     active      = false;

    int      start_lba   = 0;     /* the stream's first LBA */
    int      filter_file = -1;
    int      filter_chan = -1;

    /* Most recent codinginfo sample rate / channel count, used for
     * the current sector's queued buffer. */
    int      sample_rate = 37800;
    int      channels    = 2;
    bool     bits_8      = false;

    float    gain         = 1.0f;
    float    forced_gain  = -1.0f;   /* >=0 → overrides `gain` */

    /* Engagement counters: sectors decoded, silence frames inserted ahead
     * of a sector, frames dropped as already passed, frames the input
     * refused, decode restarts. */
    unsigned long long n_sectors = 0, n_silence = 0, n_late = 0, n_refused = 0, n_reseek = 0;
    /* Pumps whose head lay past the image's last sector, and the highest
     * LBA read. */
    unsigned long long n_image_end = 0;
    int      max_read_lba = -1;
} g_xa;

/* The frames last pushed, as many as the CD input holds: whatever waits in
 * it can be pushed again. `total` counts every frame pushed. */
struct XASent {
    std::vector<int16_t> ring;
    unsigned long long   total = 0;
} g_sent;

/* A host speculation over the running stream (PsyX_XA_Speculate). */
struct XASpeculation {
    bool     open      = false;
    bool     misplaced = false;   /* a push went to an input that had run dry in it */
    int      waiting   = 0;       /* frames in the CD input when it began */
    XAPlace  was;                 /* the decode's place then, */
    unsigned long long sent = 0;  /* and the frames pushed until then */
    unsigned long long n_taken_back = 0;
} g_spec;

inline int16_t clamp16(int32_t v) {
    if (v >  32767) return  32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

/* --- PSX CD-audio 37800 Hz -> 44100 Hz resampling -------------------------
 *
 * The CD decoder does not hand XA to the mixer at its native rate: it applies
 * a 25-point zigzag interpolation that emits seven 44100 Hz samples for every
 * six 37800 Hz samples. Tables and procedure are from psx-spx, "25-point
 * Zigzag Interpolation" (CDROM XA-ADPCM section).
 *
 * Doing this here rather than handing 37800 Hz buffers to the audio backend
 * and letting it resample matters twice over. The filter's passband gain is
 * about 0.905, so omitting it leaves music roughly 0.9 dB above hardware; and
 * its response shapes the top of the band in a way a general-purpose
 * resampler does not reproduce, which otherwise both loses content below the
 * source's 18.9 kHz Nyquist and mirrors energy back above it.
 *
 * The seven tables are the seven output phases; index i runs 1..29 over the
 * ring reading backwards from the write position.
 */
static const int16_t kZigZag[7][29] = {
    /* Table1 */
    {  0x0000,  0x0000,  0x0000,  0x0000,  0x0000, -0x0002,  0x000A, -0x0022,
       0x0041, -0x0054,  0x0034,  0x0009, -0x010A,  0x0400, -0x0A78,  0x234C,
       0x6794, -0x1780,  0x0BCD, -0x0623,  0x0350, -0x016D,  0x006B,  0x000A,
      -0x0010,  0x0011, -0x0008,  0x0003, -0x0001 },
    /* Table2 */
    {  0x0000,  0x0000,  0x0000, -0x0002,  0x0000,  0x0003, -0x0013,  0x003C,
      -0x004B,  0x00A2, -0x00E3,  0x0132, -0x0043, -0x0267,  0x0C9D,  0x74BB,
      -0x11B4,  0x09B8, -0x05BF,  0x0372, -0x01A8,  0x00A6, -0x001B,  0x0005,
       0x0006, -0x0008,  0x0003, -0x0001,  0x0000 },
    /* Table3 */
    {  0x0000,  0x0000, -0x0001,  0x0003, -0x0002, -0x0005,  0x001F, -0x004A,
       0x00B3, -0x0192,  0x02B1, -0x039E,  0x04F8, -0x05A6,  0x7939, -0x05A6,
       0x04F8, -0x039E,  0x02B1, -0x0192,  0x00B3, -0x004A,  0x001F, -0x0005,
      -0x0002,  0x0003, -0x0001,  0x0000,  0x0000 },
    /* Table4 */
    {  0x0000, -0x0001,  0x0003, -0x0008,  0x0006,  0x0005, -0x001B,  0x00A6,
      -0x01A8,  0x0372, -0x05BF,  0x09B8, -0x11B4,  0x74BB,  0x0C9D, -0x0267,
      -0x0043,  0x0132, -0x00E3,  0x00A2, -0x004B,  0x003C, -0x0013,  0x0003,
       0x0000, -0x0002,  0x0000,  0x0000,  0x0000 },
    /* Table5 */
    { -0x0001,  0x0003, -0x0008,  0x0011, -0x0010,  0x000A,  0x006B, -0x016D,
       0x0350, -0x0623,  0x0BCD, -0x1780,  0x6794,  0x234C, -0x0A78,  0x0400,
      -0x010A,  0x0009,  0x0034, -0x0054,  0x0041, -0x0022,  0x000A, -0x0001,
       0x0000,  0x0001,  0x0000,  0x0000,  0x0000 },
    /* Table6 */
    {  0x0002, -0x0008,  0x0010, -0x0023,  0x002B,  0x001A, -0x00EB,  0x027B,
      -0x0548,  0x0AFA, -0x16FA,  0x53E0,  0x3C07, -0x1249,  0x080E, -0x0347,
       0x015B, -0x0044, -0x0017,  0x0046, -0x0023,  0x0011, -0x0005,  0x0000,
       0x0000,  0x0000,  0x0000,  0x0000,  0x0000 },
    /* Table7 */
    { -0x0005,  0x0011, -0x0023,  0x0046, -0x0017, -0x0044,  0x015B, -0x0347,
       0x080E, -0x1249,  0x3C07,  0x53E0, -0x16FA,  0x0AFA, -0x0548,  0x027B,
      -0x00EB,  0x001A,  0x002B, -0x0023,  0x0010, -0x0008,  0x0002,  0x0000,
       0x0000,  0x0000,  0x0000,  0x0000,  0x0000 },
};

/* One output phase. The taps are 1/8000h units; the accumulator carries full
 * precision and is scaled once at the end rather than per term. */
static int16_t zigzag_phase(const int16_t* ring, int pos, const int16_t* tbl)
{
    int32_t sum = 0;
    for (int i = 1; i <= 29; ++i)
        sum += (int32_t)ring[(pos - i) & 0x1F] * (int32_t)tbl[i - 1];
    return clamp16(sum >> 15);
}

/* Feed one input frame; writes 7 output frames every 6th call and returns the
 * number of int16 values written (0 otherwise). */
static int zigzag_push(const int16_t* in, int channels, int16_t* out)
{
    for (int c = 0; c < channels; ++c)
        g_xa.zz_ring[c][g_xa.zz_pos & 0x1F] = in[c];
    g_xa.zz_pos = (g_xa.zz_pos + 1) & 0x1F;

    if (--g_xa.zz_sixstep > 0)
        return 0;
    g_xa.zz_sixstep = 6;

    int written = 0;
    for (int phase = 0; phase < 7; ++phase)
        for (int c = 0; c < channels; ++c)
            out[written++] = zigzag_phase(g_xa.zz_ring[c], g_xa.zz_pos, kZigZag[phase]);
    return written;
}

static void zigzag_reset(void)
{
    memset(g_xa.zz_ring, 0, sizeof(g_xa.zz_ring));
    g_xa.zz_pos     = 0;
    g_xa.zz_sixstep = 6;
}


/* Decode 28 ADPCM samples from a pre-extracted nibble stream into PCM.
 * Independent of byte/nibble layout, which is handled by the caller. */
void decode_block(uint8_t sound_param,
                  const uint8_t* nibbles,
                  int chan,
                  int16_t* out)
{
    int shift  = sound_param & 0x0F;
    int filter = (sound_param >> 4) & 0x03;   /* only bits 4..5 used */
    if (shift  > 12) shift = 9;

    int K0 = kFilterK0[filter];
    int K1 = kFilterK1[filter];

    int32_t h1 = g_xa.hist1[chan];
    int32_t h2 = g_xa.hist2[chan];

    for (int i = 0; i < 28; ++i) {
        /* Sign-extend 4-bit nibble into 16-bit (place in top 4 bits). */
        int32_t s = (int16_t)(nibbles[i] << 12);
        s >>= shift;
        s += (h1 * K0 + h2 * K1 + 32) >> 6;
        int16_t clamped = clamp16(s);
        out[i] = clamped;
        h2 = h1;
        h1 = clamped;
    }

    g_xa.hist1[chan] = h1;
    g_xa.hist2[chan] = h2;
}

/* Extract 28 4-bit nibbles for one ADPCM block from a sound group's
 * 112-byte data area.
 *
 * The 8 blocks per group are processed in 4 stereo pairs (i = 0..3 in
 * Sony's "headtable" layout). For pair i, both L and R blocks share
 * the same 28 byte offsets within the data area:
 *
 *   byte_offset(sample s) = i + 16*(s/4) + 4*(s%4)
 *
 * Each byte holds two nibbles — low = L sample, high = R sample of the
 * same pair. The 4 i-values partition the 112 bytes into 4 disjoint
 * sets of 28, each set producing one stereo pair of blocks. */
void extract_nibbles(const uint8_t* data, int pair_i,
                     int high_nibble, uint8_t* nibbles_out)
{
    for (int s = 0; s < 28; ++s) {
        int off = pair_i + 16 * (s / 4) + 4 * (s % 4);
        uint8_t b = data[off];
        nibbles_out[s] = high_nibble ? (b >> 4) : (b & 0x0F);
    }
}

/* SP byte indices for the 8 blocks (4-bit mode), in pair order:
 *   pair 0: bytes  0 (L),  1 (R)
 *   pair 1: bytes  2 (L),  3 (R)
 *   pair 2: bytes  8 (L),  9 (R)
 *   pair 3: bytes 10 (L), 11 (R)
 * Bytes 4..7 and 12..15 are redundant copies of the SP halves above. */
constexpr int kHeadTable[4] = { 0, 2, 8, 10 };

/* Decode one XA audio sector's 18 sound groups -> stereo PCM samples.
 * Returns number of int16 samples written to `out` (interleaved if stereo).
 *
 * Layout (within the 2336-byte audio data of a Mode 2 Form 2 sector):
 *   bytes  0..7   : subheader (file, chan, submode, codinginfo, +copy)
 *   bytes  8..2311: 18 sound groups of 128 bytes each
 *   bytes 2312..  : padding + EDC (ignored)
 *
 * Each sound group:
 *   bytes  0..3 : SP[0..3] (4-bit mode: blocks 0..3)  / 8-bit: blocks 0..3
 *   bytes  4..7 : SP[4..7] (4-bit) / SP[0..3] copy (8-bit)
 *   bytes  8..11: SP copies
 *   bytes 12..15: SP copies
 *   bytes 16..127: 112 bytes ADPCM data
 */
int decode_xa_sector(const uint8_t* sec_user_data,
                     int /*coding_info*/,
                     bool stereo,
                     int16_t* out)
{
    const uint8_t* groups = sec_user_data + 8;
    int out_idx = 0;

    uint8_t nibbles[28];
    int16_t L[28], R[28];

    for (int g = 0; g < 18; ++g) {
        const uint8_t* group = groups + g * 128;
        const uint8_t* data  = group + 16;

        for (int pair = 0; pair < 4; ++pair) {
            int sp_idx = kHeadTable[pair];

            if (stereo) {
                extract_nibbles(data, pair, /*high=*/0, nibbles);
                decode_block(group[sp_idx + 0], nibbles, /*chan=*/0, L);
                extract_nibbles(data, pair, /*high=*/1, nibbles);
                decode_block(group[sp_idx + 1], nibbles, /*chan=*/1, R);
                for (int i = 0; i < 28; ++i) {
                    out[out_idx++] = L[i];
                    out[out_idx++] = R[i];
                }
            } else {
                /* Mono: the 8 blocks all feed channel 0. Two blocks per
                 * pair via low/high nibbles, in sequence. */
                extract_nibbles(data, pair, /*high=*/0, nibbles);
                decode_block(group[sp_idx + 0], nibbles, /*chan=*/0, L);
                for (int i = 0; i < 28; ++i) out[out_idx++] = L[i];
                extract_nibbles(data, pair, /*high=*/1, nibbles);
                decode_block(group[sp_idx + 1], nibbles, /*chan=*/0, L);
                for (int i = 0; i < 28; ++i) out[out_idx++] = L[i];
            }
        }
    }
    return out_idx;
}

} // namespace

/** @brief Apply the XA gain (the forced gain while one is set) to the SPU's CD input. */
static void PsyX_XA_ApplyGain(void)
{
    PsyX_SPUAL_CDInputSetGain(g_xa.forced_gain >= 0.0f ? g_xa.forced_gain : g_xa.gain);
}

extern "C" void PsyX_XA_Init(void)
{
    if (g_xa.initialized) return;
    PsyX_XA_ApplyGain();
    g_sent.ring.assign((size_t)(PsyX_SPUAL_CDInputSpace() + PsyX_SPUAL_CDInputPending()) * 2, 0);
    g_xa.initialized = true;
}

extern "C" void PsyX_XA_Shutdown(void)
{
    if (!g_xa.initialized) return;
    PsyX_XA_Stop();
    g_xa.initialized = false;
}

extern "C" void PsyX_XA_Start(int sector, int file, int chan)
{
    if (!g_xa.initialized) PsyX_XA_Init();
    PsyX_XA_Stop();
    g_xa.playhead    = sector;
    g_xa.start_lba   = sector;
    g_xa.out_valid   = false;
    zigzag_reset();
    g_xa.filter_file = file;
    g_xa.filter_chan = chan;
    g_xa.hist1[0] = g_xa.hist1[1] = 0;
    g_xa.hist2[0] = g_xa.hist2[1] = 0;
    g_xa.active   = true;
    /* Source is started after the first buffer is queued. */
}

extern "C" void PsyX_XA_Stop(void)
{
    if (!g_xa.initialized) return;
    g_xa.active = false;
    g_spec.open = false;
    PsyX_SPUAL_CDInputClear();
}

/** @brief Push frames to the CD input and note them in g_sent.
 *
 * @param pcm Interleaved frames.
 * @param frames Frame count.
 * @param channels 1 or 2.
 * @return The frames the input took. */
static int PsyX_XA_Send(const int16_t* pcm, int frames, int channels)
{
    if (g_spec.open && PsyX_SPUAL_CDInputPending() == 0) g_spec.misplaced = true;
    const int got = PsyX_SPUAL_CDInputPush(pcm, frames, channels);
    const size_t size = g_sent.ring.size() / 2;
    for (int i = 0; i < got; i++)
    {
        int16_t* to = &g_sent.ring[(size_t)(g_sent.total++ % size) * 2];
        to[0] = pcm[i * channels];
        to[1] = pcm[i * channels + channels - 1];
    }
    return got;
}

/** @brief Return the CD input and the decode to where the speculation began: the frames that waited then, and the place behind them. */
static void PsyX_XA_TakeBack(void)
{
    const size_t size = g_sent.ring.size() / 2;
    PsyX_SPUAL_CDInputClear();
    for (int left = g_spec.waiting; left > 0;)
    {
        const size_t from = (size_t)((g_spec.sent - (unsigned long long)left) % size);
        const int    n    = (int)std::min((size_t)left, size - from);
        PsyX_SPUAL_CDInputPush(&g_sent.ring[from * 2], n, 2);
        left -= n;
    }
    g_sent.total = g_spec.sent;
    static_cast<XAPlace&>(g_xa) = g_spec.was;
    g_spec.n_taken_back++;
}

extern "C" void PsyX_XA_Speculate(int on, int commit)
{
    if (!on)
    {
        if (g_spec.open && g_spec.misplaced && !commit) PsyX_XA_TakeBack();
        g_spec.open = false;
        return;
    }
    g_spec.open = g_xa.active;
    if (!g_spec.open) return;
    g_spec.misplaced = false;
    g_spec.waiting   = PsyX_SPUAL_CDInputPending();
    g_spec.was       = g_xa;
    g_spec.sent      = g_sent.total;
}

extern "C" unsigned long long PsyX_XA_SpeculationsTakenBack(void) { return g_spec.n_taken_back; }

extern "C" int PsyX_XA_IsActive(void) { return g_xa.active ? 1 : 0; }
extern "C" int PsyX_XA_GetCurrentSector(void) { return g_xa.active ? g_xa.playhead : 0; }

extern "C" void PsyX_XA_SetVolume(float linear_gain)
{
    g_xa.gain = linear_gain;
    PsyX_XA_ApplyGain();
}

extern "C" void PsyX_XA_ForceGain(float linear_gain)
{
    g_xa.forced_gain = linear_gain;
    PsyX_XA_ApplyGain();
}


/** @brief Restart the decode at `lba` (not before the stream's start) with the ADPCM history and the interpolator cleared.
 *
 * @param lba The first sector to read. */
static void PsyX_XA_Reseek(int lba)
{
    g_xa.playhead = lba < g_xa.start_lba ? g_xa.start_lba : lba;
    g_xa.hist1[0] = g_xa.hist1[1] = 0;
    g_xa.hist2[0] = g_xa.hist2[1] = 0;
    zigzag_reset();
    g_xa.n_reseek++;
}

/** @brief Push `frames` frames of silence to the CD input.
 *
 * @param frames Frames to push. */
static void PsyX_XA_PushSilence(long long frames)
{
    static const int16_t zeros[1024 * 2] = {};
    while (frames > 0)
    {
        const int n = frames > 1024 ? 1024 : (int)frames;
        const int got = PsyX_XA_Send(zeros, n, 2);
        g_xa.n_silence += (unsigned long long)got;
        if (got < n) { g_xa.n_refused += (unsigned long long)(frames - got); return; }
        frames -= n;
    }
}

/** @brief Push one decoded sector's frames so that the first plays at head position `start_f`: silence before it, or its leading frames dropped when the render has passed them.
 *
 * @param pcm Interleaved frames.
 * @param frames Frame count.
 * @param channels 1 or 2.
 * @param start_f The head position, in frames, at which the first frame plays.
 * @param head_f The head position, in frames, at the render's current output sample. */
static void PsyX_XA_Place(const int16_t* pcm, int frames, int channels, long long start_f, long long head_f)
{
    const long long at = start_f - (head_f + PsyX_SPUAL_CDInputPending());
    int skip = 0;
    if (at > kAlignFrames)
        PsyX_XA_PushSilence(at);
    else if (at < -kAlignFrames)
        skip = -at >= frames ? frames : (int)-at;
    g_xa.n_late += (unsigned long long)skip;
    const int n = frames - skip;
    const int got = n > 0 ? PsyX_XA_Send(pcm + skip * channels, n, channels) : 0;
    g_xa.n_refused += (unsigned long long)(n - got);
    g_xa.out_end_f = head_f + PsyX_SPUAL_CDInputPending();
    g_xa.out_valid = true;
}

extern "C" void PsyX_XA_PumpTo(int end_lba, long long head_f, int frames_per_lba)
{
    if (!g_xa.initialized || !g_xa.active) return;
    if (!PsyX_IsCDImageInit()) return;

    /* A head past the image's last sector is in the lead-out, where no
     * sector exists: the read ends at the image's end. */
    const long long image_sectors = (long long)(g_imageFile.size / kSectorSize);
    if (image_sectors > 0 && end_lba > image_sectors)
    {
        g_xa.n_image_end++;
        end_lba = (int)image_sectors;
    }

    if (g_xa.out_valid && g_xa.out_end_f - (head_f + PsyX_SPUAL_CDInputPending()) > kRewindFrames)
    {
        /* The render position moved back past the pushed audio: a rewind. */
        PsyX_SPUAL_CDInputClear();
        g_xa.out_valid = false;
        PsyX_XA_Reseek(end_lba - kWarmSectors);
    }
    else if (end_lba - g_xa.playhead > kCatchUpSectors)
        PsyX_XA_Reseek(end_lba - kWarmSectors);
    if (g_xa.playhead >= end_lba) return;

    /* Save the cd image's current cursor; we restore on the way out so
     * concurrent CdRead calls see no disturbance. */
    int saved_pos = vftell(&g_imageFile);
    int saved_source = PsyX_CDFS_SetReadSource(kReadSourceXA);

    uint8_t sector[kSectorSize];
    /* Worst case: 18 groups * 8 blocks * 28 samples = 4032 int16. */
    int16_t pcm[4032 * 2];
    static int16_t zz_out[kSectorFramesMax * 2];

    while (g_xa.playhead < end_lba) {
        if (vfseek(&g_imageFile, g_xa.playhead * kSectorSize, SEEK_SET) != 0)
            break;
        if (vfread(sector, 1, kSectorSize, &g_imageFile) != (size_t)kSectorSize)
            break;
        if (g_xa.playhead > g_xa.max_read_lba) g_xa.max_read_lba = g_xa.playhead;
        /* AudioSector layout: 12 sync + 3 addr + 1 mode + 2336 data. */
        const uint8_t* user = sector + 16;
        uint8_t sub_file = user[0];
        uint8_t sub_chan = user[1];
        uint8_t sub_smode= user[2];
        uint8_t sub_coding = user[3];

        bool is_audio = (sub_smode & 0x04) != 0;   /* submode bit 2: audio */
        bool match    = is_audio
                     && (g_xa.filter_file < 0 || (int)sub_file == g_xa.filter_file)
                     && (g_xa.filter_chan < 0 || (int)sub_chan == g_xa.filter_chan);

        g_xa.playhead++;
        if (!match) continue;

        bool stereo  = (sub_coding & 0x03) == 1;
        bool half_sr = (sub_coding & 0x0C) == 0x04;
        bool bits8   = (sub_coding & 0x30) == 0x10;
        int channels = stereo ? 2 : 1;

        if (bits8) {
            /* Not encountered in Spyro to date; skip until we have a sample. */
            continue;
        }

        int n_samples = decode_xa_sector(user, sub_coding, stereo, pcm);
        int frames = n_samples / channels;

        /* 37800 Hz goes through the CD decoder's zigzag interpolation to
         * 44100 Hz. An 18900 Hz sector repeats each input frame to 37800 Hz
         * first; psx-spx does not settle the half-rate response, and Spyro
         * has not been observed to use it. */
        int zz_used = 0;
        for (int f = 0; f < frames; ++f) {
            int reps = half_sr ? 2 : 1;
            for (int r = 0; r < reps; ++r)
                zz_used += zigzag_push(pcm + f * channels, channels, zz_out + zz_used);
        }
        /* The sector's audio starts when the head has read it, at the
         * start of the next sector. */
        PsyX_XA_Place(zz_out, zz_used / channels, channels,
                      (long long)g_xa.playhead * frames_per_lba, head_f);
        g_xa.n_sectors++;

        g_xa.sample_rate = half_sr ? 18900 : 37800;
        g_xa.channels    = channels;
    }

    /* Restore cursor. */
    vfseek(&g_imageFile, saved_pos, SEEK_SET);
    PsyX_CDFS_SetReadSource(saved_source);
}

extern "C" void PsyX_XA_EndStats(unsigned long long* image_end_pumps, int* max_read_lba, int* image_sectors)
{
    if (image_end_pumps) *image_end_pumps = g_xa.n_image_end;
    if (max_read_lba) *max_read_lba = g_xa.max_read_lba;
    if (image_sectors) *image_sectors = (int)(g_imageFile.size / kSectorSize);
}

extern "C" void PsyX_XA_Stats(unsigned long long* sectors, unsigned long long* silence,
                              unsigned long long* late, unsigned long long* refused,
                              unsigned long long* reseeks)
{
    if (sectors) *sectors = g_xa.n_sectors;
    if (silence) *silence = g_xa.n_silence;
    if (late) *late = g_xa.n_late;
    if (refused) *refused = g_xa.n_refused;
    if (reseeks) *reseeks = g_xa.n_reseek;
}
