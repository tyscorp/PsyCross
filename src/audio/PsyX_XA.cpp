/* XA-ADPCM streaming source.
 *
 * Spyro 1's music is XA-ADPCM (file=1, chan=track%8, real-time mode).
 * The PS1 hardware would auto-decode matching Mode 2 Form 2 sectors;
 * PsyCross has no equivalent path (its "XA" branch in CdSync just
 * advances a fake sector counter and discards bytes). This file
 * provides the missing decode + an OpenAL streaming source.
 *
 * Pump model: caller (typically psyq_CdSync) invokes PsyX_XA_Pump()
 * once per frame; we read N sectors from g_imageFile starting at the
 * current playhead, decode matching audio sectors, and queue PCM into
 * a small ring of OpenAL buffers. Sectors that don't match the filter
 * (or aren't audio at all) just advance the playhead.
 */

#include "PsyX_XA.h"
#include "../PsyX_main.h"

#include <AL/al.h>
#include <AL/alc.h>
#include <AL/alext.h>   /* AL_DIRECT_CHANNELS_SOFT */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

/* PsyCross internals. LIBCD.C is built as C++ (psyq surface), so
 * vfread/vfseek/vftell have C++ linkage — declare them in the global
 * namespace, not extern "C", so the mangled names match. */
typedef struct _VFILE {
    FILE*           fp;
    unsigned char*  basePtr;
    unsigned char*  curPtr;
    size_t          size;
} VFILE;
extern VFILE g_imageFile;
size_t vfread(void* buf, size_t es, size_t ec, VFILE* s);
int    vfseek(VFILE* s, int off, int origin);
int    vftell(VFILE* s);
extern "C" int g_cdSectorSize;

namespace {

constexpr int kSectorSize    = 2352;
constexpr int kRingBuffers   = 6;
constexpr int kPumpBatch     = 8;     /* sectors per pump call default */

/* XA-ADPCM filter coefficients, scaled by 64. */
const int kFilterK0[5] = { 0,   60,  115,  98, 122 };
const int kFilterK1[5] = { 0,    0,  -52, -55, -60 };

struct XAState {
    bool     initialized = false;
    bool     active      = false;
    ALuint   source      = 0;
    ALuint   buffers[kRingBuffers] = {};
    bool     buf_in_use[kRingBuffers] = {};

    int      playhead    = 0;     /* absolute LBA */
    /* Pumps that found the playhead at the image's end, and the highest
     * LBA read. */
    unsigned long long n_image_end = 0;
    int      max_read_lba = -1;
    int      filter_file = -1;
    int      filter_chan = -1;

    /* ADPCM history per stereo channel (left=0, right=1). */
    int32_t  hist1[2] = { 0, 0 };
    int32_t  hist2[2] = { 0, 0 };

    /* Most recent codinginfo sample rate / channel count, used for
     * the current sector's queued buffer. */
    int      sample_rate = 37800;
    int      channels    = 2;
    bool     bits_8      = false;

    float    gain         = 1.0f;
    float    forced_gain  = -1.0f;   /* >=0 → overrides `gain` */

    /* 37800 -> 44100 zigzag resampler. The ring holds the last 32 input
     * samples per channel and persists across sectors, the stream being
     * continuous; sixstep counts down the six inputs that produce seven
     * outputs. */
    int16_t  zz_ring[2][32] = {};
    int      zz_pos     = 0;
    int      zz_sixstep = 6;
} g_xa;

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

/* Reclaim any OpenAL buffers that the source has finished playing. */
void reclaim_processed_buffers()
{
    if (g_xa.source == 0) return;
    ALint processed = 0;
    alGetSourcei(g_xa.source, AL_BUFFERS_PROCESSED, &processed);
    while (processed-- > 0) {
        ALuint b = 0;
        alSourceUnqueueBuffers(g_xa.source, 1, &b);
        for (int i = 0; i < kRingBuffers; ++i) {
            if (g_xa.buffers[i] == b) { g_xa.buf_in_use[i] = false; break; }
        }
    }
}

int find_free_buffer()
{
    for (int i = 0; i < kRingBuffers; ++i) {
        if (!g_xa.buf_in_use[i]) return i;
    }
    return -1;
}

} // namespace

/* Pick an OpenAL resampler by name rather than by enum index: the index list
 * has gained entries across openal-soft releases, so a hardcoded number
 * silently means something else against a different runtime. Preference runs
 * best-first and falls back to whatever the device defaults to. */
static void PsyX_XA_SelectResampler(ALuint source)
{
#ifdef AL_SOFT_source_resampler
    if (!alIsExtensionPresent("AL_SOFT_source_resampler"))
        return;
    static const char* kPreferred[] = {
        "23rd order Sinc",   /* bsinc24 - band-limited, scales with ratio */
        "11th order Sinc",   /* bsinc12 */
        "4-point Gaussian",
    };
    /* Resolved at runtime: the loader's headers do not always declare it even
     * when the driver exports it. */
    typedef const ALchar* (AL_APIENTRY *LPALGETSTRINGISOFT)(ALenum, ALsizei);
    LPALGETSTRINGISOFT p_alGetStringiSOFT =
        (LPALGETSTRINGISOFT)alGetProcAddress("alGetStringiSOFT");
    if (!p_alGetStringiSOFT)
        return;
    const ALint count = alGetInteger(AL_NUM_RESAMPLERS_SOFT);
    for (size_t p = 0; p < sizeof(kPreferred) / sizeof(kPreferred[0]); p++) {
        for (ALint i = 0; i < count; i++) {
            const ALchar* name = p_alGetStringiSOFT(AL_RESAMPLER_NAME_SOFT, i);
            if (name && strcmp(name, kPreferred[p]) == 0) {
                alSourcei(source, AL_SOURCE_RESAMPLER_SOFT, i);
                eprintinfo("XA: resampler '%s' (index %d)\n", name, (int)i);
                return;
            }
        }
    }
#else
    (void)source;
#endif
}

extern "C" void PsyX_XA_Init(void)
{
    if (g_xa.initialized) return;
    alGenSources(1, &g_xa.source);
    alGenBuffers(kRingBuffers, g_xa.buffers);
    alSourcei(g_xa.source, AL_SOURCE_RELATIVE, AL_TRUE);
    /* XA is a finished stereo mix, not a positioned sound: route its channels
     * straight to the matching output channels. Left to the normal path it is
     * treated as a stereo source to be spatialised, which on a device whose
     * driver auto-enables HRTF convolves the music with head-related filters.
     * Measured broadband level effect on a plain stereo device: none. */
    if (alIsExtensionPresent("AL_SOFT_direct_channels"))
        alSourcei(g_xa.source, AL_DIRECT_CHANNELS_SOFT, AL_TRUE);
    /* XA sectors decode at 37800 Hz and OpenAL resamples them to the device
     * rate. The default resampler does not band-limit for the ratio, which
     * both rolls off content below the source's 18.9 kHz Nyquist and mirrors
     * energy back above it. */
    PsyX_XA_SelectResampler(g_xa.source);
    alSourcef(g_xa.source, AL_GAIN,
              g_xa.forced_gain >= 0.0f ? g_xa.forced_gain : g_xa.gain);
    alSourcef(g_xa.source, AL_PITCH, 1.0f);
    g_xa.initialized = true;
}

extern "C" void PsyX_XA_Shutdown(void)
{
    if (!g_xa.initialized) return;
    PsyX_XA_Stop();
    alDeleteSources(1, &g_xa.source);
    alDeleteBuffers(kRingBuffers, g_xa.buffers);
    g_xa.source = 0;
    memset(g_xa.buffers, 0, sizeof(g_xa.buffers));
    g_xa.initialized = false;
}

extern "C" void PsyX_XA_Start(int sector, int file, int chan)
{
    if (!g_xa.initialized) PsyX_XA_Init();
    PsyX_XA_Stop();
    g_xa.playhead    = sector;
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
    if (g_xa.source) {
        alSourceStop(g_xa.source);
        ALint queued = 0;
        alGetSourcei(g_xa.source, AL_BUFFERS_QUEUED, &queued);
        while (queued-- > 0) {
            ALuint b = 0;
            alSourceUnqueueBuffers(g_xa.source, 1, &b);
        }
    }
    for (int i = 0; i < kRingBuffers; ++i) g_xa.buf_in_use[i] = false;
}

extern "C" void PsyX_XA_EndStats(unsigned long long* image_end_pumps, int* max_read_lba, int* image_sectors)
{
    if (image_end_pumps) *image_end_pumps = g_xa.n_image_end;
    if (max_read_lba) *max_read_lba = g_xa.max_read_lba;
    if (image_sectors) *image_sectors = (int)(g_imageFile.size / kSectorSize);
}

extern "C" int PsyX_XA_IsActive(void) { return g_xa.active ? 1 : 0; }
extern "C" int PsyX_XA_GetCurrentSector(void) { return g_xa.active ? g_xa.playhead : 0; }

extern "C" void PsyX_XA_SetVolume(float linear_gain)
{
    g_xa.gain = linear_gain;
    if (g_xa.source && g_xa.forced_gain < 0.0f) {
        alSourcef(g_xa.source, AL_GAIN, linear_gain);
    }
}

extern "C" void PsyX_XA_ForceGain(float linear_gain)
{
    g_xa.forced_gain = linear_gain;
    if (g_xa.source) {
        float g = (linear_gain >= 0.0f) ? linear_gain : g_xa.gain;
        alSourcef(g_xa.source, AL_GAIN, g);
    }
}


extern "C" void PsyX_XA_Pump(int maxSectors)
{
    if (!g_xa.initialized || !g_xa.active) return;
    if (g_imageFile.fp == NULL && g_imageFile.basePtr == NULL) return;
    if (maxSectors <= 0) maxSectors = kPumpBatch;

    reclaim_processed_buffers();

    /* Save the cd image's current cursor; we restore on the way out so
     * concurrent CdRead calls see no disturbance. */
    int saved_pos = vftell(&g_imageFile);

    uint8_t sector[kSectorSize];
    /* Worst case stereo: 18 groups * 4 stereo pairs * 28 frames = 2016
     * stereo frames = 4032 int16. Round up. */
    int16_t pcm_accum[8192 * 2];
    int pcm_used = 0;
    int sample_rate = g_xa.sample_rate;
    int channels    = g_xa.channels;

    /* A playhead at the image's last sector + 1 is in the lead-out, where
     * no sector exists: the stream reads no further. An image of unknown
     * size (file-backed, size 0) relies on vfread's short count. */
    const long long image_sectors = (long long)(g_imageFile.size / kSectorSize);

    for (int n = 0; n < maxSectors; ++n) {
        int free_slot = find_free_buffer();
        if (free_slot < 0) break;     /* ring full — wait for next pump */

        if (image_sectors > 0 && g_xa.playhead >= image_sectors) {
            g_xa.n_image_end++;
            break;
        }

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
        sample_rate  = half_sr ? 18900 : 37800;
        channels     = stereo  ? 2 : 1;


        if (bits8) {
            /* Not encountered in Spyro to date; skip until we have a sample. */
            continue;
        }

        /* Decode into accum, flush to a single AL buffer per pump if
         * we already accumulated for a different format — keeps things
         * simple for Spyro (one format per track). */
        int n_samples = decode_xa_sector(user, sub_coding, stereo,
                                          pcm_accum + pcm_used);
        pcm_used += n_samples;

        /* Flush every sector to keep latency low and avoid mixing rates
         * across sample-rate changes (rare). */
        ALenum fmt = (channels == 2) ? AL_FORMAT_STEREO16 : AL_FORMAT_MONO16;
        ALuint b = g_xa.buffers[free_slot];

        /* 37800 Hz is resampled here with the CD decoder's own filter and
         * queued at 44100 so the backend has no conversion left to do. The
         * half-rate 18900 Hz case has a different (and per psx-spx less
         * settled) response and is left to the backend; Spyro has not been
         * observed to use it. */
        if (sample_rate == 37800) {
            /* 7 out per 6 in, plus a frame of slack. */
            static int16_t zz_out[8192 * 2 * 7 / 6 + 16];
            int zz_used = 0;
            for (int f = 0; f + channels <= pcm_used; f += channels)
                zz_used += zigzag_push(pcm_accum + f, channels, zz_out + zz_used);
            alBufferData(b, fmt, zz_out, zz_used * sizeof(int16_t), 44100);
        } else {
            alBufferData(b, fmt, pcm_accum, pcm_used * sizeof(int16_t), sample_rate);
        }
        alSourceQueueBuffers(g_xa.source, 1, &b);
        g_xa.buf_in_use[free_slot] = true;
        pcm_used = 0;

        g_xa.sample_rate = sample_rate;
        g_xa.channels    = channels;
    }

    /* Restore cursor. */
    vfseek(&g_imageFile, saved_pos, SEEK_SET);

    /* Make sure source is playing if we have any queued data. */
    ALint queued = 0;
    alGetSourcei(g_xa.source, AL_BUFFERS_QUEUED, &queued);
    if (queued > 0) {
        ALint state = 0;
        alGetSourcei(g_xa.source, AL_SOURCE_STATE, &state);
        if (state != AL_PLAYING) alSourcePlay(g_xa.source);
    }
}
