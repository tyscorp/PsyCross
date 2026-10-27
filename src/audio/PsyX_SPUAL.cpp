#include "../PsyX_main.h"

#include "psx/libspu.h"
#include "psx/libetc.h"
#include "psx/libmath.h"
#include "PsyX_SPUAL.h"
#include "PsyX_SPUFeed.h"
#include "PsyX_XA.h"

#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <stdint.h>
#include <atomic>
#include <AL/al.h>
#include <AL/alc.h>
#include <AL/alext.h>

/* Software SPU. The 24 voices, the envelope generators, the volume sweeps,
 * the noise generator, pitch modulation, the reverb unit and the CD audio
 * input are run per 44.1 kHz output sample from SPU RAM, in the order and
 * arithmetic psx-spx ("Sound Processing Unit (SPU)") gives. One clock
 * drives everything: the host calls PsyX_SPUAL_TickEnvelope with the
 * output samples its guest time has advanced by, and each sample both
 * advances the state the guest reads back (ENVX, the voice head) and
 * produces one stereo frame of the mix. The frames go to the device feed
 * (PsyX_SPUFeed), to the capture ring a recorder drains, or, while the host
 * speculates, to a buffer it commits or discards. */

static const char* getALCErrorString(int err)
{
	switch (err)
	{
	case ALC_NO_ERROR:
		return "AL_NO_ERROR";
	case ALC_INVALID_DEVICE:
		return "ALC_INVALID_DEVICE";
	case ALC_INVALID_CONTEXT:
		return "ALC_INVALID_CONTEXT";
	case ALC_INVALID_ENUM:
		return "ALC_INVALID_ENUM";
	case ALC_INVALID_VALUE:
		return "ALC_INVALID_VALUE";
	case ALC_OUT_OF_MEMORY:
		return "ALC_OUT_OF_MEMORY";
	default:
		return "AL_UNKNOWN";
	}
}

#define SPU_REALMEMSIZE			(512 * 1024)
#define SPU_MEMSIZE				(2048*1024)		// SPU_REALMEMSIZE
#define SPU_ADDR_MASK			(SPU_REALMEMSIZE - 1)

typedef struct
{
	u_char samplemem[SPU_MEMSIZE];
	u_char* writeptr;
} SPUMemory;

static SPUMemory s_SpuMemory;
static SDL_Mutex* g_SpuMutex = NULL;
static int g_spuInit = 0;
static int s_spuMallocVal = 0;


/* The SPU's two level generators, per psx-spx "SPU Volume and ADSR
 * Generator": a voice's ADSR envelope, whose level is the voice's ENVX
 * register, and the sweep of a volume register (a voice's left or right
 * volume, the main left or right volume), whose level is the register's
 * current volume.
 *
 * The SPU owns the clock and the register latches; these functions own the
 * level. The SPU calls, for each 44.1 kHz output sample:
 *   1. PsyX_SPUEnv_Tick for every voice whose phase is not
 *      PSYX_SPU_ENV_OFF, and PsyX_SPUSweep_Tick for every volume register;
 *   2. then PsyX_SPUEnv_KeyOff for a voice whose key-off store came since
 *      the previous sample, then PsyX_SPUEnv_KeyOn for a voice whose key-on
 *      store came since the previous sample.
 * Register writes of the ADSR words and of the volume registers call
 * PsyX_SPUEnv_SetADSR and PsyX_SPUSweep_Write at the store. A voice whose
 * playback head leaves an END block without REPEAT is silenced with
 * PsyX_SPUEnv_Silence. A zero-filled struct is the power-on state: phase
 * off, level 0, register words 0.
 *
 * The struct members after the public ones are the implementation's own;
 * the SPU copies the structs whole into save states and reads the public
 * members only through the functions. */

#include <stdint.h>


/** @brief The ADSR phase of a voice envelope. */
typedef enum
{
	PSYX_SPU_ENV_OFF     = 0,
	PSYX_SPU_ENV_ATTACK  = 1,
	PSYX_SPU_ENV_DECAY   = 2,
	PSYX_SPU_ENV_SUSTAIN = 3,
	PSYX_SPU_ENV_RELEASE = 4
} PsyX_SPUEnvPhase;

/** @brief One voice's ADSR envelope generator. */
typedef struct
{
	uint16_t adsr1;     /* ADSR register, low halfword, as last written */
	uint16_t adsr2;     /* ADSR register, high halfword, as last written */
	int16_t  level;     /* ENVX */
	uint8_t  phase;     /* PsyX_SPUEnvPhase */
	uint8_t  impl8;     /* implementation state from here on */
	uint32_t impl[5];
} PsyX_SPUEnvelope;

/** @brief The sweep generator of one volume register. */
typedef struct
{
	uint16_t reg;       /* the volume register as last written */
	int16_t  level;     /* the current volume */
	uint8_t  sweeping;  /* the register is in sweep mode */
	uint8_t  impl8[3];  /* implementation state from here on */
	uint32_t impl[4];
} PsyX_SPUSweep;

/** @brief Store the ADSR register pair; the envelope uses the words from this store on.
 * @param e The envelope.
 * @param adsr1 Low halfword (1F801C08h + voice * 10h).
 * @param adsr2 High halfword (1F801C0Ah + voice * 10h). */
static inline void PsyX_SPUEnv_SetADSR(PsyX_SPUEnvelope* e, uint16_t adsr1, uint16_t adsr2);

/** @brief Apply a key-on at the sample it takes effect.
 * @param e The envelope. */
static inline void PsyX_SPUEnv_KeyOn(PsyX_SPUEnvelope* e);

/** @brief Apply a key-off at the sample it takes effect.
 * @param e The envelope. */
static inline void PsyX_SPUEnv_KeyOff(PsyX_SPUEnvelope* e);

/** @brief Run the envelope for one 44.1 kHz sample.
 * @param e The envelope; its phase is not PSYX_SPU_ENV_OFF.
 * @return The level after the sample (ENVX). */
static inline int16_t PsyX_SPUEnv_Tick(PsyX_SPUEnvelope* e);

/** @brief Stop the envelope: phase off, level 0 (the voice's sample ended).
 * @param e The envelope. */
static inline void PsyX_SPUEnv_Silence(PsyX_SPUEnvelope* e);

/** @brief The envelope's level, the voice's ENVX.
 * @param e The envelope.
 * @return The level. */
static inline int16_t PsyX_SPUEnv_Level(const PsyX_SPUEnvelope* e);

/** @brief The envelope's ADSR phase.
 * @param e The envelope.
 * @return The phase. */
static inline PsyX_SPUEnvPhase PsyX_SPUEnv_Phase(const PsyX_SPUEnvelope* e);

/** @brief Store a volume register: direct mode sets the level, sweep mode starts the sweep from the current level.
 * @param s The sweep.
 * @param reg The register value. */
static inline void PsyX_SPUSweep_Write(PsyX_SPUSweep* s, uint16_t reg);

/** @brief Run the sweep for one 44.1 kHz sample; no change in direct mode.
 * @param s The sweep. */
static inline void PsyX_SPUSweep_Tick(PsyX_SPUSweep* s);

/** @brief The current volume, the value the register's current-volume read returns.
 * @param s The sweep.
 * @return The level. */
static inline int16_t PsyX_SPUSweep_Level(const PsyX_SPUSweep* s);

/* PsyX_SPUEnvelope.cpp - the SPU's level generators: a voice's ADSR
 * envelope (ENVX) and the sweep of a volume register (VOLX, MVOLX).
 *
 * Both generators share one stepping rule. A phase or a sweep register
 * gives a 5-bit shift, a 2-bit step value, a linear or exponential mode and
 * a direction. Every 44.1 kHz sample a 16-bit counter gains an increment;
 * when its bit 15 is set the counter clears and the level moves by one
 * step. The shift sizes both: shifts below 11 scale the step up and step
 * every sample, shifts above 11 keep the base step and halve the increment
 * per unit. The exponential increase slows once the level is at 6000h or
 * above; the exponential decrease scales the step by level / 8000h.
 *
 * Measured behaviour the stepping rule alone does not state: a store to
 * either ADSR word clears the step counter, and the new words apply from
 * the next sample in whatever phase the envelope is; a sweep whose
 * direction bit is decrease takes one step and then holds its level. */

namespace {

/** @brief The stepping parameters of one envelope phase or one sweep register. */
struct StepRule
{
	unsigned shift;    /* 0..1Fh */
	unsigned step;     /* 0..3 */
	bool exponential;
	bool decrease;     /* the direction bit */
	bool negative;     /* the sweep phase bit; false for ADSR phases */
};

/** @brief Advance a level by one sample under a stepping rule.
 *
 * The counter gains the rule's increment; when its bit 15 sets, the counter
 * clears and the level moves by the step and saturates. A rule whose shift
 * and step bits are all ones never steps.
 * @param r The rule.
 * @param level The level, updated in place.
 * @param counter The step counter, updated in place.
 * @return true when the level stepped this sample. */
inline bool advance(const StepRule& r, int32_t& level, uint32_t& counter)
{
	const bool frozen = ((r.shift << 2) | r.step) == 0x7Fu;
	int32_t step = 7 - (int32_t)r.step;
	if (r.decrease != r.negative)
		step = ~step;                                    /* +7..+4 becomes -8..-5 */
	step *= (int32_t)1 << (r.shift < 11 ? 11 - r.shift : 0);
	uint32_t inc = 0x8000u >> (r.shift > 11 ? r.shift - 11 : 0);

	if (r.exponential && !r.decrease && level >= 0x6000)
	{
		if (r.shift < 10)
			step /= 4;
		else if (r.shift >= 11)
			inc >>= 2;
		else
		{
			step /= 2;
			inc >>= 1;
		}
	}
	else if (r.exponential && r.decrease)
		step = (int32_t)(((int64_t)step * level) >> 15);   /* floor */

	if (!frozen && inc == 0)
		inc = 1;
	counter += inc;
	if ((counter & 0x8000u) == 0)
		return false;
	counter = 0;

	int32_t next = level + step;
	if (!r.decrease)
		next = next < -0x8000 ? -0x8000 : (next > 0x7FFF ? 0x7FFF : next);
	else if (r.negative)
		next = next < -0x8000 ? -0x8000 : (next > 0 ? 0 : next);
	else if (next < 0)
		next = 0;
	level = next;
	return true;
}

/** @brief The stepping rule of an envelope's current phase, read from its ADSR words.
 * @param e The envelope; its phase is not off.
 * @return The rule. */
inline StepRule phase_rule(const PsyX_SPUEnvelope* e)
{
	const unsigned a1 = e->adsr1, a2 = e->adsr2;
	switch (e->phase)
	{
	case PSYX_SPU_ENV_ATTACK:
		return { (a1 >> 10) & 0x1Fu, (a1 >> 8) & 3u, (a1 & 0x8000u) != 0, false, false };
	case PSYX_SPU_ENV_DECAY:
		return { (a1 >> 4) & 0xFu, 0u, true, true, false };
	case PSYX_SPU_ENV_SUSTAIN:
		return { (a2 >> 8) & 0x1Fu, (a2 >> 6) & 3u, (a2 & 0x8000u) != 0, (a2 & 0x4000u) != 0, false };
	default:
		return { a2 & 0x1Fu, 0u, (a2 & 0x20u) != 0, true, false };
	}
}

/** @brief The step counter of an envelope.
 * @param e The envelope.
 * @return Its counter word. */
inline uint32_t& env_counter(PsyX_SPUEnvelope* e)
{
	return e->impl[0];
}

/** @brief The step counter of a sweep.
 * @param s The sweep.
 * @return Its counter word. */
inline uint32_t& sweep_counter(PsyX_SPUSweep* s)
{
	return s->impl[0];
}

} // namespace

static inline void PsyX_SPUEnv_SetADSR(PsyX_SPUEnvelope* e, uint16_t adsr1, uint16_t adsr2)
{
	e->adsr1 = adsr1;
	e->adsr2 = adsr2;
	env_counter(e) = 0;
}

static inline void PsyX_SPUEnv_KeyOn(PsyX_SPUEnvelope* e)
{
	e->phase = PSYX_SPU_ENV_ATTACK;
	e->level = 0;
	env_counter(e) = 0;
}

static inline void PsyX_SPUEnv_KeyOff(PsyX_SPUEnvelope* e)
{
	if (e->phase == PSYX_SPU_ENV_OFF)
		return;
	e->phase = PSYX_SPU_ENV_RELEASE;
	env_counter(e) = 0;
}

static inline int16_t PsyX_SPUEnv_Tick(PsyX_SPUEnvelope* e)
{
	if (e->phase == PSYX_SPU_ENV_OFF)
		return e->level;
	int32_t level = e->level;
	advance(phase_rule(e), level, env_counter(e));
	e->level = (int16_t)level;

	if (e->phase == PSYX_SPU_ENV_ATTACK && level >= 0x7FFF)
	{
		e->phase = PSYX_SPU_ENV_DECAY;
		env_counter(e) = 0;
	}
	else if (e->phase == PSYX_SPU_ENV_DECAY && level <= (int32_t)(((e->adsr1 & 0xFu) + 1) << 11))
	{
		e->phase = PSYX_SPU_ENV_SUSTAIN;
		env_counter(e) = 0;
	}
	return e->level;
}

static inline void PsyX_SPUEnv_Silence(PsyX_SPUEnvelope* e)
{
	e->phase = PSYX_SPU_ENV_OFF;
	e->level = 0;
	env_counter(e) = 0;
}

static inline int16_t PsyX_SPUEnv_Level(const PsyX_SPUEnvelope* e)
{
	return e->level;
}

static inline PsyX_SPUEnvPhase PsyX_SPUEnv_Phase(const PsyX_SPUEnvelope* e)
{
	return (PsyX_SPUEnvPhase)e->phase;
}

static inline void PsyX_SPUSweep_Write(PsyX_SPUSweep* s, uint16_t reg)
{
	s->reg = reg;
	sweep_counter(s) = 0;
	s->impl8[0] = 0;                             /* not holding */
	s->sweeping = (reg & 0x8000u) != 0;
	if (!s->sweeping)
		s->level = (int16_t)(uint16_t)(reg << 1);   /* bits 0-14 hold the volume / 2 */
}

static inline void PsyX_SPUSweep_Tick(PsyX_SPUSweep* s)
{
	if (!s->sweeping || s->impl8[0])
		return;
	const unsigned r = s->reg;
	const StepRule rule = { (r >> 2) & 0x1Fu, r & 3u, (r & 0x4000u) != 0, (r & 0x2000u) != 0, (r & 0x1000u) != 0 };
	int32_t level = s->level;
	const bool stepped = advance(rule, level, sweep_counter(s));
	s->level = (int16_t)level;
	if (stepped && rule.decrease)
		s->impl8[0] = 1;
}

static inline int16_t PsyX_SPUSweep_Level(const PsyX_SPUSweep* s)
{
	return s->level;
}


typedef struct
{
	SpuVoiceAttr attr;	// .voice is Id of this channel; attr.loop_addr is the LSAX register

	ushort reverb;      // EON bit: the voice also feeds the reverb input
	int keyed_on;       // 1 once SetKey(SPU_ON,...) fired; cleared by SetKey(SPU_OFF,...)

	// ADSR envelope (ENVX).
	uint16_t  adsr1;        // ADSR register words as PSYQ packs them
	uint16_t  adsr2;
	uint8_t   adsr_phase;   // PsyX_SPUEnvPhase
	int16_t  adsr_volume;  // current envelope output, ENVX
	PsyX_SPUEnvelope env;

	// 1 between a key-on write and the next output sample: the SPU applies
	// KON once per sample, after mixing the sample in progress.
	int key_on_pending;

	// The voice head, psx-spx "SPU ADPCM Samples" / "SPU ADPCM Pitch": the
	// block being played, the repeat address register (LSAX, also loaded by
	// a Loop Start block), the pitch counter (bit 12 and up: the sample in
	// the block; bits 4-11: the interpolation index) and the decoder's
	// filter history. decoded[0..2] are the last three samples of the
	// previous block, decoded[3..30] the 28 of the current one, so the four
	// most recent samples are always contiguous.
	uint32_t cur_addr;
	uint32_t counter;
	int16_t  decoded[31];
	int16_t  adpcm_old;
	int16_t  adpcm_older;
	uint8_t  endx;          // ENDX: a Loop End block was left since key-on
	uint8_t  stock_ended;   // the head left an END block without REPEAT since key-on
	int16_t  out;           // this sample's level after ENVX (PMON source)
	// Decoder samples the head has advanced since key-on, in 1/4096ths, for
	// the instrument (PsyX_SPUAL_GetVoiceHead).
	int64_t consumed_dec_fp;

	// Voice volume: the registers as written, the current level, and the
	// sweep envelope a register in sweep mode runs.
	uint16_t vol_reg[2];
	int16_t  vol_cur[2];
	uint8_t  vol_sweep_on[2];
	PsyX_SPUSweep vol_sweep[2];

	// Sample override (host replacement PCM): audible only. The PCM lives
	// in the override pool under ov_serial; the head, the envelope and the
	// key status keep running on the stock sample in SPU RAM.
	uint32_t ov_serial;     // 0: no override for this key-on
	int64_t  ov_pos;        // position in the override PCM, 1/65536 samples
	int      ov_rings_out;  // the file outlasts the stock sample
	int      ov_flat;       // play at the file's rate, ignoring the pitch
	int      ov_loops;      // the stock sample loops
	int      ov_loop_start; // loop window in the override PCM, samples
	int      ov_loop_len;

	// Decode window [decode_lo, decode_hi) bytes of SPU RAM: attr.addr to
	// the END block the walk from it stops at, widened by the repeat
	// address's walk; the instrument's SpuWrite overlap test reads it.
	uint32_t decode_lo;
	uint32_t decode_hi;
} SPUALVoice;

const int s_spuVoiceCount = 24;

SPUALVoice	g_SpuVoices[s_spuVoiceCount];

// ─── Envelope generator (psx-spx) ──────────────────────────────────
//
// Register fields, psx-spx "SPU Volume and ADSR Generator":
//   ADSR1 bit 15    : attack mode       (0=linear, 1=exponential)
//   ADSR1 bits 14-10: attack shift      (0..1Fh)
//   ADSR1 bits  9-8 : attack step       (0..3 = +7,+6,+5,+4)
//   ADSR1 bits  7-4 : decay shift       (0..0Fh; step fixed -8, mode fixed exponential)
//   ADSR1 bits  3-0 : sustain level     (level = (N+1)*800h)
//   ADSR2 bit 15    : sustain mode      (0=linear, 1=exponential)
//   ADSR2 bit 14    : sustain direction (0=increase, 1=decrease)
//   ADSR2 bits 12-8 : sustain shift     (0..1Fh)
//   ADSR2 bits  7-6 : sustain step      (0..3 = +7..+4, or -8..-5 decreasing)
//   ADSR2 bit  5    : release mode      (0=linear, 1=exponential)
//   ADSR2 bits  4-0 : release shift     (0..1Fh; step fixed -8)

// ─── Voice ADSR phase machine ──────────────────────────────────────

/* The voice's envelope is the PsyX_SPUEnv generator above. adsr_phase and
 * adsr_volume mirror its phase and level after every call; the voice code
 * stores phase off when a one-shot sample ends, which silences the
 * generator, and writes adsr1/adsr2 from the attribute calls, which are
 * stored before the next sample. A release that reaches level 0 ends in
 * phase off, the state the voice allocation reads as free. */
static void SPUAL_Voice_EnvPull(SPUALVoice* v)
{
	if (v->adsr_phase == PSYX_SPU_ENV_OFF && PsyX_SPUEnv_Phase(&v->env) != PSYX_SPU_ENV_OFF)
		PsyX_SPUEnv_Silence(&v->env);
	if (v->env.adsr1 != v->adsr1 || v->env.adsr2 != v->adsr2)
		PsyX_SPUEnv_SetADSR(&v->env, v->adsr1, v->adsr2);
}

static void SPUAL_Voice_EnvPush(SPUALVoice* v)
{
	if (PsyX_SPUEnv_Phase(&v->env) == PSYX_SPU_ENV_RELEASE && PsyX_SPUEnv_Level(&v->env) == 0)
		PsyX_SPUEnv_Silence(&v->env);
	v->adsr_volume = PsyX_SPUEnv_Level(&v->env);
	v->adsr_phase = (uint8_t)PsyX_SPUEnv_Phase(&v->env);
}

static void SPUAL_Voice_EnvTick(SPUALVoice* v)
{
	SPUAL_Voice_EnvPull(v);
	PsyX_SPUEnv_Tick(&v->env);
	SPUAL_Voice_EnvPush(v);
}

static void SPUAL_Voice_EnvKeyOn(SPUALVoice* v)
{
	PsyX_SPUEnv_SetADSR(&v->env, v->adsr1, v->adsr2);
	PsyX_SPUEnv_KeyOn(&v->env);
	SPUAL_Voice_EnvPush(v);
}

static void SPUAL_Voice_EnvKeyOff(SPUALVoice* v)
{
	SPUAL_Voice_EnvPull(v);
	PsyX_SPUEnv_KeyOff(&v->env);
	SPUAL_Voice_EnvPush(v);
}


// ─── Common registers ──────────────────────────────────────────────

/* The SPU-wide state psx-spx describes beside the voices: main volume (a
 * sweep-capable pair), CD audio input volume and enables, the noise
 * generator, PMON/NON/EON masks, and the reverb unit with its registers,
 * its buffer address and the 39-tap resampling histories. */
typedef struct
{
	uint16_t mvol_reg[2];
	int16_t  mvol_cur[2];
	uint8_t  mvol_sweep_on[2];
	PsyX_SPUSweep mvol_sweep[2];

	int16_t  cd_vol[2];        // AVOLL/AVOLR, plain multipliers
	uint8_t  cd_enable;        // ATTR bit 0
	uint8_t  cd_reverb;        // ATTR bit 2
	uint8_t  reverb_master;    // ATTR bit 7
	uint8_t  noise_step;       // ATTR bits 9-8
	uint8_t  noise_shift;      // ATTR bits 13-10

	uint32_t pmon;             // PMON0/1
	uint32_t non;              // NON0/1

	int32_t  noise_timer;
	int16_t  noise_level;

	uint16_t rev_regs[32];     // 1F801DC0h..1F801DFEh, dAPF1..vRIN
	int16_t  rev_evol[2];      // EVOLL/EVOLR
	uint32_t rev_esa;          // work area start, bytes
	uint32_t rev_addr;         // BufferAddress, bytes
	int16_t  rev_in[2][64];    // 44.1 kHz reverb input history
	int16_t  rev_out[2][64];   // 22.05 kHz outputs, zero-stuffed at 44.1 kHz
	uint32_t rev_pos;          // history write index (both rings)
} SPUALCommon;

static SPUALCommon s_common;

static void SPUAL_Common_Reset(void)
{
	memset(&s_common, 0, sizeof(s_common));
	s_common.mvol_reg[0] = s_common.mvol_reg[1] = 0x3FFF;
	s_common.mvol_cur[0] = s_common.mvol_cur[1] = 0x7FFE;
	s_common.cd_vol[0] = s_common.cd_vol[1] = 0x7FFF;
	s_common.cd_enable = 1;
	s_common.rev_esa = SPU_REALMEMSIZE - 16;
	s_common.rev_addr = s_common.rev_esa;
	s_common.noise_level = 1;
}

static inline int32_t SPUAL_Clamp16(int32_t v)
{
	return v < -0x8000 ? -0x8000 : (v > 0x7FFF ? 0x7FFF : v);
}

/* A volume register's sweep is the PsyX_SPUSweep generator above; cur is
 * the register's current level, sweep_on whether the register is in sweep
 * mode. */
static void SPUAL_Sweep_Load(uint16_t reg, int16_t* cur, uint8_t* sweep_on, PsyX_SPUSweep* sweep)
{
	sweep->level = *cur;
	PsyX_SPUSweep_Write(sweep, reg);
	*cur = PsyX_SPUSweep_Level(sweep);
	*sweep_on = sweep->sweeping;
}

static void SPUAL_Sweep_Tick(PsyX_SPUSweep* sweep, int16_t* cur)
{
	sweep->level = *cur;
	PsyX_SPUSweep_Tick(sweep);
	*cur = PsyX_SPUSweep_Level(sweep);
}

/** @brief The volume register libspu writes for a value and an SpuVoiceAttr/SpuCommonAttr volume mode.
 *
 * Direct mode (SPU_VOICE_DIRECT16) keeps bits 0-14 of the value. The sweep
 * modes set bit 15 and the psx-spx mode bits (14 exponential, 13 decrease,
 * 12 phase negative) the mode names, with the value's bits 0-6 as the
 * sweep rate. The N/R suffix is read as the phase bit (normal, reverse).
 * @param value The attribute's volume value.
 * @param mode The attribute's volume mode.
 * @return The register value. */
static uint16_t SPUAL_Volume_Register(short value, int mode)
{
	static const uint16_t kModeBits[8] = {
		0x0000, 0x8000, 0x9000, 0xA000, 0xB000, 0xC000, 0xD000, 0xE000
	};
	if (mode <= 0 || mode > 7)
		return (uint16_t)value & 0x7FFF;
	return (uint16_t)(kModeBits[mode] | ((uint16_t)value & 0x7F));
}

// ─── ADPCM decoding and interpolation ──────────────────────────────

#include "PsyX_SPUAL_tables.inc"

/* psx-spx, CD-XA ADPCM decoding (the SPU-ADPCM header is "reportedly same as
 * for CD-XA"): pos/neg filter tables; SPU-ADPCM has five filters, 0..4. */
static const int kAdpcmPos[5] = { 0,  60, 115,  98, 122 };
static const int kAdpcmNeg[5] = { 0,   0, -52, -55, -60 };

/** @brief Decode the 28 samples of the 16-byte SPU-ADPCM block at `addr` with the voice's filter history.
 *
 * s = (signed nibble SHL (12 - shift)) + ((old*f0 + older*f1 + 32) SAR 6),
 * saturated to 16 bits; byte 0 holds the shift (bits 0-3) and filter (bits
 * 4-6), bytes 2-15 the nibbles, low nibble first. A shift above 12 is taken
 * as the nibble sign-extended to bit 15 and shifted right by it (psx-spx
 * gives no value for 13-15); a filter above 4 decodes as filter 0 (psx-spx
 * lists five).
 * @param addr Block byte address in SPU RAM.
 * @param out Receives 28 samples.
 * @param old Previous sample, updated.
 * @param older The one before, updated. */
static void SPUAL_DecodeBlock(uint32_t addr, int16_t* out, int16_t* old, int16_t* older)
{
	const u_char* b = s_SpuMemory.samplemem + (addr & SPU_ADDR_MASK);
	const int shift = b[0] & 0x0F;
	int filter = (b[0] >> 4) & 0x07;
	if (filter > 4) filter = 0;
	const int f0 = kAdpcmPos[filter], f1 = kAdpcmNeg[filter];
	int32_t o = *old, oo = *older;
	for (int j = 0; j < 28; j++)
	{
		const int nib = (b[2 + (j >> 1)] >> ((j & 1) * 4)) & 0x0F;
		int32_t s = (int32_t)(int16_t)(uint16_t)(nib << 12) >> shift;
		s += (o * f0 + oo * f1 + 32) >> 6;
		s = SPUAL_Clamp16(s);
		out[j] = (int16_t)s;
		oo = o;
		o = s;
	}
	*old = (int16_t)o;
	*older = (int16_t)oo;
}

/** @brief The SPU's 4-point gaussian interpolation of four consecutive samples at an interpolation index.
 *
 * psx-spx "4-Point Gaussian Interpolation":
 * out = (g[0FFh-i]*oldest SAR 15) + (g[1FFh-i]*older SAR 15)
 *     + (g[100h+i]*old SAR 15) + (g[000h+i]*new SAR 15).
 * At i = 0 the output is centred on `older` (weight 1FFh); i moves it
 * toward `old`.
 * @param i Interpolation index, 0..FFh.
 * @param oldest The sample before `older`.
 * @param older The sample the output sits on at i = 0.
 * @param old The sample the output approaches as i rises.
 * @param newest The sample after `old`.
 * @return The interpolated sample. */
static int32_t SPUAL_Gauss4(int i, int32_t oldest, int32_t older, int32_t old, int32_t newest)
{
	int32_t out = ((int32_t)kGauss[0x0FF - i] * oldest) >> 15;
	out += ((int32_t)kGauss[0x1FF - i] * older) >> 15;
	out += ((int32_t)kGauss[0x100 + i] * old) >> 15;
	out += ((int32_t)kGauss[0x000 + i] * newest) >> 15;
	return out;
}

/** @brief The voice's 4-point gaussian interpolation at its pitch counter.
 *
 * i = counter bits 4-11; the newest of the four samples is the one the
 * counter's bits 12 and up select.
 * @param v The voice.
 * @return The interpolated sample. */
static int32_t SPUAL_Voice_Gauss(const SPUALVoice* v)
{
	const int i = (v->counter >> 4) & 0xFF;
	const int k = (int)(v->counter >> 12) + 3;
	return SPUAL_Gauss4(i, v->decoded[k - 3], v->decoded[k - 2], v->decoded[k - 1], v->decoded[k]);
}

// ─── Voice head ────────────────────────────────────────────────────

/** @brief Enter the block at the voice's current address: a Loop Start flag copies the address to the repeat register, and the block is decoded after the previous block's last three samples.
 * @param v The voice. */
static void SPUAL_Voice_EnterBlock(SPUALVoice* v)
{
	const uint8_t flags = s_SpuMemory.samplemem[(v->cur_addr & SPU_ADDR_MASK) + 1];
	if (flags & 0x04)
		v->attr.loop_addr = v->cur_addr;
	v->decoded[0] = v->decoded[28];
	v->decoded[1] = v->decoded[29];
	v->decoded[2] = v->decoded[30];
	SPUAL_DecodeBlock(v->cur_addr, v->decoded + 3, &v->adpcm_old, &v->adpcm_older);
}

/** @brief Advance the voice's pitch counter by `step` and the head over every block it leaves.
 *
 * Leaving a block reads its flags from SPU RAM as they are then (psx-spx:
 * the header word of the current block is read every sample): Loop End sets
 * ENDX and jumps to the repeat address, and without Loop Repeat the voice
 * ends (psx-spx code 1, "End+Mute"); otherwise the head moves to the next
 * block. A write to SPU RAM never moves the head. Addresses wrap at 512 KB;
 * the start and repeat registers hold 8-byte units, so a byte address the
 * game passes is taken down to its 8-byte boundary.
 * @param v The voice.
 * @param step The pitch step, 0..4000h.
 * @return 0 when the voice ended at a block without Loop Repeat, else 1. */
static int SPUAL_Voice_Advance(SPUALVoice* v, uint32_t step)
{
	v->counter += step;
	while ((v->counter >> 12) >= 28)
	{
		v->counter -= 28u << 12;
		const uint8_t flags = s_SpuMemory.samplemem[(v->cur_addr & SPU_ADDR_MASK) + 1];
		if (flags & 0x01)
		{
			v->endx = 1;
			if (!(flags & 0x02))
			{
				v->stock_ended = 1;
				return 0;
			}
			v->cur_addr = v->attr.loop_addr & SPU_ADDR_MASK & ~7u;
		}
		else
			v->cur_addr = (v->cur_addr + 16) & SPU_ADDR_MASK;
		SPUAL_Voice_EnterBlock(v);
	}
	return 1;
}

/* Bytes from `addr` to and including the first END-flagged block, capped at
 * the end of SPU RAM; *loops is 0 when that block lacks REPEAT, else 1 (a
 * REPEAT bit there, or no END inside the cap). */
static int SPUAL_SampleByteLength(u_int addr, int max_bytes);

static int SPUAL_WalkLength(uint32_t addr, int* loops)
{
	int avail = SPU_REALMEMSIZE - (int)addr;
	if (avail < 0) avail = 0;
	int in_bytes = avail ? SPUAL_SampleByteLength(addr, avail) : 0;
	*loops = 1;
	if (in_bytes >= 16)
	{
		uint8_t flags = s_SpuMemory.samplemem[addr + in_bytes - 16 + 1];
		if (flags & 0x01)
			*loops = (flags & 0x02) ? 1 : 0;
	}
	return in_bytes;
}

/** @brief Set the voice's decode window: the walk from its start address, widened by the walk from its repeat register when the sample loops and the repeat address lies outside it.
 * @param v The voice. */
static void SPUAL_Voice_SetWindow(SPUALVoice* v)
{
	int loops = 0;
	int in_bytes = SPUAL_WalkLength(v->attr.addr, &loops);
	uint32_t lo = v->attr.addr;
	uint32_t hi = v->attr.addr + (uint32_t)in_bytes;
	uint32_t repeat = v->attr.loop_addr;
	if (loops && repeat < SPU_REALMEMSIZE && (repeat < lo || repeat >= hi))
	{
		int l2;
		int n2 = SPUAL_WalkLength(repeat, &l2);
		if (repeat < lo) lo = repeat;
		if (repeat + (uint32_t)n2 > hi) hi = repeat + (uint32_t)n2;
	}
	v->decode_lo = lo;
	v->decode_hi = hi;
}

// ─── Sample override pool and ring-out tails ───────────────────────

/* Sample override: a host callback consulted at key-on in place of the
 * SPU-RAM sample's sound. It sits strictly below the voice's register
 * mirror: the head, the ADSR and the key-status report keep running on the
 * stock addr/pitch, so only the audible PCM changes. The PCM is copied into
 * a pool entry named by a serial, so a restored voice state finds its PCM
 * while the entry lives; a state whose entry was evicted plays the stock
 * sample. */
static PsyX_SPUAL_SampleOverrideFn s_sampleOverride = NULL;

extern "C" void PsyX_SPUAL_SetSampleOverride(PsyX_SPUAL_SampleOverrideFn fn)
{
	s_sampleOverride = fn;
}

#define SPUAL_OV_POOL 48
typedef struct { uint32_t serial; short* pcm; int count; unsigned int rate; } SPUALOverridePCM;
static SPUALOverridePCM s_ovPool[SPUAL_OV_POOL];
static uint32_t s_ovSerial = 0;

/* Ring-out tails. A replacement longer than the stock sample must not
 * change when the game learns the sound ended (that tick is game state):
 * when the head leaves the stock END block the remaining override PCM moves
 * to a tail slot that plays at the voice's volume and level of that moment,
 * and the voice is free for the game's next sound. Audible only: tails are
 * not part of the saved state and do not advance while the host speculates. */
#define SPUAL_ORPHANS 8
typedef struct { uint32_t serial; int64_t pos; uint32_t step; int32_t gain[2]; } SPUALOrphan;
static SPUALOrphan s_orphans[SPUAL_ORPHANS];
static unsigned s_orphanNext = 0;

static const SPUALOverridePCM* SPUAL_Override_Find(uint32_t serial)
{
	if (!serial) return NULL;
	for (int i = 0; i < SPUAL_OV_POOL; i++)
		if (s_ovPool[i].serial == serial && s_ovPool[i].pcm)
			return &s_ovPool[i];
	return NULL;
}

/** @brief Whether a voice or a tail plays the pool entry `serial`. */
static int SPUAL_Override_InUse(uint32_t serial)
{
	for (int i = 0; i < s_spuVoiceCount; i++)
		if (g_SpuVoices[i].ov_serial == serial) return 1;
	for (int i = 0; i < SPUAL_ORPHANS; i++)
		if (s_orphans[i].serial == serial) return 1;
	return 0;
}

/** @brief Copy override PCM into the pool, evicting the oldest entry nothing plays.
 * @return The new entry's serial, 0 when no entry is free or the copy failed. */
static uint32_t SPUAL_Override_Store(const short* pcm, int count, unsigned int rate)
{
	int pick = -1;
	uint32_t oldest = 0xFFFFFFFFu;
	for (int i = 0; i < SPUAL_OV_POOL; i++)
	{
		if (!s_ovPool[i].pcm) { pick = i; break; }
		if (!SPUAL_Override_InUse(s_ovPool[i].serial) && s_ovPool[i].serial < oldest)
		{
			oldest = s_ovPool[i].serial;
			pick = i;
		}
	}
	if (pick < 0) return 0;
	short* buf = (short*)realloc(s_ovPool[pick].pcm, (size_t)count * sizeof(short));
	if (!buf) return 0;
	memcpy(buf, pcm, (size_t)count * sizeof(short));
	s_ovPool[pick].pcm = buf;
	s_ovPool[pick].count = count;
	s_ovPool[pick].rate = rate;
	s_ovPool[pick].serial = ++s_ovSerial;
	return s_ovPool[pick].serial;
}

/** @brief The override step per output sample in 1/65536 samples of the override PCM: the file's rate over 44100, times pitch/1000h unless flat. */
static uint32_t SPUAL_Override_Step(const SPUALVoice* v, const SPUALOverridePCM* p)
{
	uint64_t num = (uint64_t)p->rate << 16;
	if (!v->ov_flat)
		num = (num * v->attr.pitch) >> 12;
	return (uint32_t)(num / 44100u);
}

/** @brief The voice's override loop window: the window the file carries, else the whole PCM; length 0 when the voice does not loop.
 * @param v The voice.
 * @param p Its override PCM.
 * @param ls Receives the window's first sample.
 * @param ll Receives the window's length in samples. */
static void SPUAL_Override_LoopWindow(const SPUALVoice* v, const SPUALOverridePCM* p, int* ls, int* ll)
{
	*ls = 0;
	*ll = v->ov_loops ? p->count : 0;
	if (v->ov_loops && v->ov_loop_len > 0 && v->ov_loop_start >= 0 && v->ov_loop_start + v->ov_loop_len <= p->count)
	{
		*ls = v->ov_loop_start;
		*ll = v->ov_loop_len;
	}
}

/** @brief Override PCM sample `j` of the played sequence: an index at or past a loop window's end folds back into the window; 0 outside the PCM.
 * @param p The override PCM.
 * @param j Sample index in the played sequence (the PCM up to the window's end, then the window repeated).
 * @param ls Loop window start.
 * @param ll Loop window length, 0 for no loop.
 * @return The sample. */
static int32_t SPUAL_Override_Sample(const SPUALOverridePCM* p, int64_t j, int ls, int ll)
{
	if (ll > 0 && j >= (int64_t)ls + ll)
		j = ls + (j - ls) % ll;
	if (j < 0 || j >= p->count) return 0;
	return p->pcm[j];
}

/** @brief Override PCM at a 1/65536 position in the played sequence, interpolated by the SPU's 4-point gaussian; 0 past the end.
 *
 * The position's integer part is the sample the kernel sits on at
 * fraction 0 (its `older` tap) and fraction bits 8-15 are the
 * interpolation index, so the output has the timing of straight-line
 * interpolation between that sample and the next. Every tap reads the
 * played sequence (SPUAL_Override_Sample), so across a loop seam the taps
 * are the window's last samples followed by its first.
 * @param p The override PCM.
 * @param pos Position in 1/65536 samples.
 * @param ls Loop window start.
 * @param ll Loop window length, 0 for no loop.
 * @return The interpolated sample. */
static int32_t SPUAL_Override_At(const SPUALOverridePCM* p, int64_t pos, int ls, int ll)
{
	const int64_t idx = pos >> 16;
	if (idx < 0 || (ll <= 0 && idx >= p->count)) return 0;
	return SPUAL_Gauss4((int)((pos >> 8) & 0xFF), SPUAL_Override_Sample(p, idx - 1, ls, ll),
	                    SPUAL_Override_Sample(p, idx, ls, ll), SPUAL_Override_Sample(p, idx + 1, ls, ll),
	                    SPUAL_Override_Sample(p, idx + 2, ls, ll));
}

/** @brief Bound a looping override position below the loop window's end plus one window length.
 *
 * The position counts samples of the played sequence. Subtracting whole
 * window lengths only above [ls + ll, ls + 2*ll) keeps the position finite
 * while the sample before it stays a sample of the window, so the oldest
 * tap after a wrap reads the window's end.
 * @param v The voice.
 * @param p Its override PCM. */
static void SPUAL_Override_Wrap(SPUALVoice* v, const SPUALOverridePCM* p)
{
	if (!v->ov_loops) return;
	int ls, ll;
	SPUAL_Override_LoopWindow(v, p, &ls, &ll);
	if (ll <= 0) return;
	const int64_t lim = ((int64_t)ls + 2 * (int64_t)ll) << 16;
	while (v->ov_pos >= lim)
		v->ov_pos -= (int64_t)ll << 16;
}

extern "C" void PsyX_SPUAL_StopOrphans(void)
{
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	memset(s_orphans, 0, sizeof(s_orphans));
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
}

/** @brief Hand the voice's override PCM, from its current position, to a tail slot at the given gains. */
static void SPUAL_Orphan_Start(SPUALVoice* v, const SPUALOverridePCM* p, int32_t gl, int32_t gr)
{
	int pick = -1;
	for (int i = 0; i < SPUAL_ORPHANS; i++)
		if (!s_orphans[i].serial) { pick = i; break; }
	if (pick < 0) pick = (int)(s_orphanNext++ % SPUAL_ORPHANS);
	s_orphans[pick].serial = v->ov_serial;
	s_orphans[pick].pos = v->ov_pos;
	s_orphans[pick].step = SPUAL_Override_Step(v, p);
	s_orphans[pick].gain[0] = gl;
	s_orphans[pick].gain[1] = gr;
}

// ─── Voice key on / off ────────────────────────────────────────────

static uint32_t s_pendingOverride[24];   // override serial chosen at the key-on write
static int s_pendingRingsOut[24], s_pendingFlat[24], s_pendingLoops[24];
static int s_pendingLoopStart[24], s_pendingLoopLen[24];

/** @brief Apply a latched key-on: restart the envelope in attack from 0 and the head at the start address.
 *
 * Runs at the first output-sample boundary after the key-on write (psx-spx,
 * SPU Voice Flags: KON starts the ADSR from 0 and copies the start address
 * to the current address, in the register's 8-byte units; the SPU samples
 * the register once per 44.1 kHz sample, so a write takes effect after the
 * sample being mixed). ENDX
 * clears; the decoder history and the interpolation samples start at 0.
 * @param v The voice. */
static void SPUAL_Voice_KeyOn(SPUALVoice* v)
{
	const int vi = (int)(v - g_SpuVoices);
	v->key_on_pending = 0;
	SPUAL_Voice_EnvKeyOn(v);
	v->cur_addr = v->attr.addr & SPU_ADDR_MASK & ~7u;
	v->counter = 0;
	v->consumed_dec_fp = 0;
	v->endx = 0;
	v->stock_ended = 0;
	v->adpcm_old = v->adpcm_older = 0;
	memset(v->decoded, 0, sizeof(v->decoded));
	SPUAL_Voice_EnterBlock(v);
	SPUAL_Voice_SetWindow(v);
	v->ov_serial = s_pendingOverride[vi];
	v->ov_rings_out = s_pendingRingsOut[vi];
	v->ov_flat = s_pendingFlat[vi];
	v->ov_loops = s_pendingLoops[vi];
	v->ov_loop_start = s_pendingLoopStart[vi];
	v->ov_loop_len = s_pendingLoopLen[vi];
	v->ov_pos = 0;
	s_pendingOverride[vi] = 0;
}

/** @brief Consult the sample override for a key-on write of voice `vi` at its current start address, latching its answer for the key-on.
 *
 * The callback receives the stock sample's length (28 samples per block
 * from the start address to the first END block) and whether that block
 * repeats. The returned PCM is copied to the pool before `done` is called.
 * A replacement whose wall duration at its rate exceeds the stock sample's
 * rings out on a tail when the stock sample ends.
 * @param vi Voice index. */
static void SPUAL_Override_Consult(int vi)
{
	SPUALVoice* v = &g_SpuVoices[vi];
	s_pendingOverride[vi] = 0;
	if (!s_sampleOverride) return;
	const uint32_t addr = v->attr.addr;
	int avail = SPU_REALMEMSIZE - (int)addr;
	if (avail <= 0) return;
	const int in_bytes = SPUAL_SampleByteLength(addr, avail);
	const int count = (in_bytes / 16) * 28;
	if (count == 0) return;
	const uint8_t last = s_SpuMemory.samplemem[addr + in_bytes - 16 + 1];
	const int loops = (last & 0x01) && (last & 0x02);
	PsyX_SPUAL_SampleOverride ov;
	memset(&ov, 0, sizeof ov);
	if (!s_sampleOverride(vi, addr, count, loops, &ov) || !ov.pcm || ov.count <= 0 || ov.rate <= 0)
		return;
	const long long stock_wall = ((long long)count * ov.rate + 44099) / 44100;
	ov.rings_out = (!loops && ov.count > stock_wall) ? 1 : 0;
	s_pendingOverride[vi] = SPUAL_Override_Store(ov.pcm, ov.count, ov.rate);
	s_pendingRingsOut[vi] = ov.rings_out;
	s_pendingFlat[vi] = ov.flat ? 1 : 0;
	s_pendingLoops[vi] = loops;
	s_pendingLoopStart[vi] = ov.loop_start;
	s_pendingLoopLen[vi] = ov.loop_len;
	if (ov.done) ov.done(&ov);
}

// ─── Noise and reverb ──────────────────────────────────────────────

/** @brief Run the noise generator one 44.1 kHz cycle (psx-spx "SPU Noise Generator").
 *
 * Timer -= step (4..7); parity = level bits 15^12^11^10^1; on Timer < 0 the
 * level shifts left taking the parity bit and the timer reloads with
 * 20000h SHR shift, twice when needed. */
static void SPUAL_Noise_Tick(void)
{
	s_common.noise_timer -= 4 + s_common.noise_step;
	const uint16_t lv = (uint16_t)s_common.noise_level;
	const int parity = ((lv >> 15) ^ (lv >> 12) ^ (lv >> 11) ^ (lv >> 10) ^ 1) & 1;
	if (s_common.noise_timer < 0)
	{
		s_common.noise_level = (int16_t)(uint16_t)((lv << 1) | parity);
		s_common.noise_timer += 0x20000 >> s_common.noise_shift;
		if (s_common.noise_timer < 0)
			s_common.noise_timer += 0x20000 >> s_common.noise_shift;
	}
}

static unsigned long long s_reverbTicks = 0;   // 22.05 kHz reverb cycles run
/* Engagement of the features no thunked libspu call sets by default:
 * voice samples rendered from the noise generator, voice samples whose
 * pitch step pitch modulation scaled, samples in which a volume sweep ran
 * (voice or main), samples a voice fed the reverb input. */
static unsigned long long s_featNoise = 0, s_featPmon = 0, s_featSweep = 0, s_featReverbIn = 0;

/** @brief Byte address of a reverb buffer word: BufferAddress plus a register offset (8-byte units) plus `bytes`, wrapped within ESA..7FFFEh. */
static uint32_t SPUAL_Reverb_Addr(uint32_t reg, int bytes)
{
	const int64_t esa = s_common.rev_esa;
	const int64_t size = (int64_t)SPU_REALMEMSIZE - esa;
	if (size <= 0) return (uint32_t)esa & ~1u;
	int64_t a = (int64_t)s_common.rev_addr + (int64_t)reg * 8 + bytes - esa;
	a %= size;
	if (a < 0) a += size;
	return (uint32_t)(esa + a) & ~1u;
}

static int16_t SPUAL_Reverb_Read(uint32_t reg, int bytes)
{
	const uint32_t a = SPUAL_Reverb_Addr(reg, bytes);
	return (int16_t)(s_SpuMemory.samplemem[a] | (s_SpuMemory.samplemem[a + 1] << 8));
}

static void SPUAL_Reverb_Write(uint32_t reg, int32_t value)
{
	if (!s_common.reverb_master) return;
	const uint32_t a = SPUAL_Reverb_Addr(reg, 0);
	const int16_t v = (int16_t)SPUAL_Clamp16(value);
	s_SpuMemory.samplemem[a] = (u_char)(v & 0xFF);
	s_SpuMemory.samplemem[a + 1] = (u_char)((uint16_t)v >> 8);
}

static inline int32_t SPUAL_Mul(int32_t a, int32_t b)
{
	return (a * b) >> 15;
}

/** @brief One 22.05 kHz reverb cycle on the resampled inputs, returning the outputs before upsampling (psx-spx "SPU Reverb Formula").
 *
 * Same-side and different-side reflections, the four combs, two all-pass
 * filters, then the EVOL output volumes; intermediates saturate to 16 bits
 * and memory writes are skipped while the reverb master enable is clear
 * (the reads still run). Left and right are computed in the same cycle,
 * not on alternate 44.1 kHz cycles as the hardware does. BufferAddress
 * then steps by 2 and wraps to ESA.
 * @param lin Resampled left input.
 * @param rin Resampled right input.
 * @param lout Left output.
 * @param rout Right output. */
static void SPUAL_Reverb_Cycle(int32_t lin, int32_t rin, int32_t* lout, int32_t* rout)
{
	const uint16_t* r = s_common.rev_regs;
	const int32_t dAPF1 = r[0], dAPF2 = r[1];
	const int32_t vIIR = (int16_t)r[2], vCOMB1 = (int16_t)r[3], vCOMB2 = (int16_t)r[4];
	const int32_t vCOMB3 = (int16_t)r[5], vCOMB4 = (int16_t)r[6], vWALL = (int16_t)r[7];
	const int32_t vAPF1 = (int16_t)r[8], vAPF2 = (int16_t)r[9];
	const uint32_t mLSAME = r[10], mRSAME = r[11], mLCOMB1 = r[12], mRCOMB1 = r[13];
	const uint32_t mLCOMB2 = r[14], mRCOMB2 = r[15], dLSAME = r[16], dRSAME = r[17];
	const uint32_t mLDIFF = r[18], mRDIFF = r[19], mLCOMB3 = r[20], mRCOMB3 = r[21];
	const uint32_t mLCOMB4 = r[22], mRCOMB4 = r[23], dLDIFF = r[24], dRDIFF = r[25];
	const uint32_t mLAPF1 = r[26], mRAPF1 = r[27], mLAPF2 = r[28], mRAPF2 = r[29];
	const int32_t vLIN = (int16_t)r[30], vRIN = (int16_t)r[31];

	const int32_t Lin = SPUAL_Clamp16(SPUAL_Mul(vLIN, lin));
	const int32_t Rin = SPUAL_Clamp16(SPUAL_Mul(vRIN, rin));

	if (s_common.reverb_master)
	{
		int32_t p;
		p = SPUAL_Reverb_Read(mLSAME, -2);
		SPUAL_Reverb_Write(mLSAME, SPUAL_Mul(SPUAL_Clamp16(Lin + SPUAL_Mul(SPUAL_Reverb_Read(dLSAME, 0), vWALL) - p), vIIR) + p);
		p = SPUAL_Reverb_Read(mRSAME, -2);
		SPUAL_Reverb_Write(mRSAME, SPUAL_Mul(SPUAL_Clamp16(Rin + SPUAL_Mul(SPUAL_Reverb_Read(dRSAME, 0), vWALL) - p), vIIR) + p);
		p = SPUAL_Reverb_Read(mLDIFF, -2);
		SPUAL_Reverb_Write(mLDIFF, SPUAL_Mul(SPUAL_Clamp16(Lin + SPUAL_Mul(SPUAL_Reverb_Read(dRDIFF, 0), vWALL) - p), vIIR) + p);
		p = SPUAL_Reverb_Read(mRDIFF, -2);
		SPUAL_Reverb_Write(mRDIFF, SPUAL_Mul(SPUAL_Clamp16(Rin + SPUAL_Mul(SPUAL_Reverb_Read(dLDIFF, 0), vWALL) - p), vIIR) + p);
	}

	int32_t L = SPUAL_Clamp16(SPUAL_Mul(vCOMB1, SPUAL_Reverb_Read(mLCOMB1, 0)) + SPUAL_Mul(vCOMB2, SPUAL_Reverb_Read(mLCOMB2, 0)) +
	                          SPUAL_Mul(vCOMB3, SPUAL_Reverb_Read(mLCOMB3, 0)) + SPUAL_Mul(vCOMB4, SPUAL_Reverb_Read(mLCOMB4, 0)));
	int32_t R = SPUAL_Clamp16(SPUAL_Mul(vCOMB1, SPUAL_Reverb_Read(mRCOMB1, 0)) + SPUAL_Mul(vCOMB2, SPUAL_Reverb_Read(mRCOMB2, 0)) +
	                          SPUAL_Mul(vCOMB3, SPUAL_Reverb_Read(mRCOMB3, 0)) + SPUAL_Mul(vCOMB4, SPUAL_Reverb_Read(mRCOMB4, 0)));

	int32_t t;
	t = SPUAL_Reverb_Read(mLAPF1 - dAPF1, 0);
	L = SPUAL_Clamp16(L - SPUAL_Mul(vAPF1, t));
	SPUAL_Reverb_Write(mLAPF1, L);
	L = SPUAL_Clamp16(SPUAL_Mul(L, vAPF1) + t);
	t = SPUAL_Reverb_Read(mRAPF1 - dAPF1, 0);
	R = SPUAL_Clamp16(R - SPUAL_Mul(vAPF1, t));
	SPUAL_Reverb_Write(mRAPF1, R);
	R = SPUAL_Clamp16(SPUAL_Mul(R, vAPF1) + t);

	t = SPUAL_Reverb_Read(mLAPF2 - dAPF2, 0);
	L = SPUAL_Clamp16(L - SPUAL_Mul(vAPF2, t));
	SPUAL_Reverb_Write(mLAPF2, L);
	L = SPUAL_Clamp16(SPUAL_Mul(L, vAPF2) + t);
	t = SPUAL_Reverb_Read(mRAPF2 - dAPF2, 0);
	R = SPUAL_Clamp16(R - SPUAL_Mul(vAPF2, t));
	SPUAL_Reverb_Write(mRAPF2, R);
	R = SPUAL_Clamp16(SPUAL_Mul(R, vAPF2) + t);

	*lout = SPUAL_Clamp16(SPUAL_Mul(L, s_common.rev_evol[0]));
	*rout = SPUAL_Clamp16(SPUAL_Mul(R, s_common.rev_evol[1]));

	uint32_t next = (s_common.rev_addr + 2) & 0x7FFFE;
	s_common.rev_addr = next < s_common.rev_esa ? s_common.rev_esa : next;
	s_reverbTicks++;
}

/** @brief The 39-tap reverb resampling FIR over a 64-entry history ending at `pos`, SAR 15. */
static int32_t SPUAL_Reverb_Fir(const int16_t* hist, uint32_t pos)
{
	int32_t acc = 0;
	for (int k = 0; k < 39; k++)
		acc += (int32_t)kReverbFir[k] * hist[(pos - (uint32_t)k) & 63];
	return acc >> 15;
}

/** @brief Feed one 44.1 kHz sample of reverb input and return one 44.1 kHz sample of reverb output.
 *
 * psx-spx "Reverb Buffer Resampling": input and output pass the 39-tap
 * FIR; the reverb cycle runs on every second sample at 22.05 kHz on the
 * filtered input, and its output is zero-stuffed back to 44.1 kHz and
 * filtered with twice the gain (half the taps meet zeros). The unit runs
 * only while the reverb master enable is set or an output volume is
 * nonzero (psx-spx: reads continue with the master enable clear).
 * @param inl Left input (the EON voices' and, if enabled, CD's sum).
 * @param inr Right input.
 * @param outl Left output.
 * @param outr Right output. */
static void SPUAL_Reverb_Sample(int32_t inl, int32_t inr, int32_t* outl, int32_t* outr)
{
	*outl = *outr = 0;
	if (!s_common.reverb_master && !s_common.rev_evol[0] && !s_common.rev_evol[1])
		return;
	const uint32_t pos = ++s_common.rev_pos;
	s_common.rev_in[0][pos & 63] = (int16_t)SPUAL_Clamp16(inl);
	s_common.rev_in[1][pos & 63] = (int16_t)SPUAL_Clamp16(inr);
	int32_t wl = 0, wr = 0;
	if (pos & 1)
		SPUAL_Reverb_Cycle(SPUAL_Reverb_Fir(s_common.rev_in[0], pos), SPUAL_Reverb_Fir(s_common.rev_in[1], pos), &wl, &wr);
	s_common.rev_out[0][pos & 63] = (int16_t)wl;
	s_common.rev_out[1][pos & 63] = (int16_t)wr;
	*outl = SPUAL_Clamp16(SPUAL_Reverb_Fir(s_common.rev_out[0], pos) * 2);
	*outr = SPUAL_Clamp16(SPUAL_Reverb_Fir(s_common.rev_out[1], pos) * 2);
}

// ─── CD audio input port ───────────────────────────────────────────

/* The SPU's CD audio input: stereo frames at 44.1 kHz the CD decoder hands
 * over (XA-ADPCM after its zigzag interpolation), consumed one frame per
 * output sample and mixed while the input is enabled. Host data, not saved
 * state: frames a speculation consumes return to the input when it is
 * discarded (PsyX_SPUAL_Speculate). */
/* Six stereo 37800 Hz XA sectors (2352 output frames each) beyond the
 * room the XA pump requires before decoding a sector (9424 frames, the
 * largest sector output). */
#define SPUAL_CD_FRAMES (6 * 2352 + 9424)
static int16_t  s_cdRing[SPUAL_CD_FRAMES * 2];
static uint32_t s_cdHead = 0, s_cdTail = 0, s_cdCount = 0;
static float    s_cdGain = 1.0f;
static unsigned long long s_cdConsumed = 0, s_cdStarved = 0;

static uint32_t s_cdSpecRead = 0;   /* frames read while speculating */
static uint32_t s_cdClears = 0;     /* PsyX_SPUAL_CDInputClear calls */

extern "C" int PsyX_SPUAL_CDInputSpace(void)
{
	/* Frames read while speculating still hold their slots: a discarded
	 * speculation rewinds the read side over them. */
	return SPUAL_CD_FRAMES - (int)s_cdCount - (int)s_cdSpecRead;
}

/** @brief Return the frames pushed to the CD input and not yet consumed by the render: the input's lead over the render position. */
extern "C" int PsyX_SPUAL_CDInputPending(void)
{
	return (int)s_cdCount;
}

extern "C" int PsyX_SPUAL_CDInputPush(const short* pcm, int frames, int channels)
{
	if (!pcm || frames <= 0 || (channels != 1 && channels != 2)) return 0;
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	int n = 0;
	for (; n < frames && s_cdCount + s_cdSpecRead < SPUAL_CD_FRAMES; n++)
	{
		const short l = pcm[n * channels];
		const short r = channels == 2 ? pcm[n * channels + 1] : l;
		s_cdRing[s_cdHead * 2 + 0] = l;
		s_cdRing[s_cdHead * 2 + 1] = r;
		s_cdHead = (s_cdHead + 1) % SPUAL_CD_FRAMES;
		s_cdCount++;
	}
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
	return n;
}

extern "C" void PsyX_SPUAL_CDInputClear(void)
{
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	s_cdHead = s_cdTail = s_cdCount = 0;
	s_cdSpecRead = 0;
	s_cdClears++;
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
}

extern "C" void PsyX_SPUAL_CDInputSetGain(float gain)
{
	s_cdGain = gain < 0.0f ? 0.0f : gain;
}

extern "C" void PsyX_SPUAL_CDInputStats(unsigned long long* consumed, unsigned long long* starved)
{
	if (consumed) *consumed = s_cdConsumed;
	if (starved) *starved = s_cdStarved;
}

// ─── Mixer ─────────────────────────────────────────────────────────

/* The output device and its context: NULL until the opener publishes them
 * (release order), NULL again after shutdown. */
static std::atomic<ALCdevice*>  g_ALCdevice{ NULL };
static std::atomic<ALCcontext*> g_ALCcontext{ NULL };
int			g_SPUMuted = 0;

static int s_speculating = 0;           // frames go to the speculation buffer

/* Host-side SPU inputs a speculation advances and a discarded speculation
 * rewinds: the CD input's read side (frames read while speculating keep
 * their ring slots, PsyX_SPUAL_CDInputSpace) and the ring-out tails. */
static struct
{
	uint32_t tail, clears;
	unsigned long long consumed, starved;
	int had_data;
	SPUALOrphan orphans[SPUAL_ORPHANS];
	unsigned orphan_next;
} s_specSave;
static int s_cdHadData = 0;

// ─── Host inputs ───────────────────────────────────────────────────

/* Host sound mixed into the render after the SPU main volume: sounds a host
 * adds to the console's output (one-shot clips, a replacement music stream).
 * They advance per output sample in guest time like the SPU, so the device,
 * a recorder and a dump receive one mix. Host data, not saved state: a
 * discarded speculation rewinds them to its start. */
#define SPUAL_HOST_BUFFERS 256
#define SPUAL_HOST_VOICES  8
typedef struct { short* pcm; int frames; int channels; unsigned int rate; } SPUALHostBuffer;
typedef struct { int buf; int64_t pos; uint32_t step; float gain; } SPUALHostVoice;   /* buf 0: idle */
static SPUALHostBuffer s_hostBuf[SPUAL_HOST_BUFFERS];   /* index 0 unused */
static int s_hostBufCount = 1;
static SPUALHostVoice s_hostVoice[SPUAL_HOST_VOICES];
static unsigned s_hostNext = 0;
static unsigned long long s_hostPlays = 0, s_hostFrames = 0;

/* The stream: frames at their own rate in a ring, read through a linear
 * resampler at rate/44100 per output sample. Frames read while speculating
 * keep their slots until the speculation ends. */
#define SPUAL_HSTREAM_FRAMES 65536
static int16_t  s_hsRing[SPUAL_HSTREAM_FRAMES * 2];
static uint32_t s_hsHead = 0, s_hsTail = 0, s_hsCount = 0, s_hsSpecRead = 0, s_hsClears = 0;
static int      s_hsChannels = 2;
static uint32_t s_hsStep = 1u << 16;   /* input frames per output frame, 16.16 */
static uint32_t s_hsFrac = 0;
static int16_t  s_hsPrev[2] = {0, 0};
static float    s_hsGain = 1.0f;
static unsigned long long s_hsFramesOut = 0;

static struct
{
	SPUALHostVoice voice[SPUAL_HOST_VOICES];
	unsigned next;
	uint32_t hs_tail, hs_frac, hs_clears;
	int16_t hs_prev[2];
} s_hostSpec;

extern "C" int PsyX_SPUAL_HostBufferCreate(const short* pcm, int frames, int channels, unsigned int rate)
{
	if (!pcm || frames <= 0 || (channels != 1 && channels != 2) || rate == 0) return 0;
	if (s_hostBufCount >= SPUAL_HOST_BUFFERS) return 0;
	short* copy = (short*)malloc((size_t)frames * (size_t)channels * sizeof(short));
	if (!copy) return 0;
	memcpy(copy, pcm, (size_t)frames * (size_t)channels * sizeof(short));
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	const int id = s_hostBufCount++;
	s_hostBuf[id].pcm = copy;
	s_hostBuf[id].frames = frames;
	s_hostBuf[id].channels = channels;
	s_hostBuf[id].rate = rate;
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
	return id;
}

extern "C" int PsyX_SPUAL_HostPlay(int buffer, float gain, int persist)
{
	if (buffer <= 0 || buffer >= s_hostBufCount || !g_SpuMutex) return -1;
	SDL_LockMutex(g_SpuMutex);
	int pick = -1;
	for (int i = 0; i < SPUAL_HOST_VOICES; i++)
		if (!s_hostVoice[i].buf) { pick = i; break; }
	if (pick < 0) pick = (int)(s_hostNext++ % SPUAL_HOST_VOICES);
	s_hostVoice[pick].buf = buffer;
	s_hostVoice[pick].pos = 0;
	s_hostVoice[pick].step = (uint32_t)(((uint64_t)s_hostBuf[buffer].rate << 16) / 44100u);
	s_hostVoice[pick].gain = gain;
	/* A play the host makes outside the speculated timeline (persist)
	 * survives the speculation's rewind: it is entered in the saved
	 * positions too, starting there. */
	if (persist && s_speculating)
		s_hostSpec.voice[pick] = s_hostVoice[pick];
	s_hostPlays++;
	SDL_UnlockMutex(g_SpuMutex);
	return 0;
}

extern "C" void PsyX_SPUAL_HostStopAll(void)
{
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	for (int i = 0; i < SPUAL_HOST_VOICES; i++) s_hostVoice[i].buf = 0;
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
}

extern "C" void PsyX_SPUAL_HostStreamStart(int channels, unsigned int rate)
{
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	s_hsHead = s_hsTail = s_hsCount = s_hsSpecRead = 0;
	s_hsClears++;
	s_hsChannels = channels == 1 ? 1 : 2;
	s_hsStep = (uint32_t)(((uint64_t)(rate ? rate : 44100u) << 16) / 44100u);
	s_hsFrac = 0;
	s_hsPrev[0] = s_hsPrev[1] = 0;
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
}

extern "C" void PsyX_SPUAL_HostStreamStop(void)
{
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	s_hsHead = s_hsTail = s_hsCount = s_hsSpecRead = 0;
	s_hsClears++;
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
}

extern "C" int PsyX_SPUAL_HostStreamSpace(void)
{
	return SPUAL_HSTREAM_FRAMES - (int)s_hsCount - (int)s_hsSpecRead;
}

extern "C" int PsyX_SPUAL_HostStreamPush(const short* pcm, int frames)
{
	if (!pcm || frames <= 0) return 0;
	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	int n = 0;
	for (; n < frames && s_hsCount + s_hsSpecRead < SPUAL_HSTREAM_FRAMES; n++)
	{
		const short l = pcm[n * s_hsChannels];
		s_hsRing[s_hsHead * 2 + 0] = l;
		s_hsRing[s_hsHead * 2 + 1] = s_hsChannels == 2 ? pcm[n * 2 + 1] : l;
		s_hsHead = (s_hsHead + 1) % SPUAL_HSTREAM_FRAMES;
		s_hsCount++;
	}
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);
	return n;
}

extern "C" void PsyX_SPUAL_HostStreamSetGain(float gain)
{
	s_hsGain = gain < 0.0f ? 0.0f : gain;
}

extern "C" void PsyX_SPUAL_HostStats(unsigned long long* plays, unsigned long long* clip_frames,
                                     unsigned long long* stream_frames)
{
	if (plays) *plays = s_hostPlays;
	if (clip_frames) *clip_frames = s_hostFrames;
	if (stream_frames) *stream_frames = s_hsFramesOut;
}

/** @brief Host clip sample `j` of channel `ch`; 0 outside the clip.
 * @param b The clip buffer.
 * @param j Frame index.
 * @param ch Channel, 0 for a mono clip.
 * @return The sample. */
static int32_t SPUAL_Host_ClipSample(const SPUALHostBuffer* b, int64_t j, int ch)
{
	if (j < 0 || j >= b->frames) return 0;
	return b->pcm[j * b->channels + ch];
}

/** @brief The host inputs' contribution to one output frame: every playing clip at its gain (the SPU's 4-point gaussian at the clip's rate) plus the stream frame, advancing each by one output sample.
 *
 * A clip's position is placed on the kernel as an override position is
 * (SPUAL_Override_At): its integer part is the `older` tap, fraction bits
 * 8-15 the interpolation index.
 * @param l Left sum, added to.
 * @param r Right sum, added to.
 * @param speculating The frame belongs to a speculation (stream reads keep their slots). */
static void SPUAL_Host_Sample(int32_t* l, int32_t* r, int speculating)
{
	for (int i = 0; i < SPUAL_HOST_VOICES; i++)
	{
		SPUALHostVoice* v = &s_hostVoice[i];
		if (!v->buf) continue;
		const SPUALHostBuffer* b = &s_hostBuf[v->buf];
		const int64_t idx = v->pos >> 16;
		if (idx >= b->frames) { v->buf = 0; continue; }
		const int gi = (int)((v->pos >> 8) & 0xFF);
		for (int c = 0; c < 2; c++)
		{
			const int ch = b->channels == 2 ? c : 0;
			const int32_t s = SPUAL_Gauss4(gi, SPUAL_Host_ClipSample(b, idx - 1, ch), SPUAL_Host_ClipSample(b, idx, ch),
			                               SPUAL_Host_ClipSample(b, idx + 1, ch), SPUAL_Host_ClipSample(b, idx + 2, ch));
			*(c ? r : l) += (int32_t)((float)s * v->gain);
		}
		v->pos += v->step;
		s_hostFrames++;
	}
	if (s_hsCount == 0) return;
	const int32_t f = (int32_t)s_hsFrac;
	for (int c = 0; c < 2; c++)
	{
		const int32_t a = s_hsPrev[c];
		const int32_t n = s_hsRing[s_hsTail * 2 + c];
		*(c ? r : l) += (int32_t)((float)(a + (((n - a) * f) >> 16)) * s_hsGain);
	}
	s_hsFramesOut++;
	s_hsFrac += s_hsStep;
	while (s_hsFrac >= (1u << 16) && s_hsCount > 0)
	{
		s_hsFrac -= 1u << 16;
		s_hsPrev[0] = s_hsRing[s_hsTail * 2 + 0];
		s_hsPrev[1] = s_hsRing[s_hsTail * 2 + 1];
		s_hsTail = (s_hsTail + 1) % SPUAL_HSTREAM_FRAMES;
		s_hsCount--;
		if (speculating) s_hsSpecRead++;
	}
}

/** @brief Save the host inputs' read positions at a speculation's start. */
static void SPUAL_Host_SpecBegin(void)
{
	memcpy(s_hostSpec.voice, s_hostVoice, sizeof(s_hostVoice));
	s_hostSpec.next = s_hostNext;
	s_hostSpec.hs_tail = s_hsTail;
	s_hostSpec.hs_frac = s_hsFrac;
	s_hostSpec.hs_clears = s_hsClears;
	s_hostSpec.hs_prev[0] = s_hsPrev[0];
	s_hostSpec.hs_prev[1] = s_hsPrev[1];
	s_hsSpecRead = 0;
}

/** @brief End a speculation: a discarded one rewinds the clips and, unless the stream restarted meanwhile, the stream's read side. */
static void SPUAL_Host_SpecEnd(int commit)
{
	if (!commit)
	{
		memcpy(s_hostVoice, s_hostSpec.voice, sizeof(s_hostVoice));
		s_hostNext = s_hostSpec.next;
		if (s_hsClears == s_hostSpec.hs_clears)
		{
			s_hsTail = s_hostSpec.hs_tail;
			s_hsCount += s_hsSpecRead;
			s_hsFrac = s_hostSpec.hs_frac;
			s_hsPrev[0] = s_hostSpec.hs_prev[0];
			s_hsPrev[1] = s_hostSpec.hs_prev[1];
		}
	}
	s_hsSpecRead = 0;
}

/** @brief Advance a running voice by one output sample: the head by its pitch step, then the envelope; the voice ends with ENVX 0 when the head leaves an END block without REPEAT.
 *
 * psx-spx "Pitch Counter": Step = VxPitch; with PMON set (voice > 0) Step =
 * (SignExpand16(Step) * (VxOUTX(x-1) + 8000h)) SAR 15 AND FFFFh; a step
 * above 3FFFh is 4000h. A voice ending with a ring-out override hands the
 * rest of its PCM to a tail first.
 * @param v The voice; its phase is not Off.
 * @param vi Its index. */
static void SPUAL_Voice_Step(SPUALVoice* v, int vi)
{
	int32_t step = v->attr.pitch & 0xFFFF;
	if (vi > 0 && (s_common.pmon & (1u << vi)))
	{
		const int32_t factor = (int32_t)g_SpuVoices[vi - 1].out + 0x8000;
		step = (int32_t)(int16_t)(uint16_t)step;
		step = (step * factor) >> 15;
		step &= 0xFFFF;
		s_featPmon++;
	}
	if (step > 0x3FFF)
		step = 0x4000;
	v->consumed_dec_fp += step;
	const SPUALOverridePCM* p = SPUAL_Override_Find(v->ov_serial);
	if (p)
	{
		v->ov_pos += SPUAL_Override_Step(v, p);
		SPUAL_Override_Wrap(v, p);
	}
	if (!SPUAL_Voice_Advance(v, (uint32_t)step))
	{
		if (p && v->ov_rings_out)
			SPUAL_Orphan_Start(v, p, ((int32_t)v->vol_cur[0] * v->adsr_volume) >> 15,
			                   ((int32_t)v->vol_cur[1] * v->adsr_volume) >> 15);
		v->adsr_phase = PSYX_SPU_ENV_OFF;
		v->adsr_volume = 0;
		return;
	}
	SPUAL_Voice_EnvTick(v);
}

/** @brief Render one 44.1 kHz stereo frame and advance the SPU by one sample.
 *
 * Per voice (psx-spx): the gaussian-interpolated sample (the noise level
 * with NON set; the override PCM when one plays), times ENVX SAR 15 (the
 * voice's OUTX), times the current left/right volume SAR 15; summed, and
 * into the reverb input for EON voices. Then the head and envelope step, the
 * volume sweeps run, and a latched key-on applies. The CD input frame
 * (times AVOL SAR 15) and the reverb output join the sum, which saturates
 * to 16 bits and takes the main volume. The accumulator width and the
 * saturation points of the voice sum are not documented; the sum is
 * 32-bit and saturates once. The host inputs (PsyX_SPUAL_Host*) add after
 * the main volume, and the frame saturates again.
 * @param out Receives the left and right sample. */
static void SPUAL_RenderSample(int16_t* out)
{
	SPUAL_Noise_Tick();
	int32_t sumL = 0, sumR = 0, revL = 0, revR = 0;
	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		SPUALVoice* v = &g_SpuVoices[i];
		if (v->adsr_phase != PSYX_SPU_ENV_OFF)
		{
			int32_t s;
			const SPUALOverridePCM* p = SPUAL_Override_Find(v->ov_serial);
			if (s_common.non & (1u << i))
			{
				s = s_common.noise_level;
				s_featNoise++;
			}
			else if (p)
			{
				int ls, ll;
				SPUAL_Override_LoopWindow(v, p, &ls, &ll);
				s = SPUAL_Override_At(p, v->ov_pos, ls, ll);
			}
			else
				s = SPUAL_Voice_Gauss(v);
			s = (s * v->adsr_volume) >> 15;
			v->out = (int16_t)s;
			const int32_t l = (s * v->vol_cur[0]) >> 15;
			const int32_t r = (s * v->vol_cur[1]) >> 15;
			sumL += l;
			sumR += r;
			if (v->reverb)
			{
				revL += l;
				revR += r;
				s_featReverbIn++;
			}
			SPUAL_Voice_Step(v, i);
		}
		else
			v->out = 0;
		for (int c = 0; c < 2; c++)
			if (v->vol_sweep_on[c])
			{
				SPUAL_Sweep_Tick(&v->vol_sweep[c], &v->vol_cur[c]);
				s_featSweep++;
			}
		if (v->key_on_pending)
			SPUAL_Voice_KeyOn(v);
	}

	{
		for (int i = 0; i < SPUAL_ORPHANS; i++)
		{
			SPUALOrphan* o = &s_orphans[i];
			const SPUALOverridePCM* p = SPUAL_Override_Find(o->serial);
			if (!p || (o->pos >> 16) >= p->count)
			{
				o->serial = 0;
				continue;
			}
			const int32_t s = SPUAL_Override_At(p, o->pos, 0, 0);
			sumL += (s * o->gain[0]) >> 15;
			sumR += (s * o->gain[1]) >> 15;
			o->pos += o->step;
		}
		/* The CD decoder delivers at the drive's rate whether or not the
		 * input is enabled: a frame is consumed every output sample and
		 * mixed only while SPUCNT bit 0 is set. */
		if (s_cdCount > 0)
		{
			int32_t cl = s_cdRing[s_cdTail * 2 + 0], cr = s_cdRing[s_cdTail * 2 + 1];
			s_cdTail = (s_cdTail + 1) % SPUAL_CD_FRAMES;
			s_cdCount--;
			s_cdConsumed++;
			if (s_speculating)
				s_cdSpecRead++;
			s_cdHadData = 1;
			if (s_common.cd_enable)
			{
				cl = (int32_t)(((cl * s_common.cd_vol[0]) >> 15) * s_cdGain);
				cr = (int32_t)(((cr * s_common.cd_vol[1]) >> 15) * s_cdGain);
				sumL += cl;
				sumR += cr;
				if (s_common.cd_reverb)
				{
					revL += cl;
					revR += cr;
				}
			}
		}
		else if (s_cdHadData)
		{
			s_cdHadData = 0;
			s_cdStarved++;
		}
	}

	int32_t wl, wr;
	SPUAL_Reverb_Sample(revL, revR, &wl, &wr);
	sumL += wl;
	sumR += wr;

	int32_t hl = 0, hr = 0;
	SPUAL_Host_Sample(&hl, &hr, s_speculating);
	out[0] = (int16_t)SPUAL_Clamp16(SPUAL_Clamp16((SPUAL_Clamp16(sumL) * s_common.mvol_cur[0]) >> 15) + hl);
	out[1] = (int16_t)SPUAL_Clamp16(SPUAL_Clamp16((SPUAL_Clamp16(sumR) * s_common.mvol_cur[1]) >> 15) + hr);
	for (int c = 0; c < 2; c++)
		if (s_common.mvol_sweep_on[c])
		{
			SPUAL_Sweep_Tick(&s_common.mvol_sweep[c], &s_common.mvol_cur[c]);
			s_featSweep++;
		}
}

// ─── Output sinks: capture ring, speculation buffer, device feed ───

/* Capture ring (stereo s16 @ 44100) a recorder or a dump drains. Indices
 * and counts are in stereo frames. */
#define SPUAL_CAP_FRAMES (44100)        /* ~1 s of slack */
static int16_t   s_capRing[SPUAL_CAP_FRAMES * 2];
static int       s_capHead = 0, s_capTail = 0, s_capCount = 0;
static SDL_Mutex* s_capMutex = NULL;
static unsigned long long s_capProduced = 0, s_capDropped = 0;
static int s_capEnabled = 0;

static int16_t* s_specBuf = NULL;       // frames rendered while speculating
static int s_specCount = 0, s_specCap = 0;

/** @brief Hand rendered frames to the capture ring (when enabled) and the device feed; a muted SPU hands silence. */
static void SPUAL_Dispatch(int16_t* frames, int n)
{
	if (n <= 0) return;
	if (g_SPUMuted)
		memset(frames, 0, (size_t)n * 2 * sizeof(int16_t));
	if (s_capEnabled && s_capMutex)
	{
		SDL_LockMutex(s_capMutex);
		for (int f = 0; f < n; f++)
		{
			if (s_capCount >= SPUAL_CAP_FRAMES)
			{
				/* Ring full (consumer behind): drop the oldest. */
				s_capTail = (s_capTail + 1) % SPUAL_CAP_FRAMES;
				s_capCount--;
				s_capDropped++;
			}
			s_capRing[s_capHead * 2 + 0] = frames[f * 2 + 0];
			s_capRing[s_capHead * 2 + 1] = frames[f * 2 + 1];
			s_capHead = (s_capHead + 1) % SPUAL_CAP_FRAMES;
			s_capCount++;
			s_capProduced++;
		}
		SDL_UnlockMutex(s_capMutex);
	}
	PsyX_SPUFeed_Push(frames, n);
}

/** @brief Render `samples` output samples (44.1 kHz): every voice's head, envelope and sound, the CD input, reverb and main volume.
 *
 * The frames go to the capture ring and the device feed, or to the
 * speculation buffer while the host speculates (PsyX_SPUAL_Speculate).
 * @param samples Output samples to run. */
void PsyX_SPUAL_TickEnvelope(int samples)
{
	if (samples <= 0 || !g_SpuMutex) return;
	int16_t chunk[1024 * 2];
	SDL_LockMutex(g_SpuMutex);
	while (samples > 0)
	{
		const int n = samples > 1024 ? 1024 : samples;
		for (int s = 0; s < n; s++)
			SPUAL_RenderSample(chunk + s * 2);
		if (s_speculating)
		{
			if (s_specCount + n > s_specCap)
			{
				const int cap = (s_specCount + n) * 2;
				int16_t* grown = (int16_t*)realloc(s_specBuf, (size_t)cap * 2 * sizeof(int16_t));
				if (grown) { s_specBuf = grown; s_specCap = cap; }
			}
			if (s_specCount + n <= s_specCap)
			{
				memcpy(s_specBuf + s_specCount * 2, chunk, (size_t)n * 2 * sizeof(int16_t));
				s_specCount += n;
			}
		}
		else
			SPUAL_Dispatch(chunk, n);
		samples -= n;
	}
	SDL_UnlockMutex(g_SpuMutex);
	if (!s_speculating)
		PsyX_SPUFeed_Pump();
}

extern "C" void PsyX_SPUAL_Speculate(int on, int commit)
{
	if (!g_SpuMutex) { s_speculating = on ? 1 : 0; return; }
	SDL_LockMutex(g_SpuMutex);
	if (on)
	{
		s_speculating = 1;
		s_specCount = 0;
		s_specSave.tail = s_cdTail;
		s_specSave.clears = s_cdClears;
		s_cdSpecRead = 0;
		s_specSave.consumed = s_cdConsumed;
		s_specSave.starved = s_cdStarved;
		s_specSave.had_data = s_cdHadData;
		memcpy(s_specSave.orphans, s_orphans, sizeof(s_orphans));
		s_specSave.orphan_next = s_orphanNext;
		SPUAL_Host_SpecBegin();
	}
	else if (s_speculating)
	{
		s_speculating = 0;
		if (commit)
			SPUAL_Dispatch(s_specBuf, s_specCount);
		else
		{
			if (s_cdClears == s_specSave.clears)
			{
				s_cdTail = s_specSave.tail;
				s_cdCount += s_cdSpecRead;
				s_cdConsumed = s_specSave.consumed;
				s_cdStarved = s_specSave.starved;
				s_cdHadData = s_specSave.had_data;
			}
			memcpy(s_orphans, s_specSave.orphans, sizeof(s_orphans));
			s_orphanNext = s_specSave.orphan_next;
		}
		SPUAL_Host_SpecEnd(commit);
		s_cdSpecRead = 0;
		s_specCount = 0;
	}
	SDL_UnlockMutex(g_SpuMutex);
}

extern "C" int PsyX_SPUAL_Speculating(void)
{
	return s_speculating;
}

extern "C" void PsyX_SPUAL_SetCapture(int on)
{
	if (!s_capMutex) s_capMutex = SDL_CreateMutex();
	SDL_LockMutex(s_capMutex);
	s_capEnabled = on ? 1 : 0;
	s_capHead = s_capTail = s_capCount = 0;
	SDL_UnlockMutex(s_capMutex);
}

/* Drain up to max_frames mixed stereo s16 frames into `out` (interleaved
 * L,R). Returns the number of stereo frames written; 0 while capture is off. */
extern "C" int PsyX_SPUAL_CaptureDrain(int16_t* out, int max_frames)
{
	if (!s_capEnabled || !s_capMutex || !out || max_frames <= 0)
		return 0;
	int drained = 0;
	SDL_LockMutex(s_capMutex);
	while (drained < max_frames && s_capCount > 0)
	{
		out[drained * 2 + 0] = s_capRing[s_capTail * 2 + 0];
		out[drained * 2 + 1] = s_capRing[s_capTail * 2 + 1];
		s_capTail = (s_capTail + 1) % SPUAL_CAP_FRAMES;
		s_capCount--;
		drained++;
	}
	SDL_UnlockMutex(s_capMutex);
	return drained;
}

/* Zero the ring accounting. The host calls this when it discards the
 * pre-roll backlog at encoder start: frames dropped before the recording
 * begins are expected, and counting them would mask the drops that corrupt
 * a stream. */
extern "C" void PsyX_SPUAL_CaptureResetStats(void)
{
	s_capProduced = 0;
	s_capDropped = 0;
}

extern "C" void PsyX_SPUAL_CaptureStats(unsigned long long* produced,
                                        unsigned long long* dropped)
{
	if (produced) *produced = s_capProduced;
	if (dropped)  *dropped  = s_capDropped;
}

/* 1 while the capture ring is enabled (the host drains it), else 0. */
extern "C" int PsyX_SPUAL_CaptureActive(void)
{
	return s_capEnabled;
}

extern "C" unsigned long long PsyX_SPUAL_ReverbTicks(void)
{
	return s_reverbTicks;
}

extern "C" void PsyX_SPUAL_FeatureStats(unsigned long long* reverb_cycles, unsigned long long* reverb_in,
                                        unsigned long long* noise, unsigned long long* pmon,
                                        unsigned long long* sweep)
{
	if (reverb_cycles) *reverb_cycles = s_reverbTicks;
	if (reverb_in) *reverb_in = s_featReverbIn;
	if (noise) *noise = s_featNoise;
	if (pmon) *pmon = s_featPmon;
	if (sweep) *sweep = s_featSweep;
}

// ─── Device and lifetime ───────────────────────────────────────────

/* The OpenAL device opens on a host thread. alcOpenDevice waits on the
 * audio server's replies (the PulseAudio backend blocks until its server
 * answers or its connect times out, about 30 s for a server that accepts
 * and never replies), and SpuInit runs on the game's thread, so an inline
 * open stalls the guest. Each attempt carries a generation: the opener
 * publishes its device only while s_alGen still holds the generation it
 * started under, deciding under s_alMx, and closes what it opened
 * otherwise. The device feed is the device's only consumer and reaches the
 * OpenAL state only through its open flag, which PsyX_SPUFeed_Open sets
 * under the feed's mutex after the context is current: a consumer either
 * skips output or sees a complete device. */
enum
{
	SPUAL_DEV_IDLE = 0,     // no open started, or shut down
	SPUAL_DEV_OPENING,      // the opener thread is running
	SPUAL_DEV_READY,        // device and context published
	SPUAL_DEV_FAILED        // the open failed; output stays off
};

static SDL_Mutex*  s_alMx = NULL;
static SDL_Thread* s_alThread = NULL;
static int         s_alGen = 0;      // generation of the current attempt, under s_alMx
static std::atomic<int> s_alState{ SPUAL_DEV_IDLE };

/** @brief Create the mutex that orders open attempts against shutdown, once. */
static void SPUAL_DeviceMutexInit(void)
{
	static SDL_InitState once;
	if (SDL_ShouldInit(&once))
	{
		s_alMx = SDL_CreateMutex();
		SDL_SetInitialized(&once, true);
	}
}

/** @brief Enumerate the output devices and open the default one with a 44.1 kHz context, without making it current.
 * @param out_ctx Receives the context, or NULL on failure.
 * @param why Receives a failure description, or NULL on success.
 * @return The device, or NULL on failure (nothing left open). */
static ALCdevice* SPUAL_OpenDefault(ALCcontext** out_ctx, const char** why)
{
	*out_ctx = NULL;
	*why = NULL;
	int numDevices = 0;
	const char* devStrptr = alcGetString(NULL, ALC_DEVICE_SPECIFIER);
	while (devStrptr && *devStrptr)
	{
		eprintinfo("found sound device: %s\n", devStrptr);
		devStrptr += strlen(devStrptr) + 1;
		numDevices++;
	}
	if (numDevices == 0)
	{
		*why = "no sound device";
		return NULL;
	}

	ALCdevice* dev = alcOpenDevice(NULL);
	if (!dev)
	{
		*why = getALCErrorString(alcGetError(NULL));
		return NULL;
	}

	static int al_context_params[] = { ALC_FREQUENCY, 44100, 0 };
	ALCcontext* ctx = alcCreateContext(dev, al_context_params);
	const int alErr = alcGetError(dev);
	if (alErr != AL_NO_ERROR || !ctx)
	{
		*why = getALCErrorString(alErr);
		if (ctx) alcDestroyContext(ctx);
		alcCloseDevice(dev);
		return NULL;
	}
	*out_ctx = ctx;
	return dev;
}

/** @brief Opener thread: open the device, then under s_alMx make it current, open the device feed and publish it, or close it again when shutdown advanced the generation meanwhile.
 *
 * Logs one line with the open's duration and result.
 * @param arg The attempt's generation, cast to a pointer.
 * @return 0. */
static int SDLCALL SPUAL_DeviceOpenThread(void* arg)
{
	const int gen = (int)(intptr_t)arg;
	const Uint64 t0 = SDL_GetTicksNS();
	ALCcontext* ctx = NULL;
	const char* why = NULL;
	ALCdevice* dev = SPUAL_OpenDefault(&ctx, &why);
	const double ms = (double)(SDL_GetTicksNS() - t0) / 1e6;

	SDL_LockMutex(s_alMx);
	if (gen != s_alGen)
	{
		if (dev)
		{
			alcDestroyContext(ctx);
			alcCloseDevice(dev);
		}
		eprintinfo("audio device open: abandoned after %.1f ms (shut down while opening)\n", ms);
		SDL_UnlockMutex(s_alMx);
		return 0;
	}
	if (dev && alcMakeContextCurrent(ctx) == ALC_FALSE)
	{
		why = getALCErrorString(alcGetError(dev));
		alcDestroyContext(ctx);
		alcCloseDevice(dev);
		dev = NULL;
	}
	if (!dev)
	{
		s_alState.store(SPUAL_DEV_FAILED, std::memory_order_release);
		eprinterr("audio device open: FAILED after %.1f ms: %s\n", ms, why);
		SDL_UnlockMutex(s_alMx);
		return 0;
	}
	alListenerf(AL_GAIN, 1.0f);
	alDistanceModel(AL_NONE);
	const int fed = PsyX_SPUFeed_Open();
	g_ALCdevice.store(dev, std::memory_order_release);
	g_ALCcontext.store(ctx, std::memory_order_release);
	s_alState.store(SPUAL_DEV_READY, std::memory_order_release);
	const char* name = alcGetString(dev, ALC_DEVICE_SPECIFIER);
	eprintinfo("audio device open: ok after %.1f ms: %s (feed source %s)\n", ms,
	           name ? name : "?", fed ? "open" : "FAILED");
	SDL_UnlockMutex(s_alMx);
	return 0;
}

/** @brief Start opening the OpenAL output device on a host thread unless an open is running, done or failed; returns at once.
 *
 * Output starts when the open completes; until then, and for good when it
 * fails, the SPU renders and the device feed discards its frames. */
extern "C" void PsyX_SPUAL_OpenDeviceAsync(void)
{
	SPUAL_DeviceMutexInit();
	PsyX_SPUFeed_Prepare();
	SDL_LockMutex(s_alMx);
	if (s_alState.load(std::memory_order_acquire) == SPUAL_DEV_IDLE)
	{
		s_alState.store(SPUAL_DEV_OPENING, std::memory_order_release);
		SDL_Thread* t = SDL_CreateThread(SPUAL_DeviceOpenThread, "psyx-al-open",
		                                 (void*)(intptr_t)s_alGen);
		if (t)
			s_alThread = t;
		else
		{
			s_alState.store(SPUAL_DEV_FAILED, std::memory_order_release);
			eprinterr("audio device open: FAILED: thread: %s\n", SDL_GetError());
		}
	}
	SDL_UnlockMutex(s_alMx);
}

/** @brief Close the output device, or abandon an open still in flight.
 *
 * Advances the generation under s_alMx. A finished opener is joined and
 * its device, context and feed source are released here; an opener still
 * inside alcOpenDevice is detached and closes its own device when the call
 * returns, since joining it would wait on the audio server. */
static void SPUAL_DeviceClose(void)
{
	if (!s_alMx)
		return;
	SDL_LockMutex(s_alMx);
	s_alGen++;
	SDL_Thread* t = s_alThread;
	s_alThread = NULL;
	const int state = s_alState.load(std::memory_order_acquire);
	if (t)
	{
		if (state == SPUAL_DEV_OPENING)
			SDL_DetachThread(t);
		else
			SDL_WaitThread(t, NULL);  // past its last s_alMx section: returns at once
	}
	if (state == SPUAL_DEV_READY)
	{
		PsyX_SPUFeed_Close();
		ALCcontext* ctx = g_ALCcontext.exchange(NULL, std::memory_order_acq_rel);
		ALCdevice* dev = g_ALCdevice.exchange(NULL, std::memory_order_acq_rel);
		alcMakeContextCurrent(NULL);
		alcDestroyContext(ctx);
		alcCloseDevice(dev);
	}
	s_alState.store(SPUAL_DEV_IDLE, std::memory_order_release);
	SDL_UnlockMutex(s_alMx);
}

int PsyX_SPUAL_InitSound()
{
	if (!g_SpuMutex)
		g_SpuMutex = SDL_CreateMutex();
	if (!s_capMutex)
		s_capMutex = SDL_CreateMutex();

	if (!g_spuInit)
	{
		memset(&s_SpuMemory, 0, sizeof(s_SpuMemory));
		memset(g_SpuVoices, 0, sizeof(g_SpuVoices));
		for (int i = 0; i < s_spuVoiceCount; i++)
			g_SpuVoices[i].attr.voice = SPU_VOICECH(i);
		SPUAL_Common_Reset();
	}
	g_spuInit = 1;

	PsyX_XA_Init();

	/* The SPU runs without a device: the render advances the guest-visible
	 * state and serves the capture ring either way. The device carries the
	 * render through one streaming source (PsyX_SPUFeed); the host's own
	 * voices (music override, mod sounds) mix into the render. The open
	 * normally started at PsyX_Initialise; this call starts it for a host
	 * that did not, or after SpuQuit, and never waits on it. */
	PsyX_SPUAL_OpenDeviceAsync();
	return 1;
}

void PsyX_SPUAL_ShutdownSound()
{
	g_spuInit = 0;
	SPUAL_DeviceClose();
}

//--------------------------------------------------------------------------------

int PsyX_SPUAL_Alloc(int size)
{
	int addr = s_spuMallocVal;
	s_spuMallocVal += size;

	if (s_spuMallocVal > SPU_MEMSIZE)
		return -1;

	return addr;
}

int PsyX_SPUAL_InitAlloc(int num, char* top)
{
	s_spuMallocVal = 0;
	return 0;
}

void PsyX_SPUAL_Free(u_int addr)
{
	s_spuMallocVal = 0;
}

u_int PsyX_SPUAL_SetTransferStartAddr(u_int addr)
{
	s_SpuMemory.writeptr = s_SpuMemory.samplemem + addr;

	if (addr > SPU_MEMSIZE)
		return 0;

	if (addr < 0x1010)
		return 0;

	return 1;
}

/** @brief Copy `size` bytes into SPU RAM at the transfer address and advance it past them.
 *
 * The bytes are what every voice reads from the next sample on; no voice
 * moves. Running voices whose decode window the bytes meet have the window
 * re-derived for the instrument.
 * @param addr Source bytes.
 * @param size Byte count.
 * @return size. */
u_int PsyX_SPUAL_Write(u_char* addr, u_int size)
{
	volatile int wptr_ofs = s_SpuMemory.writeptr - s_SpuMemory.samplemem;

	if (wptr_ofs + size > SPU_REALMEMSIZE)
	{
		eprintf("SPU WARNING: SpuWrite exceeded SPU_REALMEMSIZE by %d bytes!\n", wptr_ofs + size - SPU_REALMEMSIZE);
	}
	assert(size > 0 && wptr_ofs + size < SPU_MEMSIZE);

	if (g_SpuMutex) SDL_LockMutex(g_SpuMutex);
	memcpy(s_SpuMemory.writeptr, addr, size);
	/* The transfer address advances past the bytes moved, as the SPU's
	 * does: consecutive writes after one SpuSetTransferStartAddr land one
	 * after another. */
	s_SpuMemory.writeptr += size;
	const uint32_t lo = (uint32_t)wptr_ofs, hi = (uint32_t)wptr_ofs + size;
	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		SPUALVoice* v = &g_SpuVoices[i];
		if (v->adsr_phase == PSYX_SPU_ENV_OFF || v->decode_hi <= v->decode_lo ||
		    hi <= v->decode_lo || lo >= v->decode_hi)
			continue;
		SPUAL_Voice_SetWindow(v);
	}
	if (g_SpuMutex) SDL_UnlockMutex(g_SpuMutex);

	return size;
}

u_int PsyX_SPUAL_Read(u_char* addr, u_int size)
{
	volatile int rptr_ofs = s_SpuMemory.writeptr - s_SpuMemory.samplemem;

	if (rptr_ofs + size > SPU_REALMEMSIZE)
	{
		eprintf("SPU WARNING: SpuRead exceeded SPU_REALMEMSIZE by %d bytes!\n", rptr_ofs + size - SPU_REALMEMSIZE);
	}
	assert(size > 0 && rptr_ofs + size < SPU_MEMSIZE);

	memcpy(addr, s_SpuMemory.writeptr, size);
	s_SpuMemory.writeptr += size;

	return size;
}

extern "C" const u_char* PsyX_SPUAL_MemPtr(unsigned int* size_out)
{
	if (size_out) *size_out = SPU_REALMEMSIZE;
	return s_SpuMemory.samplemem;
}


// ─── Register interface ────────────────────────────────────────────

/** @brief Report one voice's guest head for an instrument.
 *
 * The head is the live block address and pitch counter; `dec` counts the
 * decoder samples stepped since key-on. There is no per-voice device
 * source: al_state is 0 and al_offset -1. Nothing is changed.
 * @param voice Voice index, 0-23.
 * @param out Receives the fields when the voice's envelope runs.
 * @return 1 when the voice's envelope runs or a key-on is pending, else 0. */
extern "C" int PsyX_SPUAL_GetVoiceHead(int voice, PsyX_SPUAL_VoiceHead* out)
{
	if (!g_spuInit || !out || voice < 0 || voice >= s_spuVoiceCount)
		return 0;
	SDL_LockMutex(g_SpuMutex);
	const SPUALVoice* v = &g_SpuVoices[voice];
	const int on = v->adsr_phase != PSYX_SPU_ENV_OFF || v->key_on_pending;
	if (on)
	{
		out->addr = v->attr.addr;
		out->loop_addr = v->attr.loop_addr;
		out->pitch = v->attr.pitch;
		out->decode_lo = v->decode_lo;
		out->decode_hi = v->decode_hi;
		out->dec = (long long)(v->consumed_dec_fp / 4096);
		out->head = 1;
		out->head_block = v->cur_addr;
		out->head_in_block = v->counter >> 12;
		out->key_on_pending = v->key_on_pending;
		out->al_state = 0;
		out->al_offset = -1;
	}
	SDL_UnlockMutex(g_SpuMutex);
	return on;
}

/** @brief Mute or unmute the SPU's output: a muted SPU renders and advances as before and hands silence to the feed and the capture ring.
 * @param on_off 1 mutes.
 * @return The previous state. */
int PsyX_SPUAL_SetMute(int on_off)
{
	int old_state = g_SPUMuted;
	g_SPUMuted = on_off;
	if (on_off)
		PsyX_SPUAL_StopOrphans();
	return old_state;
}

void PsyX_SPUAL_GetVoiceVolume(int vNum, short* volL, short* volR)
{
	if (volL)
		*volL = g_SpuVoices[vNum].attr.volume.left;

	if (volR)
		*volR = g_SpuVoices[vNum].attr.volume.right;
}

void PsyX_SPUAL_GetVoicePitch(int vNum, u_short* pitch)
{
	*pitch = g_SpuVoices[vNum].attr.pitch;
}

/** @brief Pack the ADSR fields of an SpuVoiceAttr (ar/dr/sr/rr/sl and the a/s/r modes, or raw adsr1/adsr2) into the voice's ADSR1/ADSR2 register words.
 * @param voice The voice.
 * @param a The attribute set. */
static void SPUAL_PackADSR(SPUALVoice* voice, const SpuVoiceAttr* a)
{
	if (a->mask & SPU_VOICE_ADSR_ADSR1) voice->adsr1 = a->adsr1;
	if (a->mask & SPU_VOICE_ADSR_ADSR2) voice->adsr2 = a->adsr2;

	// Attack: only the rate is configurable per-field; SPU_VOICE_ADSR_AMODE
	// chooses linear vs exponential.
	if (a->mask & SPU_VOICE_ADSR_AR)
	{
		voice->adsr1 = (uint16_t)((voice->adsr1 & ~(0x7F << 8))
		                    | ((a->ar & 0x7F) << 8));
	}
	if (a->mask & SPU_VOICE_ADSR_AMODE)
	{
		bool exp = (a->a_mode == SPU_VOICE_EXPIncN || a->a_mode == SPU_VOICE_EXPIncR);
		voice->adsr1 = (uint16_t)((voice->adsr1 & ~(1u << 15))
		                    | ((exp ? 1u : 0u) << 15));
	}
	if (a->mask & SPU_VOICE_ADSR_DR)
	{
		voice->adsr1 = (uint16_t)((voice->adsr1 & ~(0xF << 4))
		                    | ((a->dr & 0xF) << 4));
	}
	if (a->mask & SPU_VOICE_ADSR_SL)
	{
		voice->adsr1 = (uint16_t)((voice->adsr1 & ~0xF)
		                    | (a->sl & 0xF));
	}
	if (a->mask & SPU_VOICE_ADSR_SR)
	{
		voice->adsr2 = (uint16_t)((voice->adsr2 & ~(0x7F << 6))
		                    | ((a->sr & 0x7F) << 6));
	}
	if (a->mask & SPU_VOICE_ADSR_SMODE)
	{
		bool dec = (a->s_mode == SPU_VOICE_LINEARDecN || a->s_mode == SPU_VOICE_LINEARDecR ||
		            a->s_mode == SPU_VOICE_EXPDecN    || a->s_mode == SPU_VOICE_EXPDecR);
		bool exp = (a->s_mode == SPU_VOICE_EXPIncN || a->s_mode == SPU_VOICE_EXPIncR ||
		            a->s_mode == SPU_VOICE_EXPDecN || a->s_mode == SPU_VOICE_EXPDecR);
		voice->adsr2 = (uint16_t)((voice->adsr2 & ~((1u << 14) | (1u << 15)))
		                    | ((dec ? 1u : 0u) << 14)
		                    | ((exp ? 1u : 0u) << 15));
	}
	if (a->mask & SPU_VOICE_ADSR_RR)
	{
		voice->adsr2 = (uint16_t)((voice->adsr2 & ~0x1F)
		                    | (a->rr & 0x1F));
	}
	if (a->mask & SPU_VOICE_ADSR_RMODE)
	{
		bool exp = (a->r_mode == SPU_VOICE_EXPDec || a->r_mode == SPU_VOICE_EXPDecR ||
		            a->r_mode == SPU_VOICE_EXPDecN);
		voice->adsr2 = (uint16_t)((voice->adsr2 & ~(1u << 5))
		                    | ((exp ? 1u : 0u) << 5));
	}
}

/** @brief Write the attribute set's fields to the voices it names: ADSR, start address, repeat address (LSAX), volumes and pitch.
 *
 * A repeat-address write to a running voice moves where its head goes at
 * the next END with REPEAT; the decode window is re-derived. Volume fields
 * load the volume registers in the mode the attribute names. NOTE and
 * SAMPLE_NOTE are not modelled.
 * @param psxAttrib The attribute set. */
void PsyX_SPUAL_SetVoiceAttr(SpuVoiceAttr* psxAttrib)
{
	if (!g_spuInit)
		return;

	SDL_LockMutex(g_SpuMutex);

	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		if ((psxAttrib->voice & SPU_VOICECH(i)) == 0)
			continue;

		SPUALVoice* voice = &g_SpuVoices[i];
		SPUAL_PackADSR(voice, psxAttrib);

		if (psxAttrib->mask & SPU_VOICE_WDSA)
			voice->attr.addr = psxAttrib->addr;
		if (psxAttrib->mask & SPU_VOICE_LSAX)
		{
			voice->attr.loop_addr = psxAttrib->loop_addr;
			if (voice->adsr_phase != PSYX_SPU_ENV_OFF)
				SPUAL_Voice_SetWindow(voice);
		}
		if (psxAttrib->mask & SPU_VOICE_VOLL)
		{
			voice->attr.volume.left = psxAttrib->volume.left;
			const int mode = (psxAttrib->mask & SPU_VOICE_VOLMODEL) ? psxAttrib->volmode.left : 0;
			voice->vol_reg[0] = SPUAL_Volume_Register(psxAttrib->volume.left, mode);
			SPUAL_Sweep_Load(voice->vol_reg[0], &voice->vol_cur[0], &voice->vol_sweep_on[0], &voice->vol_sweep[0]);
		}
		if (psxAttrib->mask & SPU_VOICE_VOLR)
		{
			voice->attr.volume.right = psxAttrib->volume.right;
			const int mode = (psxAttrib->mask & SPU_VOICE_VOLMODER) ? psxAttrib->volmode.right : 0;
			voice->vol_reg[1] = SPUAL_Volume_Register(psxAttrib->volume.right, mode);
			SPUAL_Sweep_Load(voice->vol_reg[1], &voice->vol_cur[1], &voice->vol_sweep_on[1], &voice->vol_sweep[1]);
		}
		if (psxAttrib->mask & SPU_VOICE_PITCH)
			voice->attr.pitch = psxAttrib->pitch;
	}
	SDL_UnlockMutex(g_SpuMutex);
}

/** @brief Key the voices of `voice_bit` on or off.
 *
 * A key-on latches until the next output sample (SPUAL_Voice_KeyOn) and,
 * unless the SPU is muted, consults the sample override at the write. A
 * key-off written behind a pending key-on applies the key-on first, then
 * starts the release.
 * @param on_off SPU_ON or SPU_OFF.
 * @param voice_bit Voice mask. */
void PsyX_SPUAL_SetKey(int on_off, u_int voice_bit)
{
	if (!g_spuInit)
		return;

	SDL_LockMutex(g_SpuMutex);
	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		if ((voice_bit & SPU_VOICECH(i)) == 0)
			continue;

		SPUALVoice* voice = &g_SpuVoices[i];
		if (on_off)
		{
			voice->keyed_on = 1;
			voice->key_on_pending = 1;
			if (!g_SPUMuted)
				SPUAL_Override_Consult(i);
			else
				s_pendingOverride[i] = 0;
		}
		else
		{
			if (voice->key_on_pending)
				SPUAL_Voice_KeyOn(voice);
			voice->keyed_on = 0;
			SPUAL_Voice_EnvKeyOff(voice);
		}
	}
	SDL_UnlockMutex(g_SpuMutex);
}

// Map ADSR phase + keyed_on to PSX libspu key-status return code.
// Spyro's spu.c (and many other games) polls this to detect natural
// sample completion and free voice slots; without correct mapping
// the 24-voice pool leaks and subsequent sounds drop.
//   SPU_OFF        = 0  key-off, env-off  (idle / never keyed)
//   SPU_ON         = 1  key-on,  env-on   (playing)
//   SPU_OFF_ENV_ON = 2  key-off, env-on   (release fade in progress)
//   SPU_ON_ENV_OFF = 3  key-on,  env-off  (= SPU_RESET; finished while keyed)
static int SPUAL_VoiceKeyStatus(const SPUALVoice* v)
{
	if (v->key_on_pending)
		return SPU_ON;
	const uint8_t phase = v->adsr_phase;
	if (phase == PSYX_SPU_ENV_OFF)
		return v->keyed_on ? SPU_ON_ENV_OFF : SPU_OFF;
	if (phase == PSYX_SPU_ENV_RELEASE)
		return SPU_OFF_ENV_ON;
	return SPU_ON;
}

int PsyX_SPUAL_GetKeyStatus(u_int voice_bit)
{
	int result = SPU_OFF;
	SDL_LockMutex(g_SpuMutex);
	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		if (voice_bit != SPU_VOICECH(i))
			continue;
		result = SPUAL_VoiceKeyStatus(&g_SpuVoices[i]);
		break;
	}
	SDL_UnlockMutex(g_SpuMutex);
	return result;
}

void PsyX_SPUAL_GetAllKeysStatus(char* status)
{
	SDL_LockMutex(g_SpuMutex);
	for (int i = 0; i < s_spuVoiceCount; i++)
		status[i] = (char)SPUAL_VoiceKeyStatus(&g_SpuVoices[i]);
	SDL_UnlockMutex(g_SpuMutex);
}

// Envelope level (the voice's ENVX register) of voice `voice`, with its
// software key flag (set by SetKey on, cleared by SetKey off) in
// *keyed_on. libspu's key status is computed from these two. 0 with
// *keyed_on 0 for a voice index out of range.
extern "C" int PsyX_SPUAL_GetVoiceEnvelope(int voice, int* keyed_on)
{
	*keyed_on = 0;
	if (voice < 0 || voice >= s_spuVoiceCount)
		return 0;
	SDL_LockMutex(g_SpuMutex);
	const SPUALVoice* v = &g_SpuVoices[voice];
	*keyed_on = v->keyed_on ? 1 : 0;
	const int envx = v->adsr_volume;
	SDL_UnlockMutex(g_SpuMutex);
	return envx;
}

/** @brief Apply an SpuCommonAttr: main volume (with its mode), reverb output volume, CD input volume, CD input and CD reverb enables.
 *
 * The external-input fields are not modelled (no external input exists).
 * @param attr The attribute set. */
extern "C" void PsyX_SPUAL_SetCommonAttr(const SpuCommonAttr* attr)
{
	if (!attr || !g_SpuMutex) return;
	SDL_LockMutex(g_SpuMutex);
	if (attr->mask & SPU_COMMON_MVOLL)
	{
		const int mode = (attr->mask & SPU_COMMON_MVOLMODEL) ? attr->mvolmode.left : 0;
		s_common.mvol_reg[0] = SPUAL_Volume_Register(attr->mvol.left, mode);
		SPUAL_Sweep_Load(s_common.mvol_reg[0], &s_common.mvol_cur[0], &s_common.mvol_sweep_on[0], &s_common.mvol_sweep[0]);
	}
	if (attr->mask & SPU_COMMON_MVOLR)
	{
		const int mode = (attr->mask & SPU_COMMON_MVOLMODER) ? attr->mvolmode.right : 0;
		s_common.mvol_reg[1] = SPUAL_Volume_Register(attr->mvol.right, mode);
		SPUAL_Sweep_Load(s_common.mvol_reg[1], &s_common.mvol_cur[1], &s_common.mvol_sweep_on[1], &s_common.mvol_sweep[1]);
	}
	if (attr->mask & SPU_COMMON_CDVOLL) s_common.cd_vol[0] = attr->cd.volume.left;
	if (attr->mask & SPU_COMMON_CDVOLR) s_common.cd_vol[1] = attr->cd.volume.right;
	if (attr->mask & SPU_COMMON_CDREV)  s_common.cd_reverb = attr->cd.reverb ? 1 : 0;
	if (attr->mask & SPU_COMMON_CDMIX)  s_common.cd_enable = attr->cd.mix ? 1 : 0;
	SDL_UnlockMutex(g_SpuMutex);
}

/** @brief The SPU main volume as a linear gain: the mean of the current left and right levels over 8000h. */
extern "C" float PsyX_SPUAL_GetMasterVolume(void)
{
	return (float)((int32_t)s_common.mvol_cur[0] + s_common.mvol_cur[1]) / 65536.0f;
}

/** @brief Set the reverb master enable (ATTR bit 7). */
int PsyX_SPUAL_SetReverb(int on_off)
{
	int old_state = s_common.reverb_master;
	s_common.reverb_master = on_off ? 1 : 0;
	return old_state;
}

int PsyX_SPUAL_GetReverbState()
{
	return s_common.reverb_master;
}

/** @brief Set or clear the EON (reverb input) bit of the voices in `voice_bit`. */
u_int PsyX_SPUAL_SetReverbVoice(int on_off, u_int voice_bit)
{
	if (!g_spuInit)
		return 0;
	SDL_LockMutex(g_SpuMutex);
	for (int i = 0; i < s_spuVoiceCount; i++)
		if (voice_bit & SPU_VOICECH(i))
			g_SpuVoices[i].reverb = on_off > 0;
	SDL_UnlockMutex(g_SpuMutex);
	return PsyX_SPUAL_GetReverbVoice();
}

u_int PsyX_SPUAL_GetReverbVoice()
{
	u_int bits = 0;
	for (int i = 0; i < s_spuVoiceCount; i++)
	{
		SPUALVoice* voice = &g_SpuVoices[i];
		if (voice->reverb)
			bits |= SPU_KEYCH(i);
	}
	return bits;
}

/** @brief Load the reverb unit's registers: the 32 at 1F801DC0h..1F801DFEh, EVOLL/EVOLR, and ESA (8-byte units), which also sets the buffer address. */
extern "C" void PsyX_SPUAL_SetReverbRegisters(const unsigned short* regs32, short evol_l, short evol_r,
                                              unsigned int esa)
{
	if (!g_SpuMutex) return;
	SDL_LockMutex(g_SpuMutex);
	if (regs32)
		memcpy(s_common.rev_regs, regs32, sizeof(s_common.rev_regs));
	s_common.rev_evol[0] = evol_l;
	s_common.rev_evol[1] = evol_r;
	s_common.rev_esa = (esa * 8u) & (SPU_REALMEMSIZE - 2);
	s_common.rev_addr = s_common.rev_esa;
	SDL_UnlockMutex(g_SpuMutex);
}

/** @brief Set the noise generator's ATTR fields (step 0..3, shift 0..15) and the NON and PMON voice masks. */
extern "C" void PsyX_SPUAL_SetNoisePitchMod(int noise_step, int noise_shift, unsigned int non_mask,
                                           unsigned int pmon_mask)
{
	if (!g_SpuMutex) return;
	SDL_LockMutex(g_SpuMutex);
	s_common.noise_step = (uint8_t)(noise_step & 3);
	s_common.noise_shift = (uint8_t)(noise_shift & 15);
	s_common.non = non_mask & 0xFFFFFFu;
	s_common.pmon = pmon_mask & 0xFFFFFEu;
	SDL_UnlockMutex(g_SpuMutex);
}

/* ─── SPU state-export (save states) ──────────────────────────────────────
 * The whole guest-time SPU: every voice (registers, envelope, head, decoder
 * history, interpolation samples, volume sweeps, the override position) and
 * the common block (main volume, CD volume, noise, reverb registers, buffer
 * address and resampling histories), with the transfer and allocation
 * cursors. SPU RAM is its own section (PsyX_SPUAL_SnapshotMem). Host data is
 * not part of it: the CD input frames, the override PCM pool, the ring-out
 * tails and the output sinks. A restored voice whose override PCM is no
 * longer pooled plays its stock sample. */

typedef struct
{
	uint32_t writeptr_off;   /* s_SpuMemory.writeptr - samplemem */
	uint32_t malloc_val;     /* s_spuMallocVal bump cursor */
	SPUALVoice voices[24 /* s_spuVoiceCount */];
	SPUALCommon common;
} SPUALState;

extern "C" unsigned int PsyX_SPUAL_StateSize(void)
{
	return (unsigned int)sizeof(SPUALState);
}

extern "C" int PsyX_SPUAL_SnapshotState(void* dst, unsigned int size)
{
	if (!dst || size != sizeof(SPUALState))
		return -1;
	SPUALState* st = (SPUALState*)dst;
	SDL_LockMutex(g_SpuMutex);
	st->writeptr_off = s_SpuMemory.writeptr
	                 ? (uint32_t)(s_SpuMemory.writeptr - s_SpuMemory.samplemem)
	                 : 0u;
	st->malloc_val = (uint32_t)s_spuMallocVal;
	memcpy(st->voices, g_SpuVoices, sizeof(st->voices));
	memcpy(&st->common, &s_common, sizeof(st->common));
	SDL_UnlockMutex(g_SpuMutex);
	return 0;
}

/** @brief Restore the SPU state; quiet_al=1 (a same-timeline restore such as runahead's) keeps the ring-out tails, else they stop.
 * @return 0, or -1 on a size mismatch. */
extern "C" int PsyX_SPUAL_RestoreStateEx(const void* src, unsigned int size,
                                          int quiet_al)
{
	if (!src || size != sizeof(SPUALState))
		return -1;
	const SPUALState* st = (const SPUALState*)src;
	SDL_LockMutex(g_SpuMutex);
	s_SpuMemory.writeptr = s_SpuMemory.samplemem + st->writeptr_off;
	s_spuMallocVal = (int)st->malloc_val;
	memcpy(g_SpuVoices, st->voices, sizeof(g_SpuVoices));
	memcpy(&s_common, &st->common, sizeof(s_common));
	memset(s_pendingOverride, 0, sizeof(s_pendingOverride));
	SDL_UnlockMutex(g_SpuMutex);
	if (!quiet_al)
		PsyX_SPUAL_StopOrphans();
	return 0;
}

extern "C" unsigned int PsyX_SPUAL_MemSize(void)
{
	return (unsigned int)SPU_MEMSIZE;
}

extern "C" int PsyX_SPUAL_SnapshotMem(void* dst, unsigned int size)
{
	if (!dst || size != (unsigned int)SPU_MEMSIZE)
		return -1;
	SDL_LockMutex(g_SpuMutex);
	memcpy(dst, s_SpuMemory.samplemem, SPU_MEMSIZE);
	SDL_UnlockMutex(g_SpuMutex);
	return 0;
}

extern "C" int PsyX_SPUAL_RestoreMem(const void* src, unsigned int size)
{
	if (!src || size != (unsigned int)SPU_MEMSIZE)
		return -1;
	SDL_LockMutex(g_SpuMutex);
	memcpy(s_SpuMemory.samplemem, src, SPU_MEMSIZE);
	SDL_UnlockMutex(g_SpuMutex);
	return 0;
}

extern "C" int PsyX_SPUAL_RestoreState(const void* src, unsigned int size)
{
	return PsyX_SPUAL_RestoreStateEx(src, size, 0);
}

// ─── Host-side sample tools ────────────────────────────────────────


// PSX ADPCM coefficients
static const float K0[5] = { 0, 0.9375, 1.796875, 1.53125, 1.90625 };
static const float K1[5] = { 0, 0, -0.8125, -0.859375, -0.9375 };

// PSX ADPCM decoding routine - decodes a single sample
static short vagToPcm(u_char soundParameter, int soundData, float* vagPrev1, float* vagPrev2)
{
	int resultInt = 0;

	float dTmp1 = 0.0;
	float dTmp2 = 0.0;
	float dTmp3 = 0.0;

	if (soundData > 7)
		soundData -= 16;

	dTmp1 = (float)soundData * pow(2, (float)(12 - (soundParameter & 0x0F)));

	dTmp2 = (*vagPrev1) * K0[(soundParameter >> 4) & 0x0F];
	dTmp3 = (*vagPrev2) * K1[(soundParameter >> 4) & 0x0F];

	(*vagPrev2) = (*vagPrev1);
	(*vagPrev1) = dTmp1 + dTmp2 + dTmp3;

	resultInt = (int)round((*vagPrev1));

	if (resultInt > 32767)
		resultInt = 32767;

	if (resultInt < -32768)
		resultInt = -32768;

	return (short)resultInt;
}

typedef enum 
{
	LoopEnd = 1 << 0,		// Jump to repeat address after this block
							// 1 - Copy repeatAddress to currentAddress AFTER this block
							//     set ENDX (TODO: Immediately or after this block?)
							// 0 - Nothing

	Repeat = 1 << 1,		// Takes an effect only with LoopEnd bit set.
							// 1 - Loop normally
							// 0 - Loop and force Release

	LoopStart = 1 << 2,		// Mark current address as the beginning of repeat
							// 1 - Load currentAddress to repeatAddress
							// 0 - Nothing
} ADPCM_FLAGS;


// Main decoding routine - Takes PSX ADPCM formatted audio data and converts it to PCM. It also extracts the looping information if used.
static int decodeSound(u_char* iData, int soundSize, short* oData, int* loopStart, int* loopLength, int breakOnEnd /*= 0*/)
{
	u_char sp;
	u_char flag;
	int sd = 0;
	float vagPrev1 = 0.0;
	float vagPrev2 = 0.0;
	int k = 0;

	int loopStrt = 0, loopEnd = 0;
	int breakOn = -1;

	for (int i = 0; i < soundSize; i++)
	{
		if (i % 16 == 0)
		{
			sp = iData[i];
			flag = iData[i+1];
			i += 2;
		}

		sd = (int)iData[i] & 0xF;
		oData[k++] = vagToPcm(sp, sd, &vagPrev1, &vagPrev2);

		sd = ((int)iData[i] >> 4) & 0xF;
		oData[k++] = vagToPcm(sp, sd, &vagPrev1, &vagPrev2);

		if (breakOnEnd && k == breakOn)
			return k;

		if (breakOn == -1)
		{
			// flags parsed
			if (flag & LoopStart)
			{
				loopStrt = k + 26; // FIXME: is that correct?
			}

			if (flag & LoopEnd)
			{
				loopEnd = k + 26;

				if (flag & Repeat)
				{
					*loopStart = loopStrt;
					*loopLength = loopEnd - loopStrt;
				}

				if (breakOnEnd)
					breakOn = k + 26;
			}
		}
	}

	// Ran through the whole input window without hitting an END-flagged
	// block: report the number of output samples actually written (k),
	// NOT the input byte count — callers size AL buffers from this.
	return k;
}

// Byte length of the ADPCM sample starting at `addr`: up to and including
// the first END-flagged (LoopEnd) block, capped at `max_bytes` for samples
// with no terminator (e.g. key-on into uninitialized SPU RAM).
static int SPUAL_SampleByteLengthAt(const u_char* p, int max_bytes)
{
	int len = 0;
	while (len + 16 <= max_bytes)
	{
		u_char flags = p[len + 1];
		len += 16;
		if (flags & 0x01) // LoopEnd
			break;
	}
	return len;
}

static int SPUAL_SampleByteLength(u_int addr, int max_bytes)
{
	return SPUAL_SampleByteLengthAt(s_SpuMemory.samplemem + addr, max_bytes);
}

// Host-side sample walk + decode over caller-owned ADPCM bytes (a WAD
// blob, or a copy of SPU RAM). The same walk and decoder the voice path
// uses, so a host consumer sizes and hears a sample exactly as key-on
// does. Return of the length walk: bytes up to and including the first
// END-flagged block, or max_bytes rounded down to a block when no END
// was found (caller distinguishes by checking the final block's flag).
extern "C" int PsyX_SPUAL_SampleByteLength(const u_char* adpcm, int max_bytes)
{
	return SPUAL_SampleByteLengthAt(adpcm, max_bytes);
}

extern "C" int PsyX_SPUAL_DecodeSample(const u_char* adpcm, int bytes, short* out,
                                       int* loop_start, int* loop_len)
{
	int ls = 0, ll = 0;
	int n = decodeSound((u_char*)adpcm, bytes, out, &ls, &ll, 1);
	if (loop_start) *loop_start = ls;
	if (loop_len) *loop_len = ll;
	return n;
}
