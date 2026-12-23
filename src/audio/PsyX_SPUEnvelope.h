#ifndef PSYX_SPUENVELOPE_H
#define PSYX_SPUENVELOPE_H

/* The SPU's two level generators, per psx-spx "SPU Volume and ADSR
 * Generator": a voice's ADSR envelope, whose level is the voice's ENVX
 * register, and the sweep of a volume register (a voice's left or right
 * volume, the main left or right volume), whose level is the register's
 * current volume.
 *
 * The SPU owns the clock and the register latches; these functions own the
 * level. The SPU calls, for each 44.1 kHz output sample:
 *   1. PsyX_SPUEnv_Tick for every voice whose phase is not
 *      PSYX_SPU_ENV_OFF, except on the three samples after a
 *      PsyX_SPUEnv_KeyOn, and PsyX_SPUSweep_Tick for every volume register;
 *   2. then PsyX_SPUEnv_KeyOff for a voice whose key-off applies at this
 *      sample, then PsyX_SPUEnv_KeyOn for a voice whose key-on is serviced
 *      at this sample.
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

#ifdef __cplusplus
extern "C" {
#endif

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
void PsyX_SPUEnv_SetADSR(PsyX_SPUEnvelope* e, uint16_t adsr1, uint16_t adsr2);

/** @brief Apply a key-on at the sample it takes effect.
 * @param e The envelope. */
void PsyX_SPUEnv_KeyOn(PsyX_SPUEnvelope* e);

/** @brief Apply a key-off at the sample it takes effect.
 * @param e The envelope. */
void PsyX_SPUEnv_KeyOff(PsyX_SPUEnvelope* e);

/** @brief Run the envelope for one 44.1 kHz sample.
 * @param e The envelope; its phase is not PSYX_SPU_ENV_OFF.
 * @return The level after the sample (ENVX). */
int16_t PsyX_SPUEnv_Tick(PsyX_SPUEnvelope* e);

/** @brief Stop the envelope: phase off, level 0 (the voice's sample ended).
 * @param e The envelope. */
void PsyX_SPUEnv_Silence(PsyX_SPUEnvelope* e);

/** @brief The envelope's level, the voice's ENVX.
 * @param e The envelope.
 * @return The level. */
int16_t PsyX_SPUEnv_Level(const PsyX_SPUEnvelope* e);

/** @brief The envelope's ADSR phase.
 * @param e The envelope.
 * @return The phase. */
PsyX_SPUEnvPhase PsyX_SPUEnv_Phase(const PsyX_SPUEnvelope* e);

/** @brief Store a volume register: direct mode sets the level, sweep mode starts the sweep from the current level.
 * @param s The sweep.
 * @param reg The register value. */
void PsyX_SPUSweep_Write(PsyX_SPUSweep* s, uint16_t reg);

/** @brief Run the sweep for one 44.1 kHz sample; no change in direct mode.
 * @param s The sweep. */
void PsyX_SPUSweep_Tick(PsyX_SPUSweep* s);

/** @brief The current volume, the value the register's current-volume read returns.
 * @param s The sweep.
 * @return The level. */
int16_t PsyX_SPUSweep_Level(const PsyX_SPUSweep* s);

#ifdef __cplusplus
}
#endif

#endif
