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
#include "PsyX_SPUEnvelope.h"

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
bool advance(const StepRule& r, int32_t& level, uint32_t& counter)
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
StepRule phase_rule(const PsyX_SPUEnvelope* e)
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
uint32_t& env_counter(PsyX_SPUEnvelope* e)
{
	return e->impl[0];
}

/** @brief The step counter of a sweep.
 * @param s The sweep.
 * @return Its counter word. */
uint32_t& sweep_counter(PsyX_SPUSweep* s)
{
	return s->impl[0];
}

} // namespace

void PsyX_SPUEnv_SetADSR(PsyX_SPUEnvelope* e, uint16_t adsr1, uint16_t adsr2)
{
	e->adsr1 = adsr1;
	e->adsr2 = adsr2;
	env_counter(e) = 0;
}

void PsyX_SPUEnv_KeyOn(PsyX_SPUEnvelope* e)
{
	e->phase = PSYX_SPU_ENV_ATTACK;
	e->level = 0;
	env_counter(e) = 0;
}

void PsyX_SPUEnv_KeyOff(PsyX_SPUEnvelope* e)
{
	if (e->phase == PSYX_SPU_ENV_OFF)
		return;
	e->phase = PSYX_SPU_ENV_RELEASE;
	env_counter(e) = 0;
}

int16_t PsyX_SPUEnv_Tick(PsyX_SPUEnvelope* e)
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

void PsyX_SPUEnv_Silence(PsyX_SPUEnvelope* e)
{
	e->phase = PSYX_SPU_ENV_OFF;
	e->level = 0;
	env_counter(e) = 0;
}

int16_t PsyX_SPUEnv_Level(const PsyX_SPUEnvelope* e)
{
	return e->level;
}

PsyX_SPUEnvPhase PsyX_SPUEnv_Phase(const PsyX_SPUEnvelope* e)
{
	return (PsyX_SPUEnvPhase)e->phase;
}

void PsyX_SPUSweep_Write(PsyX_SPUSweep* s, uint16_t reg)
{
	s->reg = reg;
	sweep_counter(s) = 0;
	s->impl8[0] = 0;                             /* not holding */
	s->sweeping = (reg & 0x8000u) != 0;
	if (!s->sweeping)
		s->level = (int16_t)(uint16_t)(reg << 1);   /* bits 0-14 hold the volume / 2 */
}

void PsyX_SPUSweep_Tick(PsyX_SPUSweep* s)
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

int16_t PsyX_SPUSweep_Level(const PsyX_SPUSweep* s)
{
	return s->level;
}
