#ifndef PSYX_XA_H
#define PSYX_XA_H

/* XA-ADPCM streaming for Mode 2 Form 2 sectors.
 * Owned by PsyCross's audio backend; driven by libcd hooks
 * that detect Spyro-style "CdlSetmode CdlModeRT|SF, CdlSetfilter,
 * CdlReadS" sequences, forward the start sector + filter here, and pump
 * the decoder with the drive head's position (PsyX_XA_PumpTo). */

#ifdef __cplusplus
extern "C" {
#endif

void PsyX_XA_Init(void);
void PsyX_XA_Shutdown(void);

/* Begin streaming starting at absolute LBA `sector`.
 * file/chan filter: only matching XA audio sectors are decoded. */
void PsyX_XA_Start(int sector, int file, int chan);
void PsyX_XA_Stop(void);
int  PsyX_XA_IsActive(void);

/* Drive the decoder with the drive head: read every sector before
 * `end_lba` (the LBA the head has read up to), decode the matching audio
 * sectors and push their frames to the SPU's CD input so that a sector's
 * first frame plays when the head reaches the sector after it. `head_f` is
 * the head's position at the render's current output sample in units of
 * 1/frames_per_lba LBA (output frames at the drive's rate: 294 per LBA at
 * double speed). A head far past the decoder, or a render position moved
 * back behind the pushed audio, restarts the decode near the head. A head
 * past the image's last sector reads up to that sector and no further. */
void PsyX_XA_PumpTo(int end_lba, long long head_f, int frames_per_lba);

/* Bracket a host speculation: `on` nonzero before its first pump; `on` zero
 * after PsyX_SPUAL_Speculate(0, commit), with the same `commit`. The CD input
 * takes back what a discarded speculation read from it, not what was pushed.
 * A push behind frames still waiting is in its place all the same; one made
 * after the input ran dry would play as early as the input had been dry.
 * After such a push the discard returns the input and the decode to what
 * they were at the beginning. Called on the thread that pumps and renders. */
void PsyX_XA_Speculate(int on, int commit);

/* Discarded speculations whose pushes were taken back. */
unsigned long long PsyX_XA_SpeculationsTakenBack(void);

/* Engagement counters: sectors decoded, silence frames placed ahead of a
 * sector, frames dropped as already passed by the render, frames the CD
 * input refused (full), decode restarts. Any pointer may be NULL. */
void PsyX_XA_Stats(unsigned long long* sectors, unsigned long long* silence,
                   unsigned long long* late, unsigned long long* refused,
                   unsigned long long* reseeks);

/* Image-end counters: pumps whose head lay past the image's last sector
 * (the reads stopped at the image's end), the highest LBA the decoder has
 * read (-1 before the first), and the image's sector count (0 for an image
 * of unknown size). Any pointer may be NULL. */
void PsyX_XA_EndStats(unsigned long long* image_end_pumps, int* max_read_lba, int* image_sectors);

/* Current playhead (absolute LBA, in sectors). 0 if inactive. */
int  PsyX_XA_GetCurrentSector(void);

/* Linear gain 0.0 .. 1.0 (or higher; OpenAL clamps). Ignored while a
 * forced gain is active. */
void PsyX_XA_SetVolume(float linear_gain);

/* Override path — takes priority over PsyX_XA_SetVolume. Pass a
 * negative value to release. While a forced gain is active, calls to
 * PsyX_XA_SetVolume update the "would be" gain but don't change the
 * AL source until the override is released. */
void PsyX_XA_ForceGain(float linear_gain);

#ifdef __cplusplus
}
#endif

#endif
