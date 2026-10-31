#ifndef PSYX_XA_H
#define PSYX_XA_H

/* XA-ADPCM streaming for Mode 2 Form 2 sectors.
 * Owned by PsyCross's audio backend; driven by libcd hooks
 * that detect Spyro-style "CdlSetmode CdlModeRT|SF, CdlSetfilter,
 * CdlReadS" sequences and forward the start sector + filter here. */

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

/* Drive the decoder: reads up to maxSectors from the disc image,
 * decodes XA audio sectors, queues PCM into the OpenAL source.
 * Safe to call every frame from CdSync. A playhead at the image's end
 * reads no further. */
void PsyX_XA_Pump(int maxSectors);

/* Current playhead (absolute LBA, in sectors). 0 if inactive. */
int  PsyX_XA_GetCurrentSector(void);

/* Image-end counters: pumps that found the playhead at the image's end
 * (the stream read no further), the highest LBA the decoder has read (-1
 * before the first), and the image's sector count (0 for an image of
 * unknown size). Any pointer may be NULL. */
void PsyX_XA_EndStats(unsigned long long* image_end_pumps, int* max_read_lba, int* image_sectors);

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
