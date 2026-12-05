#ifndef LAP_PREVIEW_H
#define LAP_PREVIEW_H

#include <stdint.h>

typedef enum {PREVIEW_NONE, PREVIEW_FAST, PREVIEW_LEFT, PREVIEW_RIGHT} PreviewHint;

/* Distance starts at zero on stripe departure and increases in encoder ticks.
   Qualify the finish stripe before calling preview_finish(). */
void preview_start(void);
PreviewHint preview_sample(uint32_t now, uint32_t distance, uint8_t raw, uint8_t filtered);
void preview_finish(void);
/* Discard the current attempt while retaining a previously completed profile. */
void preview_disable(void);
int preview_trained(void);

#endif
