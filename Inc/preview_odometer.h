#ifndef PREVIEW_ODOMETER_H
#define PREVIEW_ODOMETER_H

#include <stdint.h>

void preview_odo_start(void);
/* Returns 0 while qualifying all four channels, 1 with a usable distance,
   or -1 for the rest of this run. Distance is in mean forward wheel ticks. */
int preview_odo_sample(uint32_t now, int straight_forward, uint32_t *distance);

#endif
