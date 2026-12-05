#ifndef EXIT_FEEDBACK_H
#define EXIT_FEEDBACK_H

#include <stdint.h>

void exit_feedback_start(uint32_t now);
/* Sample before changing PWM. The two commands must be the outputs that
   were actually applied over the preceding interval, after polarity deadtime.
   evidence_side: -1 left, +1 right, 0 no unambiguous bend. */
void exit_feedback_sample(uint32_t now, int forward_reference, int evidence_side,
                          int applied_left, int applied_right);
/* Call on continuous IR-confirmed center, with its onset and the previous
   bend direction. At least 6 ms of the speed window must follow that onset. */
int exit_feedback_trim(uint32_t now, int turn_side, uint32_t centered_at);
int exit_feedback_ready(void);

#endif
