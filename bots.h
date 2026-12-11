#ifndef BOTS_H
#define BOTS_H

#include "race.h"

Control bot_control_for_finish(const Car cars[], int index, const Track *track,
                               double seconds_remaining);

#endif
