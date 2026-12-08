/*=+--+=#=+--         SwiftCore Flight Management Software        --+=#=+--+=#*\
|               Copyright (C) 2015 Black Swift Technologies LLC.               |
|                             All Rights Reserved.                             |

     NOTICE:  All information contained herein is, and remains the property
     of Black Swift Technologies.

     The intellectual and technical concepts contained herein are
     proprietary to Black Swift Technologies LLC and may be covered by U.S.
     and foreign patents, patents in process, and are protected by trade
     secret or copyright law.

     Dissemination of this information or reproduction of this material is
     strictly forbidden unless prior written permission is obtained from
     Black Swift Technologies LLC.
|                                                                              |
|                                                                              |
\*=+--+=#=+--                 --+=#=+--+=#=+--                    --+=#=+--+=#*/
#ifndef _LOG_REPLAY_H_
#define _LOG_REPLAY_H_

#include <inttypes.h>

// Replay time bounds (seconds relative to start of log, -1 = not set)
extern float replay_start_s;
extern float replay_stop_s;
extern uint16_t replay_motor_mask;
// engine kill the PSD last reported, -1 = not heard yet
extern volatile float psd_engine_kill;

// Battery from the PSD supply packet, and the repeat / resting voltage check
typedef struct {
	float    voltage;        // [V]
	float    current;        // [A]
	float    coulomb_count;  // [mAh], 0 when the PSD doesn't report it
	double   t;              // CLOCK_MONOTONIC [s] of the last packet
	uint32_t n;
} ReplaySupply_t;

extern ReplaySupply_t replay_supply;
extern uint8_t  replay_cells;     // 0 = unknown, no per cell check
extern uint16_t replay_repeat;
extern float    replay_rest_s;
extern float    replay_min_cell;  // [V/cell]

// Returns true if replay mode was entered and has now exited back to menu
bool runLogReplay(const char * filename);

#endif
