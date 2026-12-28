/*=+--+=#=+--         SwiftCore Flight Management Software        --+=#=+--+=#*\
|               Copyright (C) 2015 Black Swift Technologies LLC.               |
|                                                                              |
|    SPDX-License-Identifier: MPL-2.0                                          |
|                                                                              |
|    This Source Code Form is subject to the terms of the Mozilla Public       |
|    License, v. 2.0. If a copy of the MPL was not distributed with this       |
|    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 |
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
