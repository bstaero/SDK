/*=+--+=#=+--         SwiftCore Flight Management Software        --+=#=+--+=#*\
|               Copyright (C) 2026 Black Swift Technologies LLC.               |
|                                                                              |
|    SPDX-License-Identifier: MPL-2.0                                          |
|                                                                              |
|    This Source Code Form is subject to the terms of the Mozilla Public       |
|    License, v. 2.0. If a copy of the MPL was not distributed with this       |
|    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 |
|                                                                              |
\*=+--+=#=+--                 --+=#=+--+=#=+--                    --+=#=+--+=#*/
#ifndef _TEST_H_
#define _TEST_H_

#include <inttypes.h>
#include <map>
#include <set>

#include "structs.h"
#include "tak_client.h"

// One entry per aircraft seen through the ground station, keyed by the
// BST packet source address (0x41xxxxxx for aircraft).
typedef struct {
	char               name[17];
	TelemetryPosition_t position;
	TelemetrySystem_t   system;
	bool               have_position;
	float              last_rx;      // [s] last TELEMETRY_POSITION
	float              last_tak_tx;  // [s] last CoT sent
} Aircraft_t;

extern std::map<uint32_t, Aircraft_t> aircraft;

// every packet source seen, reset each display period
typedef struct {
	uint32_t          packets;
	std::set<uint8_t> types;
} SourceStats_t;

extern std::map<uint32_t, SourceStats_t> rx_sources;

extern TakClient tak;
extern float     tak_period;  // [s] minimum time between CoT updates per aircraft
extern float     tak_stale;   // [s] CoT stale time
extern const char * tak_type; // CoT type for aircraft

void updateTest(void);
void printTestHelp(void);

#endif
