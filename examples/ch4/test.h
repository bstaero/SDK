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
#ifndef _TEST_H_
#define _TEST_H_

#include <inttypes.h>

#include "structs.h"

typedef struct _OldTelemetryPosition_t {
	float latitude;  // [deg]
	float longitude;  // [deg]
	float altitude;  // [m]
	float height;  // [m]
	float speed;  // [m/s]
	float course;  // [deg] 
	ThreeAxisSensor_t position;  // [m]
	ThreeAxisSensor_t velocity;  // [m/s]
	ThreeAxisSensor_t acceleration;  // [m/s^2]

#ifdef __cplusplus
	_OldTelemetryPosition_t() {
		latitude = 0.0;
		longitude = 0.0;
		altitude = 0.0;
		height = 0.0;
	}
#endif
} __attribute__ ((packed)) OldTelemetryPosition_t;

extern volatile bool write_file;
extern volatile bool simulation;

void updateTest(void);
void printTestHelp(void);

#endif
