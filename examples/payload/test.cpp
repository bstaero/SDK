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
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#include "test.h"
#include "main.h"
#include "structs.h"

#include "flight_plan.h"

// variables
bool show_telemetry = false;

// functional definitions
bool sendPayloadData(uint8_t * data, uint8_t size);

// packet for transmision
Packet              tx_packet;

extern TelemetryOrientation_t telemetry_orientation;
extern TelemetryPosition_t    telemetry_position;
extern TelemetryPressure_t    telemetry_pressure;
extern TelemetrySystem_t      telemetry_system;
extern TelemetryControl_t     telemetry_control;

extern UserPayload_t          rx_payload;
UserPayload_t                 tx_payload;

void printTestHelp() {
	printf("Keys:\n");
	printf("  c   : Send payload control data\n");
	printf("  t   : Toggle Telemetry Display\n");
	printf("\n");
	printf("  p   : print this help\n");
}

void updateTest() {
	char input;

	if( inputAvailable() ) {
		input = getchar();

		if(input > 0) {
			switch(input) {
				case 'c':
					printf("Sending payload data\n");

					uint8_t data[128];
					sprintf((char*)data,"This is a test %07.01f\n\r",getElapsedTime());
					sendPayloadData(data,strlen((char*)data));
					break;

				case 't':
					show_telemetry = !show_telemetry;
					break;

				case 'p':
					printTestHelp();
					break;

				case 3: // <CTRL-C>
					// allow flowthrough
				case 'q':
					printf("Keyboard caught exit signal ...\n");
					running = false;
					break;

				default:
					break;
			}
			input = 0;
		} else {
			clearerr(stdin);
		}
	}

	if(show_telemetry)
		printf("lla: %+06.02f %+07.02f %06.01f | %08.01f Pa %04.01f deg %04.01f %% <%+05.01f,%+05.01f,%+05.01f>\n",
				telemetry_position.latitude,
				telemetry_position.longitude,
				telemetry_position.altitude,
				telemetry_pressure.static_pressure,
				telemetry_pressure.air_temperature,
				telemetry_pressure.humidity,
				telemetry_pressure.wind[0],
				telemetry_pressure.wind[1],
				telemetry_pressure.wind[2]
				);
}

bool sendPayloadData(uint8_t * data, uint8_t size) {
	uint8_t ptr = 0;

	while(ptr < size) {
		if(size-ptr > 64) tx_payload.size = 64;
		else tx_payload.size = size-ptr;

		memcpy(tx_payload.buffer,&(data[ptr]),tx_payload.size);

		comm_handler->send(PAYLOAD_DATA_CHANNEL_0, (uint8_t *)&tx_payload, sizeof(UserPayload_t), NULL);

		ptr += tx_payload.size;
		tx_payload.size = 0;
		for(uint8_t i=0; i<64; i++) tx_payload.buffer[i] = 0;
	}

	return true;
}
