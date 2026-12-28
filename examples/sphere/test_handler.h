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
#ifndef _TEST_HANDLER_H_
#define _TEST_HANDLER_H_

#include <inttypes.h>

typedef struct _Downstream_t {
	float time;
	double latitude;
	double longitude;
	float altitude;
	float q[4];
	float rh;
	float u;
	float v;
	float w;
	float speed_of_sound;
	float temperature;
} __attribute__ ((packed)) Downstream_t;

extern bool new_data;
extern Downstream_t downstream_pkt;

void receive(uint8_t type, void * data, uint16_t size, const void * parameter);
uint8_t receiveCommand(uint8_t type, void * data, uint16_t size, const void * parameter);
void receiveReply(uint8_t type, void * data, uint16_t size, bool ack, const void * parameter);
bool publish(uint8_t type, uint8_t param);

#endif
