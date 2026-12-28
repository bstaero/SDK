/*=+--+=#=+--            SwiftPilot Autopilot Software            --+=#=+--+=#*\
|               Copyright (C) 2013 Black Swift Technologies LLC.               |
|                                                                              |
|    SPDX-License-Identifier: MPL-2.0                                          |
|                                                                              |
|    This Source Code Form is subject to the terms of the Mozilla Public       |
|    License, v. 2.0. If a copy of the MPL was not distributed with this       |
|    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 |
|                                                                              |
|                                 Jack Elston                                  |
|                          elstonj@blackswifttech.com                          |
|                                                                              |
\*=+--+=#=+--                 --+=#=+--+=#=+--                    --+=#=+--+=#*/

/*!
  \file simulated_can.cpp
	\brief Implementation for software in the loop simulation of CAN bus.

  \author Jack Elston
  \date
*/

#include "simulated_can.h"
#include "bst_packet.h"
#include "debug.h"

#define CAN_BUF_SIZE 500
#define CAN_MESSAGE 0x80

#define MAX_CAN_INTERFACES 2

static CommunicationsInterface * can_interface [MAX_CAN_INTERFACES];

static uint8_t num_can_interfaces = 0;

static uint8_t can_rx_buffer[MAX_CAN_INTERFACES][CAN_BUF_SIZE];
static uint8_t can_tx_buffer[MAX_CAN_INTERFACES][CAN_BUF_SIZE];

static Packet tx_packet[MAX_CAN_INTERFACES];
static Packet rx_packet[MAX_CAN_INTERFACES];

static bool is_interface_open[MAX_CAN_INTERFACES];

void setupSimulatedCAN(CommunicationsInterface * interface) {
	// without this the 3rd call runs off the end of every MAX_CAN_INTERFACES array
	if(num_can_interfaces >= MAX_CAN_INTERFACES) return;

	can_interface[num_can_interfaces] = interface;
	is_interface_open[num_can_interfaces] = can_interface[num_can_interfaces]->open();

	rx_packet[num_can_interfaces].setAddressing(false);
	tx_packet[num_can_interfaces].setAddressing(false);

	rx_packet[num_can_interfaces].clear();
	tx_packet[num_can_interfaces].clear();

	num_can_interfaces ++;
}

#ifdef __cplusplus
  extern "C" {
#endif

uint8_t simulatedCANRead(uint8_t p) {
	if(p == 0 || p > num_can_interfaces) return 0;
	if(can_interface[p-1] == NULL) return 0;
	if(is_interface_open[p-1] == false) {
		is_interface_open[p-1] = can_interface[p-1]->open();
		return 0;
	}

	uint16_t num_read, total = 0;
	// drain everything queued, a slow caller otherwise overflows the serial buffer
	do {
	num_read = can_interface[p-1]->read(can_rx_buffer[p-1],CAN_BUF_SIZE);
	if(num_read == 65535) { // FIXME - deals with -1 returned,but should return an int16_t all of the way through if we want to do this
		is_interface_open[p-1] = can_interface[p-1]->open();
		return 0;
	}
	total += num_read;

	if(num_read > 0) {

		uint16_t byte = 0;
		while(byte < num_read) {
			if(rx_packet[p-1].isValid(can_rx_buffer[p-1][byte++])) {
				if(rx_packet[p-1].getType() == HWIL_CAN) {

					uint32_t id;
					uint8_t size;
					uint16_t ptr = 0;

					const uint8_t * data_ptr = rx_packet[p-1].getDataPtr();

					memcpy(&id,(void *)(data_ptr + ptr),4); ptr += 4;
					memcpy(&size,(void *)(data_ptr + ptr),1); ptr += 1;

					if(id == CAN_PKT_DEBUG) {
						char * end = (char *)(data_ptr + ptr + size);
						end[0] = 0;
					}

					BRIDGE_Arbiter(id,(void *)(data_ptr + ptr), size); ptr += size;

					rx_packet[p-1].clear();

				}
			}
		}

	}
	} while(num_read == CAN_BUF_SIZE);

	return total;
}

uint8_t simulatedCANWrite(uint8_t p, uint32_t id, void *data, uint8_t size) {
	if(p == 0 || p > num_can_interfaces) return 0;
	if(can_interface[p-1] == NULL) return 0;
	if(size + 5 > CAN_BUF_SIZE) return 0;

	uint8_t ptr = 0;
	memcpy(can_tx_buffer[p-1] + ptr,&id,4); ptr += 4;
	memcpy(can_tx_buffer[p-1] + ptr,&size,1); ptr += 1;
	memcpy(can_tx_buffer[p-1] + ptr,data,size); ptr += size;

	tx_packet[p-1].clear();
	tx_packet[p-1].setType(HWIL_CAN);
	tx_packet[p-1].setAction(PKT_ACTION_STATUS);
	tx_packet[p-1].setData(can_tx_buffer[p-1], ptr);

	can_interface[p-1]->write(tx_packet[p-1].getPacket(),tx_packet[p-1].getSize());

	return size;
}

#ifdef __cplusplus
}
#endif
