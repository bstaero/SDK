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

#ifndef _BST_PROTOCOL_H_
#define _BST_PROTOCOL_H_

#include "comm_protocol.h"
#include "bst_module.h"
#include "bst_packet.h"

#include <queue>

#ifdef IMPLEMENTATION_swil
#define PACKET_BUFFER_SIZE 128
#else
#define PACKET_BUFFER_SIZE 32
#endif

class BSTCommunicationsModule; // FIXME -- shouldn't need forward declaration if written correctly

class BSTProtocol : public CommunicationsProtocol {
	public:
		BSTProtocol();

		uint16_t update();

		void registerModule(BSTCommunicationsModule * a_module);

		void send(uint8_t type, uint8_t * data, uint16_t size, const void * parameter);
		void sendCommand(uint8_t type, uint8_t * data, uint16_t size, const void * parameter);
		void request(uint8_t type, uint8_t parameter);

		uint8_t write(uint8_t type, uint8_t action, void * data, uint16_t size, const void * parameter);

		void setAddressing(bool on_off);
		void setDefaultToAddress(uint32_t addr);

		uint32_t getLastAddress(void);

	private:
		float last_tx;

#if defined(NO_DUPLEX_COMMS)
		float last_cmd_rx;
		float cmd_timeout;
#endif
#if defined(LOW_BANDWIDTH) || defined(SERIAL_COMMS)
		float radio_timeout;
#endif

		std::queue<Packet> rx_queue;
		std::queue<Packet> tx_queue;
		std::queue<Packet> tx_priority_queue;

		Packet rx_packet;
		Packet tx_packet;

		Packet temp_packet;

		BSTCommunicationsModule * modules[COMM_PROTOCOL_MAX_MODULES];
		uint8_t num_modules;

		void parseData(uint8_t byte);

		bool uses_address;

		uint32_t default_to_address;
		uint32_t last_address;

		uint8_t last_request;


};

#endif
