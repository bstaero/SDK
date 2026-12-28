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

#ifndef _COMM_PROTOCOL_H_
#define _COMM_PROTOCOL_H_

#define COMM_PROTOCOL_BUFF_SIZE 256
#define COMM_PROTOCOL_MAX_MODULES 10

#include "comm_interface.h"

class CommunicationsProtocol {
	public:

		CommunicationsProtocol();
		~CommunicationsProtocol();

		virtual uint16_t update();

		virtual void send(uint8_t type, uint8_t * data, uint16_t size, const void * parameter) = 0;
		virtual void sendCommand(uint8_t type, uint8_t * data, uint16_t size, const void * parameter) = 0;
		virtual void request(uint8_t type, uint8_t parameter) = 0;

		virtual void setAddressing(bool on_off) = 0;

		CommunicationsInterface * getInterface() { return interface; }
		void setInterface(CommunicationsInterface * an_interface) { interface = an_interface; }


		inline float getLastCommunication() {return last_communication;}

	protected:
		float last_communication;

		virtual void parseData(uint8_t byte) = 0;

		CommunicationsInterface * interface;

		uint16_t read(uint8_t * buffer, uint16_t size);
		uint16_t write(uint8_t * buffer, uint16_t size);

		uint8_t __attribute__((aligned)) data[COMM_PROTOCOL_BUFF_SIZE];
};

#endif
