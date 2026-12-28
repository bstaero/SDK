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

#ifndef _BST_INTERFACE_H
#define _BST_INTERFACE_H

#include <string.h>

#include "comm_interface.h"

class BSTInterface : public CommunicationsInterface {
	public:
		BSTInterface();
		virtual ~BSTInterface() { }

		virtual bool initialize(const char * param1, const char * param2, const char * param3) = 0;

		virtual bool open() = 0;
		virtual bool close();

		int16_t read(uint8_t * buf, uint16_t buf_size);
		int16_t write(uint8_t * buf, uint16_t size);

		uint16_t getRxBytes() {return rx_bytes;}
		uint16_t getTxBytes() {return tx_bytes;}

	protected:

		bool checkConnected();

		float last_connection_attempt;

		long rx_bytes;
		long tx_bytes;

		volatile int fd;
};

#endif
