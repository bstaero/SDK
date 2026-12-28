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
//
// Packet hooks for payload_monitor.  Every incoming packet is forwarded to the
// monitor, which owns all of the counting / decoding / display logic.  Command
// and reply traffic is forwarded as well so it shows up in the type table.
//
#include "test_handler.h"
#include "monitor.h"

void receive(uint8_t type, void * data, uint16_t size, const void * parameter)
{
	monitorPacket(type, data, size);
}

uint8_t receiveCommand(uint8_t type, void * data, uint16_t size, const void * parameter)
{
	monitorPacket(type, data, size);
	return false;  // monitor only, do not consume
}

void receiveReply(uint8_t type, void * data, uint16_t size, bool ack, const void * parameter)
{
	monitorPacket(type, data, size);
}

bool publish(uint8_t type, uint8_t param)
{
	return true;
}
