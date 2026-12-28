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

void receive(uint8_t type, void * data, uint16_t size, const void * parameter);
uint8_t receiveCommand(uint8_t type, void * data, uint16_t size, const void * parameter);
void receiveReply(uint8_t type, void * data, uint16_t size, bool ack, const void * parameter);
bool publish(uint8_t type, uint8_t param);

#endif
