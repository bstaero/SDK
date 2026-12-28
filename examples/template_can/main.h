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
#ifndef _MAIN_H_
#define _MAIN_H_

#include "example_common.h"
#include "bst_protocol.h"

#define NUM_COMM_INTERFACES 1

extern CommunicationsProtocol * comm_handler;
extern CommunicationsInterface * comm_interface;

extern uint8_t comm_type;

bool writeBytes(uint8_t * data, uint16_t num);
bool writeFile(uint8_t * data, uint16_t num);

#endif
