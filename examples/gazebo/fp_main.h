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

#include "bst_protocol.h"

#include <fstream>

#define NUM_COMM_INTERFACES 1

extern bool big_endian;
extern bool running;

extern CommunicationsProtocol * comm_handler;
extern CommunicationsInterface * comm_interface;
extern std::ofstream telemetry_file;
extern size_t numWPs;
extern size_t stepTime;

void printHelp();

void setupTime();
void initializeTest(void);
void reset_term();
void exitTest(void);
bool inputAvailable();

#ifdef __cplusplus
extern "C" {
#endif
float getElapsedTime();
#ifdef __cplusplus
}
#endif

#endif
