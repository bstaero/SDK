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
#ifndef _EXAMPLE_COMMON_H_
#define _EXAMPLE_COMMON_H_

#include <inttypes.h>
#include <stdbool.h>

enum CommType_t {COMM_SERIAL, COMM_SOCKET, COMM_FILE, COMM_UNKNOWN, COMM_INVALID};

extern bool big_endian;
extern bool running;
extern double start_time;

void setupTime();
void detectEndianness();
bool inputAvailable();
void initTerminal();
void restoreTerminal();
void printBaseHelp();

#ifdef __cplusplus
extern "C" {
#endif
float getElapsedTime();
#ifdef __cplusplus
}
#endif

#endif
