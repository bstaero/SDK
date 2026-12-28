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
#ifndef _TEST_H_
#define _TEST_H_

#include <inttypes.h>

#include "canpackets.h"
using namespace bst::comms::canpackets;

extern volatile bool display_telemetry;
extern volatile bool write_file;

extern CAN_DeploymentTube_t deployment_tube;
extern uint8_t new_deployment_tube_data;

void updateTest(void);
void printTestHelp(void);

void simuatedShutdown(void);

#endif
