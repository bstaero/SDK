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
#include "bst_packet.h"

extern volatile SensorType_t calibration_requested;
extern volatile PacketTypes_t orientation_requested;
extern volatile PacketTypes_t mag_cal_requested;
extern volatile PacketTypes_t mag_i_cal_requested;
extern volatile PacketAction_t orientation_action;
extern volatile PacketAction_t mag_cal_action;
extern volatile PacketAction_t mag_i_cal_action;

void sendCalibrate(SensorType_t sensor);
void sendMagCalibraton(void);
void sendMagCurrentCalibraton(void);
void sendCurrent(void);
void requestPowerOn(void);
void requestOrientation(PacketTypes_t type);
void requestMagCalibration(void);
void requestMagCurrentCalibration(void);
void setOrientation(PacketTypes_t type, AxisMapping_t * axis_mapping);
bool updateCommunications(void);

#endif
