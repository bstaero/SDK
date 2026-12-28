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
#include "structs.h"
#include "flight_plan.h"

void receive(uint8_t type, void * data, uint16_t size, const void * parameter);
uint8_t receiveCommand(uint8_t type, void * data, uint16_t size, const void * parameter);
void receiveReply(uint8_t type, void * data, uint16_t size, bool ack, const void * parameter);
bool publish(uint8_t type, uint8_t param);

// Setting / Configuration
#define CMD_ACK_TIMEOUT   20.0f    // [s] how long to wait for message ACK
#define HEARTBEAT_INTERVAL 0.5f   // [s] time between heartbeat
#define CONTROL_INTERVAL   0.05f  // [s]

// functional definitions
bool waitForACK();
bool setCommandValue(bst::comms::CommandID_t id, float value, bool blocking = true);
bool setCheckCommandValue(uint8_t id, int value, uint8_t* check, uint8_t check_value, float timeout );

bool sendFlightPlan(uint8_t *temp_waypoints, uint8_t num_points, FlightPlanMap_t *flight_plan_map);
bool sendPayloadControlMode(PayloadControl_t control_value);
bool sendCalibrate(SensorType_t sensor);
void send_hb();


bool validate_alt_rate_mode();
bool validate_payload_control();
bool validate_nav_mode();

// Calibration
extern volatile bool waiting_on_calibrate;
extern volatile SensorType_t calibration_requested;

// System state
extern SystemInitialize_t  system_init;
extern TelemetrySystem_t   telemetry_system;
extern TelemetryControl_t  telemetry_control;
extern TelemetryPosition_t telemetry_position;
extern PayloadControl_t    payload_current_state;

//extern bool received_reply;
extern Command_t     set_command;
//extern bool set_command_ack;

extern bool show_telemetry;

#endif
