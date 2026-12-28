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

#ifndef _FLIGHT_PLAN_PROTOCOL_H_
#define _FLIGHT_PLAN_PROTOCOL_H_

#include "bst_module.h"

class BSTModuleFlightPlan : public BSTCommunicationsModule {
	public:
		typedef enum {
			WAITING,
			SENT_FP_MAP,
			SENDING_WAYPOINTS,
			WAITING_FOR_FINAL_MAP,
			WAITING_FOR_FINAL_MAP_RX,
			WAITING_FOR_WAYPOINTS,
			FINAL_ACK
		} FPSendState_t;

		BSTModuleFlightPlan(char *name);

		virtual void update();

		void send(uint8_t type, uint8_t * data, uint16_t size, const void * parameter);
		void sendCommand(uint8_t type, uint8_t * data, uint16_t size, const void * parameter);
		void request(uint8_t type, uint8_t parameter);

		void parse(uint8_t type, uint8_t action, uint8_t * data, uint16_t size);

		void setWaypointTimeout(float timeout);
		void setDefaultWaypointTimeout();
		float getDefaultWaypointTimeout();

		FPSendState_t get_send_state() { return fp_send_state; }

	private:

		int num_waypoints;
		int waypoint_i;

		char name[8];
		Waypoint_t temp_wp;
		Waypoint_t rx_temp_plan[MAX_WAYPOINTS];
		Waypoint_t tx_temp_plan[MAX_WAYPOINTS];
		FlightPlanMap_t rx_fp_map;
		FlightPlanMap_t tx_fp_map;

		FPSendState_t fp_send_state;
		float last_wpt_received;
		float last_waypoint_req;
		float last_fpmap_tx;
		uint8_t num_fpmap_tx;
		uint8_t num_fpmap_term_tx;
		uint8_t last_requested_waypoint;
		uint8_t last_requested_waypoint_count;
		float last_map_tx_time;
		float last_validation_time;
		float last_waypoint_sent;
		bool all_waypoints_received;
		bool requesting_missing_points;
		float waypoint_timeout;


		PacketAction_t send_action;

		bool haveAllWaypoints();
		void requestMissingWaypoints();
		void sendTermination();
		void finishSend(uint8_t type, uint8_t * data, uint16_t size, const void * parameter);

		void validateReceivedPlan();
		void reset();
};

#endif
