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

#ifndef _STRUCTS_H_
#define _STRUCTS_H_

#include <inttypes.h>
#include <math.h>

#define BST_PROTO

#if defined(BST_PROTO)

  #include "comm_packets.h"
  using namespace bst::comms;

  #if defined(VEHICLE_FIXEDWING)
    #include "fixedwing.h"
		using namespace bst::comms::fixedwing;

  #elif defined(VEHICLE_MULTIROTOR)
    #include "multicopter.h"
		using namespace bst::comms::multicopter;

  #elif defined(VEHICLE_TAILSITTER)
    #include "tailsitter.h"
		using namespace bst::comms::tailsitter;

  #elif defined(VEHICLE_VTOL)
    #include "vtol.h"
		using namespace bst::comms::vtol;

  #endif

  #include "payload.h"
	using namespace bst::comms::payload;

  #include "gcs.h"
    using namespace bst::comms::gcs;

  #include "canpackets.h"
    using namespace bst::comms::canpackets;

#endif

#define NUM_CMDS             CMD_INVALID
#define NUM_SURFACE_COMMANDS INVALID_SURFACE
#define CTRL_NUM_LOOPS       CTRL_INVALID
#define CTRL_NUM_CMD_FILT    CMD_FILT_INVALID

/*-----[ MACROS FOR BIT ARRAYS ]-----*/
#define BIT_ARRAY_SIZE(n) (n/8 + (n%8 != 0 ? 1 : 0))
#define BITMASK(b) (1 << ((b) % 8))
#define BITSLOT(b) ((b) / 8)
#define BITGET(a, b)   ((a)[BITSLOT(b)] & BITMASK(b))
#define BITSET(a, b)   ((a)[BITSLOT(b)] |= BITMASK(b))
#define BITCLEAR(a, b) ((a)[BITSLOT(b)] &= ~BITMASK(b))
#define BITFLIP(a, b)  ((a)[BITSLOT(b)] ^= BITMASK(b))

#endif
