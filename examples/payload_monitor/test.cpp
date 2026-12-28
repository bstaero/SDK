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
// For payload_monitor the per-loop work is just driving the monitor TUI.
// (In the "payload" example this file is where the user-facing demo lives.)
//
#include "test.h"
#include "monitor.h"

void printTestHelp() {
	// Key bindings are shown in the monitor's on-screen footer.
}

void updateTest() {
	monitorUpdate();
}
