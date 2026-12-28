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
#ifndef _MAGNETOMETER_CALIBRATIONS_H_
#define _MAGNETOMETER_CALIBRATIONS_H_

#define USING_MAG_ZERO

/* -----[ Calibration ] ----- */

#ifndef USING_MAG_ZERO

#define  MAG_M_0_0  0.0
#define  MAG_M_1_0  0.0
#define  MAG_M_2_0  0.0
#define  MAG_M_0_1  0.0
#define  MAG_M_1_1  0.0
#define  MAG_M_2_1  0.0
#define  MAG_M_0_2  0.0
#define  MAG_M_1_2  0.0
#define  MAG_M_2_2  0.0

#define  MAG_B_0    0.0
#define  MAG_B_1    0.0
#define  MAG_B_2    0.0

#define  MAG_I_X_0  0.0
#define  MAG_I_X_1  0.0
#define  MAG_I_Y_0  0.0
#define  MAG_I_Y_1  0.0
#define  MAG_I_Z_0  0.0
#define  MAG_I_Z_1  0.0

#endif 

/* -----[ Zero ] ----- */

#ifdef USING_MAG_ZERO

#define  MAG_M_0_0  1.0
#define  MAG_M_1_0  0.0
#define  MAG_M_2_0  0.0
#define  MAG_M_0_1  0.0
#define  MAG_M_1_1  1.0
#define  MAG_M_2_1  0.0
#define  MAG_M_0_2  0.0
#define  MAG_M_1_2  0.0
#define  MAG_M_2_2  1.0

#define  MAG_B_0    0.0
#define  MAG_B_1    0.0
#define  MAG_B_2    0.0

#define  MAG_I_X_0  0.0
#define  MAG_I_X_1  0.0
#define  MAG_I_Y_0  0.0
#define  MAG_I_Y_1  0.0
#define  MAG_I_Z_0  0.0
#define  MAG_I_Z_1  0.0

#endif 


#endif
