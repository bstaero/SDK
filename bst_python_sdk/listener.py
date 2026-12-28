# #=+--+=#=+--             Black Swift Technologies SDK           --+=#=+--+=# #
#               Copyright (C) 2020 Black Swift Technologies LLC.               #
#                                                                              #
#    SPDX-License-Identifier: MPL-2.0                                          #
#                                                                              #
#    This Source Code Form is subject to the terms of the Mozilla Public       #
#    License, v. 2.0. If a copy of the MPL was not distributed with this       #
#    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 #
#                                                                              #
#                                 Jack Elston                                  #
#                          elstonj@blackswifttech.com                          #
#                                                                              #
#                                  Ben Busby                                   #
#                         ben.busby@blackswifttech.com                         #
#                                                                              #
# *#=+--+=#=+--                 --+=#=+--+=#=+--                 --+=#=+--+=#* #
from .bstpacket import BSTPacket

from .comm_packets.comm_packets import PacketTypes
from .comm_packets.canpackets import CAN_GNSS_LLA

def parse_stream(data, handler, addressing=True):
    pkt = BSTPacket()
    pkt.set_addressing(addressing)

    i = 0
    result = None
    num_bytes = len(data)

    while i < num_bytes:
        if pkt.parse(data[i:]):
            if pkt.CAN_PKT_SIZE:
                result = handler.simulated_can_handler(pkt)
            else:
                result = handler.standard_handler(pkt)

            i = i + pkt.SIZE + pkt.OVERHEAD
        else:
            i = i + 1

    return result
