/************************************************
Copyright (c) 2019, Systems Group, ETH Zurich.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software
without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************/
#pragma once

#include <iostream>
#include "../axi_utils.hpp"
#include "../packet.hpp"
#include "../ipv6/ipv6.hpp"
#include "../udp/udp.hpp"
#include "rocev2_config.hpp"

using namespace hls;

// DBG_IBV adds the three debug streams m_axis_dbg_0/1/2 to the engine (Coyote connects them)
#define DBG_IBV
// DBG_FULL prints every bus word in C simulation
#define DBG_FULL

// Prints one bus word with the stage name and instance: [STAGE 0] 06 00 ff ff ... keep last
#ifdef DBG_FULL
#define DBG_WORD(stage, w)                                          \
	do {                                                            \
		std::cout << "[" << stage << " " << INSTID << "] ";         \
		print(std::cout, w);                                        \
		std::cout << (w.last ? "  <- last" : "") << std::endl;      \
	} while (0)
#else
#define DBG_WORD(stage, w) do {} while (0)
#endif

// Responder limits
#define MRC_MPR 128                      // max_psn_range: packets tracked by the responder bitmap
#define MRC_MPR_BITS 7
#define MRC_SACK_GEN_THRESHOLD 16384     // bytes received after which the responder sends a SACK
#define MRC_MAX_WIMM 32                  // max_wimm_inflight: WriteIMM in flight per QP
#define MRC_MAX_WIMM_BITS 5
#define MRC_MAX_MSG_SIZE 0x80000000      // largest message accepted (2^31 bytes)

// Header sizes in bits
const uint32_t BTH_SIZE = 96;
const uint32_t RETH_SIZE = 128;
const uint32_t AETH_SIZE = 32;
const uint32_t METH_SIZE = 32;   // on every MRC request, right after the BTH
const uint32_t TSETH_SIZE = 32;  // only when BTH.ts = 1, right after the METH
const uint32_t IMMDT_SIZE = 32;

// Header stack of a sent MRC request (Table 6-2): [BTH] METH [TSETH] RETH [ImmDt] payload
#define MRC_TX_TSETH 1	// 1: every request carries a TSETH (BTH.ts = 1), 0: none
const uint32_t MRC_TX_TSETH_SIZE    = MRC_TX_TSETH ? TSETH_SIZE : 0;
const uint32_t MRC_REQ_HDR_SIZE     = METH_SIZE + MRC_TX_TSETH_SIZE + RETH_SIZE;	// WRITE FIRST, MIDDLE, LAST, ONLY
const uint32_t MRC_REQ_IMM_HDR_SIZE = MRC_REQ_HDR_SIZE + IMMDT_SIZE;				// WRITE LAST, ONLY with immediate
// TSETH tx_timestamp = free running cycle counter >> MRC_TS_SHIFT. 5: 32 cycles = 128 ns at 250 MHz (4 ns clock), so tsr = 0
// (6.2.2.3). Change both together with the clock: with another resolution tsr must be 1
const int        MRC_TS_SHIFT = 5;
const ap_uint<1> MRC_TS_TSR   = 0;

// Local ACK timeout: retries of the transport timer
const uint32_t RETRANS_RETRY_CNT = 12;
const uint32_t RETRANS_S1 = 3;
const uint32_t RETRANS_S2 = 3;
const uint32_t RETRANS_S3 = 3;

// Requestor NACK retry limit (Table 7-3). Reset whenever the oldest unacked PSN advances
const ap_uint<3> MRC_REQ_MAX_RETRIES = 7;

// Default RoCE UDP port (4791). Coyote sets the real port at run time through local_udp_port
const ap_uint<16> RDMA_DEFAULT_PORT = 0x12B7;

// DSCP code points (Table 7-7). They must match the switch configuration
const ap_uint<6> DSCP_NO_TRIM         = 0;            // data
const ap_uint<6> DSCP_TRIMMABLE_RETX  = DSCP_NO_TRIM; // retransmitted data
const ap_uint<6> DSCP_CONTROL         = 46;           // ACK, SACK, NACK
const ap_uint<6> DSCP_TRIMMED         = 10;           // set by a switch that trimmed the packet
const ap_uint<6> DSCP_TRIMMED_LASTHOP = 11;           // set by the last-hop switch that trimmed the packet

// IP TOS byte of a transmitted packet: DSCP, and ECT(0) when the packet is ECN capable (Table 7-8)
inline ap_uint<8> mrcTos(ap_uint<6> dscp, bool ect) { return (dscp, ap_uint<2>(ect ? 2 : 0)); }
