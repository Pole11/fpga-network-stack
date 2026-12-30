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

#include "../mrc_transport_protocol.hpp"
#include "retransmitter/retransmitter_types.hpp"


using namespace hls;

// Local ACK Timeout in timer ticks. The table is scanned round robin, so one tick of a QP is MAX_QPS clock cycles.
// k = timeout exponent: the timeout is 1.024 us * 2^k (Table 7-1), k <= MRC_ACK_TIMEOUT_MAX_EXP
typedef ap_uint<36> mrcTimerTicks;
inline mrcTimerTicks mrcAckTimeoutTicks(ap_uint<5> k)
{
#pragma HLS inline
#ifndef __SYNTHESIS__
	// C simulation: short timeouts that still grow with k (the default k = 10 gives the 10 ticks the old TIME_1ms had)
	return k == 0 ? (mrcTimerTicks) 1 : (mrcTimerTicks) k;
#else
	static const mrcTimerTicks ticks[MRC_ACK_TIMEOUT_MAX_EXP + 1] = {
#define MRC_TICKS(k) (mrcTimerTicks) ((1024.0 * (double) (1ull << (k))) / (MRC_TIMER_CLK_NS * MAX_QPS) + 1)
		MRC_TICKS(0),  MRC_TICKS(1),  MRC_TICKS(2),  MRC_TICKS(3),  MRC_TICKS(4),  MRC_TICKS(5),  MRC_TICKS(6),
		MRC_TICKS(7),  MRC_TICKS(8),  MRC_TICKS(9),  MRC_TICKS(10), MRC_TICKS(11), MRC_TICKS(12), MRC_TICKS(13),
		MRC_TICKS(14), MRC_TICKS(15), MRC_TICKS(16), MRC_TICKS(17), MRC_TICKS(18), MRC_TICKS(19), MRC_TICKS(20),
		MRC_TICKS(21), MRC_TICKS(22), MRC_TICKS(23), MRC_TICKS(24)
#undef MRC_TICKS
	};
	return ticks[k > MRC_ACK_TIMEOUT_MAX_EXP ? (ap_uint<5>) MRC_ACK_TIMEOUT_MAX_EXP : k];
#endif
}

struct event;
struct retransmission;

// Per-QP Local ACK Timeout configuration (Table 7-1)
struct mrcAckTimeoutCfg
{
	ap_uint<5> timeout;      // linear_ack_to = 1.024 us * 2^timeout
	ap_uint<3> linear;       // 0-7 retries at linear_ack_to
	ap_uint<5> exponential;  // 0-25 doubling retries, 25 = infinite
	mrcAckTimeoutCfg()
		: timeout(MRC_DEFAULT_ACK_TIMEOUT), linear(MRC_DEFAULT_LINEAR_RETRIES), exponential(MRC_DEFAULT_EXP_RETRIES) {}
	mrcAckTimeoutCfg(ap_uint<5> t, ap_uint<3> l, ap_uint<5> e)
		: timeout(t), linear(l), exponential(e > MRC_EXP_RETRIES_INFINITE ? (ap_uint<5>) MRC_EXP_RETRIES_INFINITE : e) {}
	// QP_CMD_SET_ACK_TIMEOUT: r_key[4:0] timeout, r_key[7:5] linear, r_key[12:8] exponential
	static mrcAckTimeoutCfg fromRkey(ap_uint<32> r)
	{
		return mrcAckTimeoutCfg(r(4, 0), r(7, 5), r(12, 8));
	}
};

// qp_ctrl -> transport_timer: a full setup (reset = true: default configuration, timer stopped, retries cleared)
// or a new configuration for a QP that is already set up (reset = false: only the configuration changes)
struct timerCfgReq
{
	ap_uint<16>      qpn;
	mrcAckTimeoutCfg cfg;
	bool             reset;
	timerCfgReq() {}
	timerCfgReq(ap_uint<16> qpn, mrcAckTimeoutCfg cfg, bool reset) : qpn(qpn), cfg(cfg), reset(reset) {}
};

struct transportTimerEntry
{
	mrcTimerTicks    time;
	ap_uint<6>       retries;  // Local ACK Timeouts since unack_psn last advanced, at most 7 + 25
	bool             active;
	mrcAckTimeoutCfg cfg;
};

// Timeout of the next wait after `retries` timeouts (Table 7-1): linear for the first transmission and the first
// `linear` retries, then doubling: exponential retry i = retries - linear - 1 waits linear_ack_to * 2^(i+1)
inline mrcTimerTicks mrcTimerValue(const mrcAckTimeoutCfg& cfg, ap_uint<6> retries)
{
#pragma HLS inline
	ap_uint<7> k = cfg.timeout;
	if (retries > cfg.linear)
		k += retries - cfg.linear;   // (i + 1) with i = retries - linear - 1
	return mrcAckTimeoutTicks(k > MRC_ACK_TIMEOUT_MAX_EXP ? (ap_uint<5>) MRC_ACK_TIMEOUT_MAX_EXP : (ap_uint<5>) k);
}

// rx_req_fsm -> transport_timer
//   stop = true:  nothing outstanding (or QP in ERROR), stop and clear the retries
//   stop = false, keepRetries = false: unack_psn advanced, restart at linear_ack_to and clear the retries (7.4.2)
//   stop = false, keepRetries = true:  the oldest outstanding packet was retransmitted after a NACK or SACK loss
//       detection: its timer goes back to the default value, not the exponential one (7.4.4), the retries stay
struct rxTimerUpdate
{
	ap_uint<16> qpn;
	bool stop;
	bool keepRetries;
	rxTimerUpdate() {}
	rxTimerUpdate(ap_uint<16> qpn, bool stop)
		:qpn(qpn), stop(stop), keepRetries(false) {}
	rxTimerUpdate(ap_uint<16> qpn, bool stop, bool keepRetries)
		:qpn(qpn), stop(stop), keepRetries(keepRetries) {}
};

/*
 * Local ACK Timeout (7.4.1, 7.4.2), one timer per QP
 * Started when a Write is sent (tx_hdr_ext), restarted when unack_psn advances and stopped when nothing is outstanding
 * (rx_req_fsm). On expiry: go-back-N retransmission from unack_psn and one more retry, or, once linear + exponential
 * retries are used up (and exponential is not 25 = infinite), the QP goes to ERROR (rx_req_fsm, same as RC, Table 6-11)
 */
template <int INSTID = 0>
void transport_timer(	
    stream<rxTimerUpdate>&	rx_req_fsm_2_transport_timer,
	stream<ap_uint<24> >&	tx_hdr_ext_2_transport_timer,
	stream<timerCfgReq>&	qp_ctrl_2_transport_timer,     // full setup / QP_CMD_SET_ACK_TIMEOUT (qp_ctrl)
	stream<retransmission>&	transport_timer_2_retransmitter,
	stream<ap_uint<16> >&	transport_timer_2_rx_req_fsm   // QPs whose Local ACK Timeout retry limit is exceeded
) {
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static transportTimerEntry transportTimerTable[MAX_QPS];
#if defined( __VITIS_HLS__)
	#pragma HLS bind_storage variable=transportTimerTable type=RAM_T2P impl=BRAM
	#pragma HLS aggregate  variable=transportTimerTable compact=bit
#else
	#pragma HLS RESOURCE variable=transportTimerTable core=RAM_T2P_BRAM
	#pragma HLS DATA_PACK variable=transportTimerTable
#endif

	#pragma HLS DEPENDENCE variable=transportTimerTable inter false

	static ap_uint<16>			tt_currPosition = 0;

	ap_uint<16> checkQP;
	static rxTimerUpdate tt_update;
	timerCfgReq cfgReq;
	ap_uint<24> setQP;
	transportTimerEntry entry;

	if (!qp_ctrl_2_transport_timer.empty())
	{
		qp_ctrl_2_transport_timer.read(cfgReq);
		if (cfgReq.qpn < MAX_QPS)
		{
			entry = transportTimerTable[cfgReq.qpn];
			entry.cfg = cfgReq.cfg;
			if (cfgReq.reset)
			{
				entry.time    = 0;
				entry.retries = 0;
				entry.active  = false;
			}
			transportTimerTable[cfgReq.qpn] = entry;
			std::cout << std::dec << "[transport_timer " << INSTID << "]: qp " << cfgReq.qpn << " timeout " << cfgReq.cfg.timeout
			          << " linear " << cfgReq.cfg.linear << " exponential " << cfgReq.cfg.exponential
			          << (cfgReq.reset ? " (setup)" : "") << std::endl;
		}
	}
	else if (!rx_req_fsm_2_transport_timer.empty())
	{
		rx_req_fsm_2_transport_timer.read(tt_update);
		entry = transportTimerTable[tt_update.qpn];
		if (!tt_update.stop)
		{
			if (!tt_update.keepRetries)
				entry.retries = 0;
			entry.time = mrcTimerValue(entry.cfg, 0);   // default value (7.4.4), never the exponential one
		}
		else
		{
			entry.time    = 0;
			entry.active  = false;
			entry.retries = 0;
		}
		transportTimerTable[tt_update.qpn] = entry;
	}
	else if (!tx_hdr_ext_2_transport_timer.empty())
    {
        // update transportTimerTable with new (timeout) time
        tx_hdr_ext_2_transport_timer.read(setQP);
        if ((setQP - 3 < tt_currPosition) && (tt_currPosition <= setQP))
        {
            tt_currPosition += 5;
        }
		entry = transportTimerTable[setQP];
        if (!entry.active)
        {
			// first transmission and the first `linear` retries wait linear_ack_to, later ones double it (Table 7-1)
			entry.time = mrcTimerValue(entry.cfg, entry.retries);
        }
        entry.active = true;
		transportTimerTable[setQP] = entry;
    }
    else
	{
        // perform round robin to check whether it has timed out
		checkQP = tt_currPosition;
        tt_currPosition++;
        if (tt_currPosition >= MAX_QPS)
        {
            tt_currPosition = 0;
        }

		//Get entry from table
		entry = transportTimerTable[checkQP];

        if (entry.active)
        {
            if (entry.time > 0 )
            {
                entry.time--;
            }
            else if (!transport_timer_2_retransmitter.full() && !transport_timer_2_rx_req_fsm.full())
            {
                entry.time = 0;
                entry.active = false;

				bool infinite = entry.cfg.exponential == MRC_EXP_RETRIES_INFINITE;
				ap_uint<6> limit = (ap_uint<6>) entry.cfg.linear + entry.cfg.exponential;
                if (infinite || entry.retries < limit)
                {
					// infinite mode: the counter stops where the timeout is already at its cap
					if (!infinite || entry.retries < (ap_uint<6>) (entry.cfg.linear + MRC_ACK_TIMEOUT_MAX_EXP))
						entry.retries++;
                    transport_timer_2_retransmitter.write(retransmission(checkQP));
					std::cout << std::dec << "[transport_timer " << INSTID << "]: qp " << checkQP << " Local ACK Timeout, retry "
					          << entry.retries << (infinite ? " (infinite)" : "") << std::endl;
                }
                else
                {
                    // retry limit exceeded: same as RC (Table 6-11), rx_req_fsm moves the QP to ERROR
					std::cout << std::dec << "[transport_timer " << INSTID << "]: qp " << checkQP << " Local ACK Timeout, "
					          << entry.retries << " retries used -> QP error" << std::endl;
                    transport_timer_2_rx_req_fsm.write(checkQP);
                }
            }
        }

		//write entry back
		transportTimerTable[checkQP] = entry;
	}
}
