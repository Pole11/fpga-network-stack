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

#include "../../axi_utils.hpp"
#include "../mrc_transport_protocol.hpp"
#include <rocev2_config.hpp> //defines MAX_QPS

// take a look at section 7.5, table 7-5
struct stateTableEntry
{
	//window
	ap_uint<24> resp_epsn;
	ap_uint<24> resp_old_outstanding;

	// bit 0 is epsn
	ap_uint<MRC_MPR> resp_bitmap; // packets arrived
	ap_uint<MRC_MPR> resp_lastmap; // the packet is the last of its message (LAST or ONLY), used for the MSN inside the ACK (means how many messages are completed)
	ap_uint<MRC_MPR> resp_immmap; // the packet is the last of a WriteIMM message (LAST_IMM or ONLY_IMM)
	bool resp_prev_ar; // an AR arrived and the bitmap has not been empty since (there are still holes)
	
	ap_uint<24> resp_max_rcv_psn;
	ap_uint<24> resp_lowest_unsacked_psn;
	ap_uint<32> resp_rcvd_bytes;
	ap_uint<24> resp_sack_trigger_cnt;
	ap_uint<16> resp_rqmsn; // RQMSN of the oldest WriteIMM not completed yet: its ImmDt slot is the head of the ring (6.3.3). Single source of truth, imm_table gets it via ibhMeta.rqmsnHead
	// we need to split it because state table cannot reach II=1 if it read, modifies and writes the same variable in one clock cycle
	ap_uint<16> resp_recvs_posted; // receive WQEs posted by software since setup, written only by qp_interface
	ap_uint<16> resp_recvs_used;   // receive WQEs consumed since setup, written only by rx_ibh_fsm

	ap_uint<24> req_next_psn;
	ap_uint<24> req_old_unack;
	ap_uint<24> req_old_valid; //required? can be computed?

	ap_uint<3>	retryCounter;   // responder: RC NAK logic in rx_ibh_fsm
	// requestor reliability state, written only by rx_req_fsm (and qp_interface at setup)
	ap_uint<3>  req_retries;    // NACK retries since req_old_unack last advanced
	qpState     state;          // RESET until set up, READY_SEND (RTS) after a full setup, ERROR when the requestor gives up
};

struct ifStateReq
{
	ap_uint<16> qpn;
	qpState		newState;
	ap_uint<24> remote_psn;
	ap_uint<24> local_psn;
	bool 		selective_update_remote_psn;
	bool		post_recv; // set resp_recvs_posted to recvs (the new total, computed by qp_interface)
	ap_uint<16> recvs;
	bool		write;
	
	ifStateReq() {}
	ifStateReq(ap_uint<24> qpn)
		:qpn(qpn), post_recv(false), write(false) {}
	ifStateReq(ap_uint<16> qpn, qpState s, ap_uint<24> rpsn, ap_uint<24> lpsn)
		:qpn(qpn), newState(s), remote_psn(rpsn), local_psn(lpsn), selective_update_remote_psn(false), post_recv(false), write(true) {}
	ifStateReq(ap_uint<16> qpn, ap_uint<24> rpsn, bool selective_update_rpsn)
		:qpn(qpn), remote_psn(rpsn), selective_update_remote_psn(selective_update_rpsn), post_recv(false), write(true) {}
	ifStateReq(ap_uint<16> qpn, ap_uint<16> recvs)
		:qpn(qpn), selective_update_remote_psn(false), post_recv(true), recvs(recvs), write(true) {}
};

struct rxStateRsp
{
	//window
	ap_uint<24> epsn;
	ap_uint<24> oldest_outstanding_psn;
	ap_uint<24> max_forward; //used for reponses, page 346

	ap_uint<3>	retryCounter;

	ap_uint<MRC_MPR> bitmap;
	ap_uint<MRC_MPR> lastmap;
	ap_uint<MRC_MPR> immmap;
	bool prevAr;

	ap_uint<24> maxRcvPsn;
	ap_uint<24> lowestUnsackedPsn;
	ap_uint<32> rcvdBytes;
	ap_uint<24> sackTriggerCnt;
	ap_uint<16> rqmsn; // RQMSN of the oldest WriteIMM not completed yet: its ImmDt slot is the head of the ring (6.3.3)
	// we need to split it because state table cannot reach II=1 if it read, modifies and writes the same variable in one clock cycle
	ap_uint<16> recvsPosted;
	ap_uint<16> recvsUsed;
	bool valid; // the QP exists and has been set up

	rxStateRsp() {}
	rxStateRsp(ap_uint<24> epsn, ap_uint<24> old)
		:epsn(epsn), oldest_outstanding_psn(old), max_forward(0), retryCounter(0) {}
	rxStateRsp(ap_uint<24> epsn, ap_uint<24> old, ap_uint<24> maxf)
		:epsn(epsn), oldest_outstanding_psn(old), max_forward(maxf), retryCounter(0) {}
	rxStateRsp(ap_uint<24> epsn, ap_uint<24> old, ap_uint<24> maxf, ap_uint<3> rc)
		:epsn(epsn), oldest_outstanding_psn(old), max_forward(maxf), retryCounter(rc) {}
};

struct rxStateReq
{
	ap_uint<16> qpn;
	ap_uint<24> epsn;
	ap_uint<3>	retryCounter;
	bool		isResponse;
	bool		write;
	ap_uint<MRC_MPR> bitmap;
	ap_uint<MRC_MPR> lastmap;
	ap_uint<MRC_MPR> immmap;
	bool prevAr;
	ap_uint<24> maxRcvPsn;
	ap_uint<24> lowestUnsackedPsn;
	ap_uint<32> rcvdBytes;
	ap_uint<24> sackTriggerCnt;
	ap_uint<16> rqmsn;
	ap_uint<16> recvsUsed; // it now holds the full value instead of a delta
  	
	bool        error; // move the QP to ERROR (Responder Class C, Table 6-15)

	rxStateReq() :isResponse(false), write(false), recvsUsed(0), error(false) {}
	rxStateReq(ap_uint<24> qpn, bool isRsp)
		:qpn(qpn), isResponse(isRsp), write(false), recvsUsed(0), error(false) {}
	rxStateReq(ap_uint<16> qpn, const rxStateRsp& s)
    	:qpn(qpn), epsn(s.epsn), retryCounter(0x7), isResponse(false), write(true), bitmap(s.bitmap), lastmap(s.lastmap), immmap(s.immmap), prevAr(s.prevAr),
    	 maxRcvPsn(s.maxRcvPsn), lowestUnsackedPsn(s.lowestUnsackedPsn), rcvdBytes(s.rcvdBytes), sackTriggerCnt(s.sackTriggerCnt), rqmsn(s.rqmsn), recvsUsed(s.recvsUsed), error(false) {}
};

// ------------------------------------------------------------------------------------------------
// Requestor reliability state: rx_req_fsm (MRC control path) <-> state_table
//
// rx_req_fsm is the ONLY writer (qp_interface only initialises it).
//   unack_psn    = oldest unacknowledged PSN = last cumulatively acknowledged PSN + 1
//                  (left edge of the retransmission window, Table 7-4), stored in req_old_unack.
//                  Advanced by the cack_psn of SACKs and transport ACKs.
//   max_psn_sent = req_next_psn - 1 (req_next_psn is written by TX)
//   retries      = NACK retries since unack_psn last advanced (Table 7-3)
//   error        = request only: move the QP to ERROR (Class B, Table 6-12)
// ------------------------------------------------------------------------------------------------
struct reqStateReq
{
	ap_uint<16> qpn;
	ap_uint<24> unack_psn;
	ap_uint<3>  retries;
	bool        error;
	bool        write;
	reqStateReq() : write(false) {}
	reqStateReq(ap_uint<16> qpn)
		: qpn(qpn), unack_psn(0), retries(0), error(false), write(false) {}
	reqStateReq(ap_uint<16> qpn, ap_uint<24> unack, ap_uint<3> retries, bool error)
		: qpn(qpn), unack_psn(unack), retries(retries), error(error), write(true) {}
};

struct reqStateRsp
{
	ap_uint<24> unack_psn;
	ap_uint<24> max_psn_sent;
	ap_uint<3>  retries;
	bool        valid; // the QP is in READY_SEND (not RESET, not ERROR)
	reqStateRsp() {}
	reqStateRsp(ap_uint<24> unack, ap_uint<24> maxSent, ap_uint<3> retries, bool valid)
		: unack_psn(unack), max_psn_sent(maxSent), retries(retries), valid(valid) {}
};

struct txStateReq
{
	ap_uint<16> qpn;
	ap_uint<24> psn;
	bool		write;
	txStateReq() :write(false) {}
	txStateReq(ap_uint<24> qpn)
		:qpn(qpn), write(false) {}
	txStateReq(ap_uint<16> qpn, ap_uint<24> psn)
		:qpn(qpn), psn(psn), write(true) {}
};

template <int INSTID>
void state_table(	hls::stream<rxStateReq>& rxIbh2stateTable_upd_req,
					hls::stream<reqStateReq>& rxCtrl2stateTable_upd_req,
					hls::stream<txStateReq>& txIbh2stateTable_upd_req,
					hls::stream<ifStateReq>& qpi2stateTable_upd_req,
					hls::stream<rxStateRsp>& stateTable2rxIbh_rsp,
					hls::stream<reqStateRsp>& stateTable2rxCtrl_rsp,
					hls::stream<stateTableEntry>& stateTable2txIbh_rsp,
					hls::stream<stateTableEntry>& stateTable2qpi_rsp,
					hls::stream<qpStateEvent>& stateTable2evt,
					hls::stream<qpStateEvent>& m_axis_qp_state);


template <int INSTID = 0>
void state_table(		
	hls::stream<rxStateReq>& rxIbh2stateTable_upd_req,
	hls::stream<reqStateReq>& rxCtrl2stateTable_upd_req,
	hls::stream<txStateReq>& txIbh2stateTable_upd_req,
	hls::stream<ifStateReq>& qpi2stateTable_upd_req,
	hls::stream<rxStateRsp>& stateTable2rxIbh_rsp,
	hls::stream<reqStateRsp>& stateTable2rxCtrl_rsp,
	hls::stream<stateTableEntry>& stateTable2txIbh_rsp,
	hls::stream<stateTableEntry>& stateTable2qpi_rsp,
	hls::stream<qpStateEvent>& stateTable2evt, // QP entered ERROR / full setup: flush its work requests (local_req_handler, retransmitter)
	hls::stream<qpStateEvent>& m_axis_qp_state // the same events, for the host (cnfg_slave): is the QP in ERROR or not
	//hls::stream<ap_uint<16> >& stateTable2rxIbh_inv // invalidate cache line
) {
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static stateTableEntry state_table[MAX_QPS];
#if defined( __VITIS_HLS__)
	#pragma HLS bind_storage variable=state_table type=RAM_2P impl=BRAM
#else
	#pragma HLS RESOURCE variable=state_table core=RAM_2P_BRAM
#endif

	rxStateReq rxRequest;
	reqStateReq ctrlRequest;
	txStateReq txRequest;
	ifStateReq ifRequest;

	if (!rxIbh2stateTable_upd_req.empty())
	{
		rxIbh2stateTable_upd_req.read(rxRequest);
		// Since step B rx_ibh_fsm only handles requests: the isResponse branches below are
		// unreachable (cleanup)
		// todo cleanup !!! not all, but just the isResponse branches
		if (rxRequest.write && rxRequest.qpn < MAX_QPS)
		{
			if (rxRequest.isResponse)
			{
				state_table[rxRequest.qpn].req_old_unack = rxRequest.epsn;
			}
			else
			{
				state_table[rxRequest.qpn].resp_epsn = rxRequest.epsn;
				state_table[rxRequest.qpn].retryCounter = rxRequest.retryCounter;
				//state_table[rxRequest.qpn].sendNAK = rxRequest.epsn;
				state_table[rxRequest.qpn].resp_bitmap  = rxRequest.bitmap;
				state_table[rxRequest.qpn].resp_lastmap = rxRequest.lastmap;
				state_table[rxRequest.qpn].resp_immmap  = rxRequest.immmap;
				state_table[rxRequest.qpn].resp_prev_ar = rxRequest.prevAr;
				state_table[rxRequest.qpn].resp_max_rcv_psn         = rxRequest.maxRcvPsn;
				state_table[rxRequest.qpn].resp_lowest_unsacked_psn = rxRequest.lowestUnsackedPsn;
				state_table[rxRequest.qpn].resp_rcvd_bytes          = rxRequest.rcvdBytes;
				state_table[rxRequest.qpn].resp_sack_trigger_cnt    = rxRequest.sackTriggerCnt;
				state_table[rxRequest.qpn].resp_rqmsn               = rxRequest.rqmsn;
				state_table[rxRequest.qpn].resp_recvs_used          = rxRequest.recvsUsed; // plain write: rx_ibh_fsm is the only writer
  				if (rxRequest.error)
  				{
  					if (state_table[rxRequest.qpn].state != ERROR) {
  						stateTable2evt.write(qpStateEvent(rxRequest.qpn, true));
  						m_axis_qp_state.write(qpStateEvent(rxRequest.qpn, true));
  					}
  					state_table[rxRequest.qpn].state                = ERROR; // incoming packets are dropped from now on
  				}
			}
		}
		else if (!rxRequest.write)   
		{
			stateTableEntry entry = state_table[rxRequest.qpn % MAX_QPS];
			if (rxRequest.isResponse)
			{
				stateTable2rxIbh_rsp.write(rxStateRsp(entry.req_old_unack, entry.req_old_valid, entry.req_next_psn-1));
			}
			else
			{
				// here there is the mapping of resp_old_outstanding and oldest_outstanding_psn
				rxStateRsp rsp(entry.resp_epsn, entry.resp_old_outstanding, entry.resp_epsn, entry.retryCounter);
				rsp.bitmap  = entry.resp_bitmap;
				rsp.lastmap = entry.resp_lastmap;
				rsp.immmap  = entry.resp_immmap;
				rsp.prevAr = entry.resp_prev_ar;
				rsp.maxRcvPsn         = entry.resp_max_rcv_psn;
				rsp.lowestUnsackedPsn = entry.resp_lowest_unsacked_psn;
				rsp.rcvdBytes         = entry.resp_rcvd_bytes;
				rsp.sackTriggerCnt    = entry.resp_sack_trigger_cnt;
				rsp.rqmsn = entry.resp_rqmsn;
				rsp.recvsPosted       = entry.resp_recvs_posted;
				rsp.recvsUsed         = entry.resp_recvs_used;
				rsp.valid             = entry.state == READY_SEND && rxRequest.qpn < MAX_QPS;
				stateTable2rxIbh_rsp.write(rsp);
			}
		}
	}
	else if (!rxCtrl2stateTable_upd_req.empty())
	{
		rxCtrl2stateTable_upd_req.read(ctrlRequest);
		if (ctrlRequest.write && ctrlRequest.qpn < MAX_QPS)
		{
			state_table[ctrlRequest.qpn].req_old_unack = ctrlRequest.unack_psn;
			state_table[ctrlRequest.qpn].req_retries   = ctrlRequest.retries;
			if (ctrlRequest.error)
			{
				if (state_table[ctrlRequest.qpn].state != ERROR) {
					stateTable2evt.write(qpStateEvent(ctrlRequest.qpn, true));
					m_axis_qp_state.write(qpStateEvent(ctrlRequest.qpn, true));
				}
				state_table[ctrlRequest.qpn].state     = ERROR; // 7.4.2, 7.5.3, Table 7-3: incoming packets are dropped from now on
			}
		}
		else if (!ctrlRequest.write)
		{
			stateTableEntry entry = state_table[ctrlRequest.qpn % MAX_QPS];
			stateTable2rxCtrl_rsp.write(reqStateRsp(entry.req_old_unack, entry.req_next_psn - 1,
			                                        entry.req_retries, entry.state == READY_SEND && ctrlRequest.qpn < MAX_QPS));
		}
	}
	else if (!txIbh2stateTable_upd_req.empty())
	{
		txIbh2stateTable_upd_req.read(txRequest);
		if (txRequest.write && txRequest.qpn < MAX_QPS)
		{
			state_table[txRequest.qpn].req_next_psn = txRequest.psn;
		}
		else if (!txRequest.write)
		{
			stateTable2txIbh_rsp.write(state_table[txRequest.qpn % MAX_QPS]);
		}
	}
	else if (!qpi2stateTable_upd_req.empty())
	{
		qpi2stateTable_upd_req.read(ifRequest);
		if (ifRequest.write && ifRequest.qpn < MAX_QPS)
		{
			std::cout << std::hex << "[STATE TABLE " << INSTID << "]: setup new connection, psn " << ifRequest.remote_psn << std::endl;
			if (ifRequest.post_recv) { // receive WQEs posted by software: recvs is the new total, qp_interface is the only writer
				state_table[ifRequest.qpn].resp_recvs_posted = ifRequest.recvs;
			} else if (!ifRequest.selective_update_remote_psn) {
				state_table[ifRequest.qpn].resp_epsn = ifRequest.local_psn;
				state_table[ifRequest.qpn].resp_old_outstanding = ifRequest.local_psn;
				state_table[ifRequest.qpn].req_next_psn = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_old_unack = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_old_valid = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_retries = 0;
				state_table[ifRequest.qpn].retryCounter = 0xF;
				
				state_table[ifRequest.qpn].resp_bitmap  = 0;
				state_table[ifRequest.qpn].resp_lastmap = 0;
				state_table[ifRequest.qpn].resp_immmap  = 0;
				state_table[ifRequest.qpn].resp_prev_ar = false;

				state_table[ifRequest.qpn].resp_max_rcv_psn         = ifRequest.local_psn - 1;
				state_table[ifRequest.qpn].resp_lowest_unsacked_psn = ifRequest.local_psn - 1;
				state_table[ifRequest.qpn].resp_rcvd_bytes          = 0;
				state_table[ifRequest.qpn].resp_sack_trigger_cnt    = 0;
				state_table[ifRequest.qpn].resp_rqmsn               = 1; // like msn_table: the first WriteIMM has RQMSN 1
				state_table[ifRequest.qpn].resp_recvs_posted = 0;
				state_table[ifRequest.qpn].resp_recvs_used   = 0;
				//stateTable2rxIbh_inv.write(ifRequest.qpn);
				state_table[ifRequest.qpn].state = READY_SEND; // Coyote always sends new_state = 0: a full setup is the move to RTS
				stateTable2evt.write(qpStateEvent(ifRequest.qpn, false)); // what is left of the old connection is flushed
				m_axis_qp_state.write(qpStateEvent(ifRequest.qpn, false));
			} else {
				state_table[ifRequest.qpn].req_next_psn = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_old_unack = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_old_valid = ifRequest.remote_psn;
				state_table[ifRequest.qpn].req_retries = 0;
			}
			//state_table[ifRequest.qpn].sendNAK = false;

			//state_table[ifRequest.qpn].r_key = ifRequest.r_key;
			//state_table[ifRequest.qpn].virtual_address = ifRequest.virtual_address;
		}
		else if (!ifRequest.write)
		{
			stateTable2qpi_rsp.write(state_table[ifRequest.qpn % MAX_QPS]);
		}
	}

}
