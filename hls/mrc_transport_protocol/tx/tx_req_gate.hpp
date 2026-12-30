#pragma once

#include "../mrc_transport_protocol.hpp"

struct txReqGateEntry
{
	ap_uint<17> inflight; // packets let through and not cumulatively acknowledged yet (next_psn - unack_psn)
	ap_uint<16> mpr;      // max_psn_range in packets
	bool        open;     // QP in ERROR: let everything through, tx_req_wqe flushes it
};

// Packets a work request becomes on the wire (at least one, a zero-length Write is one packet)
inline ap_uint<17> txReqGatePackets(ap_uint<32> len)
{
#pragma HLS inline
	ap_uint<32> n = (len + PMTU - 1) / PMTU;   // PMTU is a power of 2: a shift
	return n == 0 ? (ap_uint<17>) 1 : n > 0xFFFF ? (ap_uint<17>) 0xFFFF : (ap_uint<17>) n;
}

/*
 * MPR window enforcement for new transmissions (7.4.4, 7.5.4)
 * No packet with PSN >= unack_psn + max_psn_range is transmitted: a work request whose packets would go past the window
 * is held here, before tx_req_wqe reads its payload, until rx_req_fsm reports that unack_psn advanced.
 *
 * Sits in front of tx_req_wqe rather than at PSN assignment (tx_hdr_bth): there it would also hold the ACKs,
 * SACKs and NACKs this endpoint owes its peer, which share the TX pipeline, and two endpoints each waiting for the other's
 * SACK could deadlock. The gate counts packets itself (inflight = packets let through - packets acknowledged) instead of
 * reading the PSN from state_table, because work requests let through may not have their PSN yet.
 *
 * Retransmissions do not pass here (they reuse PSNs inside the window). A held work request blocks the ones behind it,
 * of every QP, until its window opens: per-QP queues belong to the QP scheduler of the congestion control (8).
 *
 * state_table's QP events go through the gate on their way to tx_req_wqe: a full setup resets the QP's window,
 * ERROR opens it so that a held work request of that QP reaches tx_req_wqe and is flushed in error.
 */
template <int INSTID = 0>
void tx_req_gate(
	stream<txMeta>&        s_axis_sq_meta,
	stream<mprWindowUpd>&  rx_req_fsm_2_tx_req_gate,
	stream<qpStateEvent>&  state_table_2_tx_req_gate,
	stream<txMeta>&        tx_req_gate_2_tx_req_wqe_meta,
	stream<qpStateEvent>&  tx_req_gate_2_tx_req_wqe_evt
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	static txReqGateEntry table[MAX_QPS];
	// table read and written in every call: the last two writes are forwarded to the read, as in tx_req_wqe
#pragma HLS DEPENDENCE variable=table inter false
	static bool        lastValid[2] = {false, false};
	static ap_uint<16> lastQpn[2];
	static txReqGateEntry lastEntry[2];
#pragma HLS ARRAY_PARTITION variable=lastValid type=complete
#pragma HLS ARRAY_PARTITION variable=lastQpn type=complete
#pragma HLS ARRAY_PARTITION variable=lastEntry type=complete

	static bool   holding = false;
	static bool   reported = false;  // the hold of the current work request was logged
	static txMeta held;

	bool         wr = false;
	ap_uint<16>  q  = 0;
	txReqGateEntry e;

	qpStateEvent sev;
	mprWindowUpd upd;

	if (!state_table_2_tx_req_gate.empty())
	{
		state_table_2_tx_req_gate.read(sev);
		q = sev.qpn % MAX_QPS;
		e.inflight = 0;
		e.mpr      = MRC_MPR;     // only a QP with Dynamic MPR changes it: rx_req_fsm reports the responder's max_psn_range
		e.open     = sev.error;
		wr = true;
		tx_req_gate_2_tx_req_wqe_evt.write(sev);
		std::cout << std::hex << "[tx_req_gate " << INSTID << "]: qp " << sev.qpn << (sev.error ? " in ERROR, window open" : " set up, window reset")
		          << std::dec << std::endl;
	}
	else if (!rx_req_fsm_2_tx_req_gate.empty())
	{
		rx_req_fsm_2_tx_req_gate.read(upd);
		q = upd.qpn % MAX_QPS;
		e = (lastValid[0] && lastQpn[0] == q) ? lastEntry[0] : (lastValid[1] && lastQpn[1] == q) ? lastEntry[1] : table[q];
		e.inflight = (upd.acked >= e.inflight) ? (ap_uint<17>) 0 : (ap_uint<17>) (e.inflight - upd.acked);
		e.mpr      = upd.mpr;
		wr = true;
	}
	else if (holding)
	{
		q = held.qpn % MAX_QPS;
		e = (lastValid[0] && lastQpn[0] == q) ? lastEntry[0] : (lastValid[1] && lastQpn[1] == q) ? lastEntry[1] : table[q];
		mrcOpCode   op    = (mrcOpCode) (held.op_code | 0xC0);   // as tx_req_wqe: Coyote posts the RC operation code
		bool        sends = checkIfWrite(op);                     // what tx_req_wqe does not send uses no PSN
		ap_uint<17> n     = txReqGatePackets(held.len);
		// a work request larger than the whole window goes alone once everything before it is acknowledged
		if (!sends || e.open || e.inflight == 0 || (ap_uint<18>) (e.inflight + n) <= e.mpr)
		{
			if (sends && !e.open)
			{
				e.inflight += n;
				wr = true;
			}
			tx_req_gate_2_tx_req_wqe_meta.write(held);
			holding  = false;
			reported = false;
		}
		else if (!reported)
		{
			std::cout << std::dec << "[tx_req_gate " << INSTID << "]: qp " << held.qpn << " window full (" << e.inflight << " + " << n
			          << " > " << e.mpr << "), holding" << std::endl;
			reported = true;
		}
	}
	else if (!s_axis_sq_meta.empty())
	{
		s_axis_sq_meta.read(held);
		holding = true;   // checked in the next call, against the table entry read then
	}

	if (wr)
		table[q] = e;
	lastValid[1] = lastValid[0]; lastQpn[1] = lastQpn[0]; lastEntry[1] = lastEntry[0];
	lastValid[0] = wr;           lastQpn[0] = q;          lastEntry[0] = e;
}
