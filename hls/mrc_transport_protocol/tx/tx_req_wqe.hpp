#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../reliability/retransmitter/retransmitter_types.hpp"
#include "../state/mr_table.hpp"

// Per QP state of the work request being sent, see tx_req_wqe
struct txWrState
{
	ap_uint<32> dmaLen;	// RETH DMA length of the work request being sent
	ap_uint<16> msgs;	// messages started before it: its MSN is msgs + 1
	ap_uint<16> imms;	// WRITEs with immediate sent: the next one has RQMSN imms + 1
};

// Takes the work requests of the host (s_axis_sq_meta, through tx_req_gate) and the retransmissions of the retransmitter.
// For each WRITE it starts the memory read of the payload and sends the packet meta to tx_sched.
// Work requests of a QP in ERROR, or that MRC does not support, are completed in error and not sent
template <int INSTID = 0>
void tx_req_wqe(
	stream<txMeta>& tx_req_gate_2_tx_req_wqe_meta,
#ifdef RETRANS_EN
	stream<retransEvent>& retransmitter_2_tx_req_wqe,
	stream<retransAddrLen>& tx_req_wqe_2_retrans_insert_merge,
#endif
	stream<memCmdInternal>& tx_req_wqe_2_tx_req_mem_read,          // memory read of the payload (tx_req_mem_read)
	stream<event>& tx_req_wqe_2_tx_sched,              // packet to send (tx_sched)
	stream<wqeErr>& tx_req_wqe_2_rx_req_fsm,                  // work request not sent: Local Operation Error - WQE / Local Memory Protection Error (Table 6-11)
	stream<ap_uint<16> >& tx_req_wqe_2_lmr_table,            // local source buffer lookup, one per new Write work request
	stream<mrEntry>& lmr_table_2_tx_req_wqe,
	stream<qpStateEvent>& tx_req_gate_2_tx_req_wqe_evt,           // QP entered ERROR / full setup (state_table, through tx_req_gate)
#ifdef RETRANS_EN
	stream<qpStateEvent>& tx_req_wqe_2_retransmitter,        // forwarded to the retransmitter once applied here
#endif
	stream<retransRdInit>& tx_req_wqe_2_rx_req_out,           // work requests completed in error without being sent (rx_req_out)
	ap_uint<32>& regRetransCount)
{
#pragma HLS inline off
#pragma HLS pipeline II=1

	static txMeta meta;

	event ev;
	retransEvent rev;
    static ap_uint<32> retransCount = 0;
	static bool checking = false; // waiting for the local region of meta.qpn
	// QPs in ERROR: their new work requests are not sent, they complete in error at once ("flushed in error", 10.7.2).
	// Set by a local error here or by state_table, cleared by a full setup of the QP
	static ap_uint<1> qpErr[MAX_QPS];
	// II = 1 with a read-after-write between close calls: one write per call (errWr), and the last two writes are kept in
	// lastErr*[0] (previous call) and lastErr*[1] (the one before) and forwarded to the read, so the table itself has no
	// dependence and the pipeline can have up to 3 stages
#pragma HLS DEPENDENCE variable=qpErr inter false
	static bool        lastErrValid[2] = {false, false};
	static ap_uint<16> lastErrQpn[2];
	static ap_uint<1>  lastErrVal[2];
#pragma HLS ARRAY_PARTITION variable=lastErrValid type=complete
#pragma HLS ARRAY_PARTITION variable=lastErrQpn type=complete
#pragma HLS ARRAY_PARTITION variable=lastErrVal type=complete
	// the local region is checked in two calls: the response is registered with its end (base + len) in the first, compared
	// in the second, so the FIFO read, the add and the compares are not in the same cycle
	static bool        lmrHave = false;
	static bool        lmrValid;
	static ap_uint<64> lmrBase, lmrEnd;
	bool        errWr = false;
	ap_uint<16> errQpn;
	ap_uint<1>  errVal;
	qpStateEvent sev;

	// Per QP state of the work request being sent (6.2.2.2, 6.2.2.4). Coyote posts one txMeta per packet, so the METH
	// counters and the DMA length of the whole work request (known only on its FIRST packet) are kept here.
	// Same scheme as qpErr: one write per call (wrsWr), the last two writes forwarded to the read
	static txWrState wrState[MAX_QPS];
#pragma HLS DEPENDENCE variable=wrState inter false
	static bool        lastWrsValid[2] = {false, false};
	static ap_uint<16> lastWrsQpn[2];
	static txWrState   lastWrsVal[2];
#pragma HLS ARRAY_PARTITION variable=lastWrsValid type=complete
#pragma HLS ARRAY_PARTITION variable=lastWrsQpn type=complete
#pragma HLS ARRAY_PARTITION variable=lastWrsVal type=complete
	static mrcReqInfo  req;		// METH, RETH DMA length and ImmDt of meta, set when meta is read
	static txWrState   wrsNext;	// wrState of meta.qpn once meta is sent
	bool        wrsWr = false;
	ap_uint<16> wrsQpn;
	txWrState   wrsVal;

	if (checking)
	{
		if (!lmrHave)
		{
			if (!lmr_table_2_tx_req_wqe.empty())
			{
				mrEntry lmr = lmr_table_2_tx_req_wqe.read();
				lmrValid = lmr.valid;
				lmrBase  = lmr.base;
				lmrEnd   = (ap_uint<64>) lmr.base + lmr.len;
				lmrHave  = true;
			}
		}
		else
		{
			// laddr[63:48] carries Coyote routing (dst, strm), the address is [47:0]. A zero-length Write reads nothing
			ap_uint<64> start  = meta.laddr(47, 0);
			ap_uint<64> end    = start + meta.len;
			bool        inside = !lmrValid || meta.len == 0 || (start >= lmrBase && end <= lmrEnd);
			if (inside)
			{
				tx_req_wqe_2_tx_sched.write(event(meta.op_code, meta.qpn, meta.raddr, meta.len, req));
				tx_req_wqe_2_tx_req_mem_read.write(memCmdInternal(meta.op_code, meta.qpn, meta.laddr, meta.len, meta.host, PKG_NR, meta.offs));
#ifdef RETRANS_EN
				tx_req_wqe_2_retrans_insert_merge.write(retransAddrLen(meta.laddr, meta.raddr, meta.len, meta.lst, meta.offs, meta.host, req));
#endif
				wrsWr = true; wrsQpn = meta.qpn % MAX_QPS; wrsVal = wrsNext;
			}
			else // Local Memory Protection Error, Class B (Table 6-11): no read, nothing sent
			{
				std::cout << std::hex << "[tx_req_wqe " << INSTID << "]: local buffer " << start << " + " << meta.len
				          << " outside the region of qp " << meta.qpn << " -> QP error" << std::dec << std::endl;
				tx_req_wqe_2_rx_req_fsm.write(wqeErr(meta.qpn, true));
				tx_req_wqe_2_rx_req_out.write(retransRdInit(meta.qpn, 0, meta.laddr, meta.lst, meta.host, 1, 0));
				errWr = true; errQpn = meta.qpn % MAX_QPS; errVal = 1; // the rest of this work request and the next ones are flushed
			}
			checking = false;
			lmrHave  = false;
		}
	}
	else if (!tx_req_gate_2_tx_req_wqe_evt.empty())
	{
		tx_req_gate_2_tx_req_wqe_evt.read(sev);
		errWr = true; 
		errQpn = sev.qpn % MAX_QPS; 
		errVal = sev.error;
		if (!sev.error) // full setup: MSN and RQMSN start again from 1
		{
			wrsWr = true; wrsQpn = sev.qpn % MAX_QPS;
			wrsVal.dmaLen = 0; wrsVal.msgs = 0; wrsVal.imms = 0;
		}
#ifdef RETRANS_EN
		tx_req_wqe_2_retransmitter.write(sev); // after this point no new work request of a QP in ERROR reaches the retransmitter
#endif
		std::cout << std::hex << "[tx_req_wqe " << INSTID << "]: qp " << sev.qpn << (sev.error ? " in ERROR" : " set up again")
		          << std::dec << std::endl;
	}
#ifdef RETRANS_EN
	else if (!retransmitter_2_tx_req_wqe.empty())
	{
		retransmitter_2_tx_req_wqe.read(rev);
		tx_req_wqe_2_tx_sched.write(event(rev.op_code, rev.qpn, rev.remoteAddr, rev.length, rev.psn, rev.req)); // same headers as the first time

		retransCount++;
		regRetransCount = retransCount;

		std::cout << std::dec << "[tx_req_wqe " << INSTID << "]: retransmission: length: " << rev.length << ", local addr: " << std::hex << rev.localAddr << ", remote address: " << rev.remoteAddr << ", psn: " << rev.psn << ", op code: " << rev.op_code << ", qpn: " << rev.qpn << std::endl;

		tx_req_wqe_2_tx_req_mem_read.write(memCmdInternal(rev.op_code, rev.qpn, rev.localAddr, rev.length, PKG_INT, PKG_R, rev.offs));
	}
#endif
	else if (!tx_req_gate_2_tx_req_wqe_meta.empty())
	{
		tx_req_gate_2_tx_req_wqe_meta.read(meta);
		meta.op_code = (mrcOpCode) (meta.op_code | 0xC0); // Coyote posts the 5-bit RC operation code (as for ib_transport_protocol): add the MRC transport class

		std::cout << std::dec << "[tx_req_wqe " << INSTID << "]: opcode: " << meta.op_code <<
			", transmission: length: " << std::dec << meta.len << ", local addr: " << std::hex << meta.laddr << ", remote address: " << meta.raddr << ", last: " << meta.lst << std::endl;

		bool isRead = (meta.op_code & 0x1F) == 0x0C; // RC_RDMA_READ_REQUEST
		ap_uint<16> q = meta.qpn % MAX_QPS;
		ap_uint<1>  inErr = (lastErrValid[0] && lastErrQpn[0] == q) ? lastErrVal[0] :
		                    (lastErrValid[1] && lastErrQpn[1] == q) ? lastErrVal[1] : qpErr[q];
		if (inErr)
		{
			// QP in ERROR: not sent, completed in error ("flushed in error")
			std::cout << std::hex << "[tx_req_wqe " << INSTID << "]: qp " << meta.qpn << " in ERROR, work request flushed"
			          << std::dec << std::endl;
			tx_req_wqe_2_rx_req_out.write(retransRdInit(meta.qpn, 0, meta.laddr, meta.lst, meta.host, 1, isRead));
		}
		else if (checkIfWrite(meta.op_code)) // WRITE FIRST, MIDDLE, LAST, ONLY, LAST and ONLY with immediate
		{
			txWrState ws = (lastWrsValid[0] && lastWrsQpn[0] == q) ? lastWrsVal[0] :
			               (lastWrsValid[1] && lastWrsQpn[1] == q) ? lastWrsVal[1] : wrState[q];
			bool first = meta.op_code == MRC_RDMA_WRITE_FIRST;
			bool only  = meta.op_code == MRC_RDMA_WRITE_ONLY || meta.op_code == MRC_RDMA_WRITE_ONLY_IMM;
			bool imm   = checkIfImmDt(meta.op_code);
			// DMA length of the whole work request (6.2.2.2): an ONLY is all of it, a FIRST carries it in txMeta.imm
			// (a FIRST has no ImmDt), MIDDLE and LAST take it from their FIRST
			ap_uint<32> dmaLen = only ? meta.len : first ? meta.imm : ws.dmaLen;
			req = mrcReqInfo(dmaLen, ws.msgs + 1, ws.imms + 1, imm ? meta.imm : (ap_uint<32>) 0);
			wrsNext.dmaLen = dmaLen;
			wrsNext.msgs   = ws.msgs + (meta.op_code == MRC_RDMA_WRITE_LAST || only || imm); // the message ends with this packet
			wrsNext.imms   = ws.imms + imm;
			// sent once the local source buffer is checked
			tx_req_wqe_2_lmr_table.write(meta.qpn);
			checking = true;
		}
		else // MRC only supports RDMA Write (6.2.2): READ, SEND, ... are a Local Operation Error - WQE, Class B
		{
			std::cout << "[tx_req_wqe " << INSTID << "]: unsupported opcode " << meta.op_code << " -> QP error" << std::endl;
			tx_req_wqe_2_rx_req_fsm.write(wqeErr(meta.qpn, false));
			tx_req_wqe_2_rx_req_out.write(retransRdInit(meta.qpn, 0, meta.laddr, meta.lst, meta.host, 1, isRead));
			errWr = true; errQpn = q; errVal = 1;
		}
	}

	if (wrsWr)
		wrState[wrsQpn] = wrsVal;
	lastWrsValid[1] = lastWrsValid[0]; lastWrsQpn[1] = lastWrsQpn[0]; lastWrsVal[1] = lastWrsVal[0];
	lastWrsValid[0] = wrsWr;           lastWrsQpn[0] = wrsQpn;        lastWrsVal[0] = wrsVal;

	if (errWr)
		qpErr[errQpn] = errVal;
	lastErrValid[1] = lastErrValid[0]; lastErrQpn[1] = lastErrQpn[0]; lastErrVal[1] = lastErrVal[0];
	lastErrValid[0] = errWr;           lastErrQpn[0] = errQpn;        lastErrVal[0] = errVal;
}
