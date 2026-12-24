#pragma once

#include "../mrc_headers.hpp"
#include "../tables/state_table.hpp"

// Builds the state-dependent part of a SACK (7.5.2.2) and applies its side effects on the QP state:
// lowest_unsacked_psn rotates past the reported window and sack_trigger_cnt restarts (7.5.2)
// s must already hold the state after the current packet (bit 0 of s.bitmap = cack + 1)
inline sackEvent mrcMakeSack(rxStateRsp& s, ap_uint<24> qpn, ap_uint<24> cack)
{
#pragma HLS inline
	sackEvent e;
	if ((ap_int<24>)(s.maxRcvPsn - s.lowestUnsackedPsn) <= 64) // sack_base + 64 >= max_rcv_psn
		s.lowestUnsackedPsn = ((ap_int<24>)(s.maxRcvPsn - 64 - cack) > 0) ? (ap_uint<24>)(s.maxRcvPsn - 64) : cack;
	ap_uint<16> offset = s.lowestUnsackedPsn - cack;

	ap_uint<MRC_MPR + 1> map = (s.bitmap, ap_uint<1>(1)); // bit i = PSN cack + i, cack itself is received
	ap_uint<15> ooo = 0;
	for (int i = 0; i < MRC_MPR; i++)
	{
	#pragma HLS unroll
		ooo += s.bitmap[i];
	}

	e.qpn        = qpn;
	e.cack       = cack;
	e.sackOffset = offset;
	e.sackBitmap = map >> offset;
	e.oooCount   = ooo;
	e.rcvdBytes  = (s.rcvdBytes + 255) >> 8;

	s.lowestUnsackedPsn += 64;
	s.sackTriggerCnt     = 0;
	return e;
}

// Length errors 2) and 3) of Table 6-14, "Same as RC". In MRC every packet has a RETH, and its DMA length is the one
// of the whole message (Table 6-4): the payload is compared with the DMA length of the current packet (Table 6-14, note 3)
inline bool mrcBadLength(mrcOpCode op, ap_int<18> payLen, ap_uint<32> dmaLen)
{
#pragma HLS inline
	bool only   = op == MRC_RDMA_WRITE_ONLY  || op == MRC_RDMA_WRITE_ONLY_IMM;
	bool full   = op == MRC_RDMA_WRITE_FIRST || op == MRC_RDMA_WRITE_MIDDLE;
	bool middle = op == MRC_RDMA_WRITE_MIDDLE;
	bool last   = op == MRC_RDMA_WRITE_LAST  || op == MRC_RDMA_WRITE_LAST_IMM;
	if (payLen < 0) // shorter than its own headers
		return true;
	bool sizeOk = only ? payLen <= PMTU : full ? payLen == PMTU : (payLen >= 1 && payLen <= PMTU); // 3a, 3b, 3c
	// a MIDDLE has a FIRST before it and a LAST after it, so its message is longer than 2 PMTU
	bool dmaOk  = only ? (ap_uint<32>) payLen == dmaLen
	                   : dmaLen > (middle ? 2 * PMTU : PMTU) && (!last || (ap_uint<32>) payLen == ((dmaLen - 1) & (PMTU - 1)) + 1); // 2, PMTU is a power of 2
	bool portOk = dmaLen <= MRC_MAX_MSG_SIZE; // 4
	return !sizeOk || !dmaOk || !portOk;
}

template <int INSTID = 0>
void rx_ibh_fsm(
#ifdef DBG_IBV
    stream<psnPkg>&	m_axis_dbg,
#endif
	stream<ibhMeta>& metaIn, 					// contains op_code, partition_key, dest_qp, psn, validPSN, numPkg, ar, rtx, ts
	stream<rxUdpInfo>& udpInfoIn,				// length, entropy and ECN of the request
	stream<exhMeta>& exhMetaFifo,				// rqmsn, tx_timestamp
	stream<probeEvent>& probeIn,				// Reliability Probes to answer (7.4.6)
	stream<rxStateRsp>& stateTable_rsp,
	
	stream<rxStateReq>& stateTable_upd_req,
	stream<ibhMeta>& metaOut,
	stream<ackEvent>& ibhEventFifo,
	stream<sackEvent>& sackOut,					// every SACK of the responder
	stream<nackEvent>& nackOut,					// every NACK of the responder (7.5.3)
	stream<bool>& ibhDropFifo,
	stream<fwdPolicy>& ibhDropMetaFifo,
	ap_uint<32>& regInvalidPsnDropCount
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType{LOAD, PROCESS};
	static fsmStateType fsmState = LOAD;

	static ibhMeta meta;
	static exhMeta emeta;
	static bool isResponse;
	static ap_uint<32> droppedPackets = 0;
	rxStateRsp qpState;

	// trying to implement a cache, probably I should have tested the latency before
	//static bool        cacheValid = false; 
	//static ap_uint<16> cacheQp;
	//static rxStateRsp  cacheState;
	static bool        hit;

	static probeEvent probe;
	static bool isProbe;

	switch(fsmState)
	{
	case LOAD:
		//if (!stateTableInv.empty())
		//{
		//	if (stateTableInv.read() == cacheQp)
		//		cacheValid = false;
		//}
		//else if (!metaIn.empty() && !exhMetaFifo.empty())
		if (!metaIn.empty() && !exhMetaFifo.empty())
		{
			metaIn.read(meta);
			exhMetaFifo.read(emeta);
			isResponse = checkIfResponse(meta.op_code);
			//hit = cacheValid && cacheQp == meta.dest_qp(15, 0);
			//if (!hit)
				stateTable_upd_req.write(rxStateReq(meta.dest_qp, isResponse));
			isProbe = false;
			fsmState = PROCESS;
		}
		else if (!probeIn.empty())
		{
			probeIn.read(probe);
			stateTable_upd_req.write(rxStateReq(probe.qpn, false));
			isProbe = true;
			fsmState = PROCESS;
		}
		break;
	case PROCESS:
	{
		if (isProbe && !stateTable_rsp.empty())
		{
			stateTable_rsp.read(qpState);
			// answered with the current state, a probe consumes no PSN (7.4.6, 6.5.1)
			if (qpState.valid && probe.qpn < MAX_QPS)
			{
				sackEvent s    = mrcMakeSack(qpState, probe.qpn, qpState.epsn - 1);
				s.ackPsnOffset = probe.probeId;
				s.entropy      = probe.entropy;
				s.txTimestamp  = probe.txTimestamp;
				s.pr           = true;
				sackOut.write(s);
				stateTable_upd_req.write(rxStateReq(probe.qpn, qpState));
			}
			fsmState = LOAD;
		}
		else if (/*hit || */!isProbe && !stateTable_rsp.empty() && !udpInfoIn.empty())
		{
			//if (hit) 
			//	qpState = cacheState;
			//else 
				stateTable_rsp.read(qpState);
			
			rxUdpInfo udpInfo = udpInfoIn.read();
			ap_uint<16> udpLen = udpInfo.length;     

			ap_uint<24> d = meta.psn - qpState.epsn; // distance from epsn
			bool qpOk        	= qpState.valid && meta.dest_qp < MAX_QPS; // a QP that exists (all 24 bits)
			bool supported   	= checkIfWrite(meta.op_code) && qpOk;
			// a trimmed packet only gets reliability processing, never placement or semantic checks (7.5.3)
			bool trimmed     	= udpInfo.dscp == DSCP_TRIMMED || udpInfo.dscp == DSCP_TRIMMED_LASTHOP;
			bool trimNack    	= supported && trimmed && d < MRC_MPR && !qpState.bitmap[d]; // only a Write of a valid QP, others fall into !supported and are dropped
			bool newPsn      	= d < MRC_MPR && !qpState.bitmap[d] && !trimmed; // in the window, not received yet and not trimmed
			bool not_duplicate	= supported && newPsn;
			bool outOfWindow = d >= MRC_MPR && d <= 0x800000;

			// UDP + BTH + METH + TSETH? + RETH + ImmDt? + ICRC
			ap_uint<16> hdrLen = 8 + 12 + 4 + (meta.ts ? 4 : 0) + 16 + (checkIfImmDt(meta.op_code) ? 4 : 0) + 4;

			// only a request opcode of the MRC class ([7:5] = 0b110, Table 6-2) is the responder's business. Other classes are a packet header
			// violation and response opcodes (RC [4:0] 0x0D-0x12: READ responses, ACK, ATOMIC ACK) belong to the requestor, which does not
			// support them: both are silently dropped (Tables 6-11 and 6-14, "Same as RC")
			ap_uint<8> op       = meta.op_code;
			bool reqOpcode      = op(7, 5) == 0x6 && !(op(4, 0) >= 0x0D && op(4, 0) <= 0x12);

			// NAK Invalid Request, QP to ERROR, packet dropped. Only for a new PSN: duplicates are acknowledged before any other check
			bool badOpcode   	= qpOk && reqOpcode && !checkIfWrite(meta.op_code) && newPsn;                       // Table 6-14
			bool badLength   	= not_duplicate && mrcBadLength(meta.op_code, (ap_int<18>) udpLen - hdrLen - meta.padCnt, emeta.dmaLen); // Table 6-14
			// a WriteIMM whose ImmDt has no free slot: only RQMSN head .. head + MRC_MAX_WIMM - 1 fit in the ring (6.3.3)
			bool wimmLimit   	= checkIfImmDt(meta.op_code) && (ap_uint<16>)(emeta.rqmsn - qpState.rqmsn) >= MRC_MAX_WIMM; // Table 6-15
			bool invalidReq  	= badOpcode || (not_duplicate && (badLength || wimmLimit));
			// R_Key violation (Table 6-14, 6.2.2.2): wrong key, or [va, va + payload) not inside the QP's memory region.
			// A zero-length Write accesses no memory and is not checked. Invalid Request wins when both apply
			ap_int<18> payLen   = (ap_int<18>) udpLen - hdrLen - meta.padCnt;
			bool badAccess   	= not_duplicate && !invalidReq && emeta.dmaLen != 0
			                      && (!emeta.keyOk || (payLen > 0 && (ap_uint<32>) payLen > emeta.room));
			bool accepted    	= not_duplicate && !invalidReq && !badAccess;

			std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: epsn " << qpState.epsn
						<< ", psn " << meta.psn << ", bitmap " << qpState.bitmap << std::dec << std::endl;
#ifdef DBG_IBV
			ap_uint<8> dbgFlags;
			dbgFlags[7] = qpOk;
			dbgFlags[6] = trimmed;
			dbgFlags[5] = newPsn;
			dbgFlags[4] = not_duplicate;
			dbgFlags[3] = invalidReq;
			dbgFlags[2] = badAccess;
			dbgFlags[1] = accepted;
			dbgFlags[0] = outOfWindow;
			m_axis_dbg.write(psnPkg(meta.op_code, (meta.dest_qp(7, 0), meta.psn), qpState.epsn, dbgFlags));
#endif

			// isn’t meant to count real wire bytes
			// it’s an accounting value shared with the requestor’s congestion control, and what matters is that both ends compute exactly the same number per packet
			// a trimmed packet delivered no payload, and its udpLen is the length before trimming (7.5.5.2)
			if (!trimmed)
			{
				qpState.rcvdBytes      += udpLen + 40; // nominal_pktsize (8.3.1)
				qpState.sackTriggerCnt += (udpLen > hdrLen + 1024) ? (ap_uint<16>)(udpLen - hdrLen) : (ap_uint<16>)1024; // max(payload, MIN_ACK_PACKET_SIZE), at least 1024
			}

			bool noRecv = false;
			if (trimNack) // NACK TRIMMED / TRIMMED_LASTHOP and drop, the bitmap is not touched (7.5.3)
			{
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: trimmed psn " << meta.psn << ", NACK" << std::dec << std::endl;
				ap_uint<8> reason = udpInfo.dscp == DSCP_TRIMMED ? NACK_TRIMMED : NACK_TRIMMED_LASTHOP;
				nackOut.write(nackEvent(meta.dest_qp, meta.psn, reason, udpInfo.entropy, meta.rtx, emeta.txTimestamp, udpLen)); // udpLen: length before trimming
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(true, false));
			}
			else if (accepted) // packet is inside the window			
			{


				if (d >= (ap_uint<24>)(qpState.maxRcvPsn - qpState.epsn + 1))
					qpState.maxRcvPsn = meta.psn;

				qpState.bitmap[d(MRC_MPR_BITS - 1, 0)]  = 1;
				qpState.lastmap[d(MRC_MPR_BITS - 1, 0)] = (meta.op_code == MRC_RDMA_WRITE_LAST     || meta.op_code == MRC_RDMA_WRITE_ONLY ||
											meta.op_code == MRC_RDMA_WRITE_LAST_IMM || meta.op_code == MRC_RDMA_WRITE_ONLY_IMM);
				qpState.immmap[d(MRC_MPR_BITS - 1, 0)]  = checkIfImmDt(meta.op_code);

				ap_uint<MRC_MPR> mask = qpState.bitmap & ~(qpState.bitmap + 1); // bits below the lowest hole
				ap_uint<MRC_MPR_BITS + 1> n = 0;
				meta.msnInc = 0;
				meta.immInc = 0;
				ap_uint<16> recvsAvail = qpState.recvsPosted - qpState.recvsUsed;
				ap_uint<24> nakPsn     = meta.psn;
				for (int i = 0; i < MRC_MPR; i++)
				{
				#pragma HLS unroll
					// the first released WriteIMM with no receive WQE left is the one that fails (Table 6-15)
					if (mask[i] && qpState.immmap[i] && meta.immInc == recvsAvail)
						nakPsn = qpState.epsn + i;
					n           	+= mask[i];
					meta.msnInc 	+= (mask[i] & qpState.lastmap[i]);
					meta.immInc 	+= (mask[i] & qpState.immmap[i]);
				}

				qpState.epsn    += n;
				qpState.bitmap  >>= n;
				qpState.lastmap >>= n;
				qpState.immmap  >>= n;
				meta.cack = qpState.epsn - 1;
				meta.rqmsnHead = qpState.rqmsn; // state_table is the only owner of the ring head, imm_table gets it through meta
				qpState.rqmsn += meta.immInc;

				// AR handling (7.5.2): remember an AR until everything up to max_rcv_psn has arrived
				qpState.prevAr = qpState.prevAr || meta.ar;
				bool arDone    = qpState.prevAr && meta.cack == qpState.maxRcvPsn;
				qpState.prevAr = qpState.prevAr && !arDone;

				// Transport ACK (6.3.1 rule 4): every AR packet must be covered by the cack_psn of an ACK
				meta.ackReq  = (meta.ar && mrcPsnLE(meta.psn, meta.cack)) || arDone;
				// Reliability SACK (7.5.2)
				meta.sackReq = meta.ar || meta.rtx || udpInfo.ecn || arDone
				               || qpState.sackTriggerCnt > MRC_SACK_GEN_THRESHOLD /*|| n != 0*/;

				if ((ap_int<24>)(qpState.lowestUnsackedPsn - meta.cack) < 0)
					qpState.lowestUnsackedPsn = meta.cack;
				else if (n == 0 && !meta.sackReq && (ap_int<24>)(meta.psn - qpState.lowestUnsackedPsn) < 0)
					qpState.lowestUnsackedPsn = meta.psn;

				// each WriteIMM completed consumes a posted receive WQE. Without one: NAK Remote Operational Error, QP to ERROR,
				// packet dropped and none of its completions released (6.3.3, Table 6-15)
				noRecv = meta.immInc > recvsAvail;
				if (noRecv) // no WQE to consume
				{
					std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: " << meta.immInc << " WriteIMM completion(s) and " << recvsAvail
					          << " receive WQE(s), NAK remote operational error" << std::dec << std::endl;
					ibhEventFifo.write(ackEvent(meta.dest_qp, nakPsn, true, AETH_NAK_REMOTE_OP_ERR));
					ibhDropFifo.write(true);
					ibhDropMetaFifo.write(fwdPolicy(true, false));
					meta.ackReq = false;
					meta.sackReq = false;
				}
				else // there are enough receive WQEs to consume
				{
    				qpState.recvsUsed += meta.immInc;
					ibhDropFifo.write(false); 
					ibhDropMetaFifo.write(fwdPolicy(false, false));
				}
			}
			else if (invalidReq) // unsupported opcode, length error or inflight WriteIMM limit: NAK Invalid Request, QP to ERROR, packet dropped
			{
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: NAK invalid request, opcode " << badOpcode << " length " << badLength
				          << " wimm " << wimmLimit << " (rqmsn " << emeta.rqmsn << ", head " << qpState.rqmsn << ")" << std::dec << std::endl;
				ibhEventFifo.write(ackEvent(meta.dest_qp, meta.psn, true, AETH_NAK_INVALID_REQ));
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(true, false));
			}
			else if (badAccess) // R_Key violation: NAK Remote Access Error, QP to ERROR, packet dropped (nothing is written to memory)
			{
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: NAK remote access error, key ok " << emeta.keyOk
				          << " room " << emeta.room << " payload " << payLen << std::dec << std::endl;
				ibhEventFifo.write(ackEvent(meta.dest_qp, meta.psn, true, AETH_NAK_REMOTE_ACCESS));
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(true, false));
			}
			else if (!supported) // not a Write or invalid QP: silently drop it, the QP state is not touched
			{
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: unsupported opcode " << meta.op_code << " or invalid qp " << meta.dest_qp << ", dropped" << std::dec << std::endl;
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(true, false));
			}
			else if (!outOfWindow) 
			{
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: duplicate psn " << meta.psn << std::dec << std::endl;
				// drop counter increased
				droppedPackets++;
				regInvalidPsnDropCount = droppedPackets;
				// drop payload. The meta (with its ExHeader and length) goes on to rx_exh_fsm, which sends the Transport ACK with the MSN
				// of this cack: it reads msn_table in order, after the MSN update of the packet duplicated and before any later Write's
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(false, false));

				meta.cack    = qpState.epsn - 1;
				meta.sackReq = true; // 6.3.1 rule 5
				meta.ackReq  = true;
				meta.ackOnly = true;
				meta.msnInc  = 0;
				meta.immInc  = 0;
				meta.rqmsnHead = qpState.rqmsn; // not used (no completions), set like an accepted packet's
			}
			else // out of window (PSN >= ePSN + MPR or PSN <= ePSN - 2^23): silently dropped, no ACK/NACK, QP state untouched (6.3.1 rule 6)
				 // PSN_OOR_WINDOW (Table 7-3) is not sent: with a fixed MPR the requestor would only retransmit into a window that has not moved
			{
				//std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: out of window psn " << meta.psn << ", dropped" << std::dec << std::endl;
				std::cout << std::hex << "[RX IBH FSM " << INSTID << "]: out of window psn " << meta.psn << ", NACK" << std::dec << std::endl;
				droppedPackets++;
				regInvalidPsnDropCount = droppedPackets;
				// in case you understand you should not send, comment following line
				nackOut.write(nackEvent(meta.dest_qp, meta.psn, NACK_PSN_OOR_WINDOW, udpInfo.entropy, meta.rtx, emeta.txTimestamp));
				ibhDropFifo.write(true);
				ibhDropMetaFifo.write(fwdPolicy(true, false));
			}

			if ((supported || badOpcode) && !outOfWindow && !trimNack)
			{
				if (meta.sackReq)
				{
					sackEvent s    = mrcMakeSack(qpState, meta.dest_qp, meta.cack);
					s.ackPsnOffset = meta.psn - meta.cack;
					s.entropy      = udpInfo.entropy;
					s.m            = udpInfo.ecn ? SACK_M_SKIP : SACK_M_NONE;
					s.rtx          = meta.rtx;
					s.txTimestamp  = emeta.txTimestamp;
					sackOut.write(s);
				}
				if ((accepted && !noRecv) || meta.ackOnly)
					metaOut.write(meta);
				rxStateReq upd(meta.dest_qp, qpState); // probably not the cleanest way to wrap data
				upd.error = invalidReq || badAccess || noRecv;
				stateTable_upd_req.write(upd);
			}

			//cacheState = qpState;
			//cacheQp    = meta.dest_qp(15, 0);
			//cacheValid = true;
			fsmState   = LOAD;
		}
		break;
	}
	} // switch
}
