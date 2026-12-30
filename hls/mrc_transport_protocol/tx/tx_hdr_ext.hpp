#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/msn_table.hpp"

// One word of a request header, keep trimmed on its last word. Returns true on the last word
template <int WIDTH, int SIZE>
inline bool mrcReqHeaderWord(MrcReqExHeader<WIDTH, SIZE>& h, net_axis<WIDTH>& w)
{
#pragma HLS inline
	w.data = 0;
	ap_uint<8> remaining = h.consumeWord(w.data);
	w.last = (remaining == 0);
	w.keep = ~0;
	if (w.last && (SIZE % WIDTH) != 0)
		w.keep = lenToKeep((SIZE % WIDTH) / 8);
	return w.last;
}

// Builds the header that follows the BTH: METH, TSETH, RETH (and ImmDt) for a WRITE, AETH for an ACK, SACK or NACK header.
// Also gives the UDP length of the packet to tx_out_meta
template <int WIDTH, int INSTID = 0>
void tx_hdr_ext(
	stream<event>& tx_sched_2_tx_hdr_ext_meta,
	stream<sackEvent>& tx_sched_2_tx_hdr_ext_sack,              // fields of the SACK, one per MRC_SACK event
	stream<nackEvent>& tx_sched_2_tx_hdr_ext_nack,              // fields of the NACK, one per MRC_NACK event
	stream<txMsnRsp>& msn_table_2_tx_hdr_ext,
	stream<ap_uint<16> >& tx_hdr_ext_2_msn_table,
	stream<ap_uint<16> >& tx_hdr_ext_2_conn_table,  // MRC_SACK and MRC_NACK only: remote QPN for spdcid
	stream<ap_uint<24> >& conn_table_2_tx_hdr_ext,
	stream<ap_uint<16> >& tx_hdr_ext_2_tx_out_meta,
	stream<txPacketInfo>& tx_hdr_ext_2_tx_payload_append_info,
#ifdef RETRANS_EN
	stream<ap_uint<24> >& tx_hdr_ext_2_transport_timer,
#endif
	stream<net_axis<WIDTH> >& tx_hdr_ext_2_tx_payload_append_data
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum ge_fsmStateType {META, GET_MSN, PROCESS};
	static ge_fsmStateType ge_state = META;
	static event meta;
	net_axis<WIDTH> sendWord;
	static RdmaExHeader<WIDTH> rdmaHeader;
	static AckExHeader<WIDTH>  ackHeader;
	static SackExHeader<WIDTH> sackHeader;
	static NackExHeader<WIDTH> nackHeader;
	static MrcReqExHeader<WIDTH, MRC_REQ_HDR_SIZE>     reqHeader;	// METH [TSETH] RETH
	static MrcReqExHeader<WIDTH, MRC_REQ_IMM_HDR_SIZE> reqImmHeader;	// METH [TSETH] RETH ImmDt
	// TSETH clock: counts the calls, one per cycle (6.2.2.3, resolution set by MRC_TS_SHIFT)
	static ap_uint<16 + MRC_TS_SHIFT> tsCycles = 0;
	tsCycles++;
	static bool metaWritten;
	static txMsnRsp msnMeta;
	ap_uint<16> udpLen;
	txPacketInfo info;

	switch(ge_state)
	{
	case META:
		if (!tx_sched_2_tx_hdr_ext_meta.empty())
		{
			rdmaHeader.clear();
			ackHeader.clear();

			tx_sched_2_tx_hdr_ext_meta.read(meta);
			metaWritten = false;
			tx_hdr_ext_2_msn_table.write(meta.qpn);
			if (meta.op_code == MRC_SACK || meta.op_code == MRC_NACK)
				tx_hdr_ext_2_conn_table.write(meta.qpn);
			ge_state = GET_MSN;
#ifdef RETRANS_EN
			// start the retransmission timer of the QP
			if (checkIfWrite(meta.op_code))
			{
				tx_hdr_ext_2_transport_timer.write(meta.qpn);
			}
#endif
		}
		break;
	case GET_MSN:
		if (!msn_table_2_tx_hdr_ext.empty() && (meta.op_code != MRC_SACK || (!tx_sched_2_tx_hdr_ext_sack.empty() && !conn_table_2_tx_hdr_ext.empty()))
		                                && (meta.op_code != MRC_NACK || (!tx_sched_2_tx_hdr_ext_nack.empty() && !conn_table_2_tx_hdr_ext.empty())))
		{
			msn_table_2_tx_hdr_ext.read(msnMeta);
			if (checkIfWrite(meta.op_code))
			{
				// every WRITE packet: METH, TSETH, RETH with its own VA and the DMA length of the whole work request (6.2.2)
				ap_uint<16> ts = tsCycles(16 + MRC_TS_SHIFT - 1, MRC_TS_SHIFT);
				reqHeader.clear();
				reqHeader.setRawHeader(0);
				reqHeader.setMeth(meta.req.rqmsn, meta.req.msn);
				reqHeader.setTseth(ts, MRC_TS_TSR);
				reqHeader.setReth(meta.addr, msnMeta.r_key, meta.req.dmaLen);
				reqImmHeader.clear();
				reqImmHeader.setRawHeader(0);
				reqImmHeader.setMeth(meta.req.rqmsn, meta.req.msn);
				reqImmHeader.setTseth(ts, MRC_TS_TSR);
				reqImmHeader.setReth(meta.addr, msnMeta.r_key, meta.req.dmaLen);
				reqImmHeader.setImmDt(meta.req.immDt);
			}
			if (meta.op_code == MRC_SACK)
			{
				sackEvent sev = tx_sched_2_tx_hdr_ext_sack.read();
				ap_uint<24> remoteQpn = conn_table_2_tx_hdr_ext.read();
				sackHeader.clear();
				sackHeader.setRawHeader(0);
				sackHeader.setMarkAndPr(sev.m, sev.pr);
				sackHeader.setAckPsnOffset(sev.ackPsnOffset);
				sackHeader.setEntropy(sev.entropy);
				sackHeader.setPdcids(remoteQpn(15, 0), sev.qpn(15, 0)); // Table 7-15: spdcid = requestor QP, dpdcid = responder QP
				sackHeader.setCackPsn(sev.cack);
				sackHeader.setCc(MRC_CC_TYPE_DEFAULT, 0);
				sackHeader.setMpr(MRC_MPR_FIELD);
				sackHeader.setSackOffset(sev.sackOffset);
				sackHeader.setSackBitmap(sev.sackBitmap);
				sackHeader.setCcState(sev.txTimestamp, sev.oooCount, false, 0, sev.rcvdBytes); // no responder flow control (7.5.1)
			}
			if (meta.op_code == MRC_NACK)
			{
				nackEvent nev = tx_sched_2_tx_hdr_ext_nack.read();
				ap_uint<24> remoteQpn = conn_table_2_tx_hdr_ext.read();
				nackHeader.clear();
				nackHeader.setRawHeader(0);
				nackHeader.setNackReason(nev.reason);
				nackHeader.setEntropy(nev.entropy);
				nackHeader.setPdcids(remoteQpn(15, 0), nev.qpn(15, 0)); // Table 7-17: spdcid = requestor QP, dpdcid = responder QP
				nackHeader.setNackPsn(nev.psn);
				nackHeader.setCc(MRC_CC_TYPE_TS, 0);
				nackHeader.setTxTimestamp(nev.txTimestamp);
			}
			ge_state = PROCESS;
		}
		break;
	case PROCESS:
		{
			sendWord.last = 0;
			switch(meta.op_code)
			{
			case MRC_RDMA_WRITE_ONLY:
			case MRC_RDMA_WRITE_FIRST:
			case MRC_RDMA_WRITE_MIDDLE:
			case MRC_RDMA_WRITE_LAST:
			case MRC_RDMA_WRITE_LAST_IMM:
			case MRC_RDMA_WRITE_ONLY_IMM:
			{
				// [BTH][METH][TSETH][RETH][ImmDt][payload], Table 6-2
				bool imm = checkIfImmDt(meta.op_code);
				if (imm)
					mrcReqHeaderWord<WIDTH, MRC_REQ_IMM_HDR_SIZE>(reqImmHeader, sendWord);
				else
					mrcReqHeaderWord<WIDTH, MRC_REQ_HDR_SIZE>(reqHeader, sendWord);
				DBG_WORD("tx_hdr_ext WRITE", sendWord);
				tx_hdr_ext_2_tx_payload_append_data.write(sendWord);
				if (!metaWritten)
				{
					info.isAETH = false;
					info.isImm = imm;
					info.hasHeader = true;
					info.hasPayload = (meta.length != 0);
					tx_hdr_ext_2_tx_payload_append_info.write(info);
					// BTH: 12, request headers: 24 or 28 (20 or 24 without TSETH), payload, ICRC: 4
					udpLen = 12 + (imm ? MRC_REQ_IMM_HDR_SIZE : MRC_REQ_HDR_SIZE) / 8 + meta.length + 4;
					tx_hdr_ext_2_tx_out_meta.write(udpLen);
					std::cout << std::hex << "[tx_hdr_ext " << INSTID << "]: WRITE op 0x" << meta.op_code << " va " << meta.addr
					          << " dmalen " << std::dec << meta.req.dmaLen << " msn " << meta.req.msn << " rqmsn " << meta.req.rqmsn
					          << " len " << meta.length << std::endl;
					metaWritten = true;
				}
				break;
			}
			case MRC_ACK:
			{
				// [BTH][AETH]
				if (!meta.isNak)
				{
					ackHeader.setSyndrome(0x1f);
				}
				else
				{
					std::cout << "[tx_hdr_ext " << INSTID << "]: NAK code " << meta.nakCode << std::endl;
					ackHeader.setSyndrome((AETH_NAK << 5) | meta.nakCode);
				}
				std::cout << "[tx_hdr_ext " << INSTID << "]: MRC_ACK with qpn " << meta.qpn << ", psn " << meta.psn << std::endl;
				ackHeader.setMsn(meta.validMsn ? meta.msn : msnMeta.msn);
				ackHeader.consumeWord(sendWord.data);
				{
					info.isAETH = true;
					info.hasHeader = true;
					info.hasPayload = false;
					tx_hdr_ext_2_tx_payload_append_info.write(info);
					sendWord.keep(AETH_SIZE/8-1, 0) = 0xFF;
					sendWord.keep(WIDTH/8-1, (AETH_SIZE/8)) = 0;
					sendWord.last = 1;
#ifdef DBG_FULL
					std::cout << "[tx_hdr_ext " << INSTID << "]: MRC_ACK ";
					print(std::cout, sendWord);
					std::cout << std::endl;
#endif
					tx_hdr_ext_2_tx_payload_append_data.write(sendWord);
					// BTH: 12, AETH: 4, ICRC: 4
					tx_hdr_ext_2_tx_out_meta.write(12+4+4);
				}
				break;
			}
			case MRC_SACK:
			{
				// [BTH][SETH][CC_STATE], no payload
				sendWord.data = 0;
				ap_uint<8> remaining = sackHeader.consumeWord(sendWord.data);
				sendWord.last = (remaining == 0);
				sendWord.keep = ~0;
				if (sendWord.last)
					sendWord.keep = lenToKeep((SACK_SIZE % WIDTH) / 8);
				if (!metaWritten)
				{
					info.isAETH = false;
					info.hasHeader = true;
					info.hasPayload = false;
					tx_hdr_ext_2_tx_payload_append_info.write(info);
					// BTH: 12, SETH + CC_STATE: 36, ICRC: 4
					tx_hdr_ext_2_tx_out_meta.write(12 + SACK_SIZE/8 + 4);
					metaWritten = true;
				}
				DBG_WORD("GENERATE EXH SACK", sendWord);
				tx_hdr_ext_2_tx_payload_append_data.write(sendWord);
				break;
			}
			case MRC_NACK:
			{
				// [BTH][NETH], no payload
				sendWord.data = 0;
				ap_uint<8> remaining = nackHeader.consumeWord(sendWord.data);
				sendWord.last = (remaining == 0);
				sendWord.keep = ~0;
				if (sendWord.last)
					sendWord.keep = lenToKeep((NETH_SIZE % WIDTH) / 8);
				if (!metaWritten)
				{
					info.isAETH = false;
					info.hasHeader = true;
					info.hasPayload = false;
					tx_hdr_ext_2_tx_payload_append_info.write(info);
					// BTH: 12, NETH: 20, ICRC: 4
					tx_hdr_ext_2_tx_out_meta.write(12 + NETH_SIZE/8 + 4);
					metaWritten = true;
				}
				DBG_WORD("GENERATE EXH NACK", sendWord);
				tx_hdr_ext_2_tx_payload_append_data.write(sendWord);
				break;
			}
			default:
				break;
			}
		}
		if (sendWord.last)
		{
			ge_state = META;
		}
		break;
	}
}