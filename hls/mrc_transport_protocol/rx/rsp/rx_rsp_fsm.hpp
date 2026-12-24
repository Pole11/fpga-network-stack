#pragma once

#include "../../mrc_transport_protocol.hpp"
#include "../../state/msn_table.hpp"
#include "../../state/imm_table.hpp"

// For each accepted WRITE: issues the memory write command, updates the MSN, sends the WriteIMM
// completions to imm_table and the transport ACK to tx_sched. Tells the payload split and merge what to do
template <int WIDTH, int INSTID = 0>
void rx_rsp_fsm(
#ifdef DBG_IBV
	stream<psnPkg>& m_axis_dbg_2,
#endif
	stream<ibhMeta>& rx_rsp_check_2_rx_rsp_fsm,
	stream<ap_uint<16> >& rx_rsp_length_2_rx_rsp_fsm_len,
	stream<dmaState>& msn_table_2_rx_rsp_fsm,
	stream<ExHeader<WIDTH> >& rx_rsp_length_2_rx_rsp_fsm_hdr,
	stream<memCmd>& m_axis_mem_write_cmd,
	stream<rxMsnReq>& rx_rsp_fsm_2_msn_table,
	stream<rxImmReq>& rx_rsp_fsm_2_imm_table,
	stream<ackEvent>& rx_rsp_fsm_2_rx_ack_merge,
	stream<pkgSplit>& rx_rsp_fsm_2_rx_rsp_payload_split,
	stream<pkgShift>& rx_rsp_fsm_2_rx_rsp_payload_merge
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum pe_fsmStateType {META, DMA_META, DATA};
	static pe_fsmStateType pe_fsmState = META;
	static ibhMeta meta;
	net_axis<WIDTH> currWord;
	static ExHeader<WIDTH> exHeader;
	static dmaState dmaMeta;
	static ap_uint<16> udpLength;
	ap_uint<32> payLoadLength;

	switch (pe_fsmState)
	{
	case META:
		if (!rx_rsp_check_2_rx_rsp_fsm.empty() && !rx_rsp_length_2_rx_rsp_fsm_hdr.empty())
		{
			rx_rsp_check_2_rx_rsp_fsm.read(meta);
			rx_rsp_length_2_rx_rsp_fsm_hdr.read(exHeader);

			rx_rsp_fsm_2_msn_table.write(rxMsnReq(meta.dest_qp));
			pe_fsmState = DMA_META;
		}
		break;
	case DMA_META:
		if (!msn_table_2_rx_rsp_fsm.empty() && !rx_rsp_length_2_rx_rsp_fsm_len.empty())
		{
			msn_table_2_rx_rsp_fsm.read(dmaMeta);
			rx_rsp_length_2_rx_rsp_fsm_len.read(udpLength);
			pe_fsmState = DATA;
		}
		break;
	case DATA:
#ifdef DBG_IBV
		m_axis_dbg_2.write(psnPkg(meta.op_code, meta.psn, meta.dest_qp, 0));
#endif

		if (meta.ackOnly) // duplicate: no memory command, its words were dropped by rx_rsp_drop (no pkgSplit)
		{
			rx_rsp_fsm_2_rx_ack_merge.write(ackEvent(meta.dest_qp, meta.cack, (ap_uint<24>) dmaMeta.msn));
			pe_fsmState = META;
			break;
		}
		switch(meta.op_code) {
		case MRC_RDMA_WRITE_FIRST:
		case MRC_RDMA_WRITE_MIDDLE:
		case MRC_RDMA_WRITE_LAST:
		case MRC_RDMA_WRITE_ONLY:
		case MRC_RDMA_WRITE_LAST_IMM:
		case MRC_RDMA_WRITE_ONLY_IMM:
		{
			// [BTH][METH][TSETH?][RETH][ImmDt?][payload]. METH and TSETH are already removed, every packet has a RETH
			RdmaExHeader<WIDTH> rdmaHeader = exHeader.getRdmaHeader();
			bool lastPkt = (meta.op_code == MRC_RDMA_WRITE_LAST     || meta.op_code == MRC_RDMA_WRITE_ONLY ||
			                meta.op_code == MRC_RDMA_WRITE_LAST_IMM || meta.op_code == MRC_RDMA_WRITE_ONLY_IMM);
			bool immPkt  = checkIfImmDt(meta.op_code);

			// UDP + BTH + METH/TSETH/ImmDt + RETH + ICRC
			payLoadLength = udpLength - (8 + 12 + exHeader.mrc.length() + 16 + 4) - meta.padCnt;

			// lst marks the packet that completes WriteIMMs (6.3.2): once its write is in memory, so are all the
			// packets before it, and its ImmDt (immMeta.last = 1 on the last one) can be delivered
			// a zero-length Write accesses no memory (6.2.2.2): no command, its words are dropped by rx_rsp_payload_split
			if (payLoadLength != 0)
				m_axis_mem_write_cmd.write(memCmd(meta.op_code, meta.dest_qp, (meta.immInc != 0) ? PKG_F : PKG_NF,
				                            rdmaHeader.getVirtualAddress(), payLoadLength, PKG_NR, PKG_HOST, 0));

			if (immPkt || meta.immInc != 0)
				rx_rsp_fsm_2_imm_table.write(rxImmReq(meta.dest_qp, immPkt, exHeader.mrc.rqmsn, exHeader.mrc.immDt, meta.rqmsnHead, meta.immInc, payLoadLength == 0));
			if (meta.msnInc != 0)
				rx_rsp_fsm_2_msn_table.write(rxMsnReq(meta.dest_qp, dmaMeta.msn + meta.msnInc));
			// Transport ACK (6.3.1): cack_psn and the MSN it completes, both taken now so the ACK stays consistent however late it leaves
			if (meta.ackReq)
				rx_rsp_fsm_2_rx_ack_merge.write(ackEvent(meta.dest_qp, meta.cack, (ap_uint<24>) (dmaMeta.msn + meta.msnInc)));

			rx_rsp_fsm_2_rx_rsp_payload_split.write(pkgSplit(meta.op_code, payLoadLength == 0));
			if (payLoadLength != 0)
				rx_rsp_fsm_2_rx_rsp_payload_merge.write(pkgShift(immPkt ? SHIFT_RETH_IMM : SHIFT_RETH, meta.dest_qp, meta.padCnt));
			pe_fsmState = META;
			break;
		}
		default:
			break;
		}
		break;
	}
}
