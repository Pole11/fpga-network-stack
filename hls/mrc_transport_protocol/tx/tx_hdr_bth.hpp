#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/state_table.hpp"
#include "../reliability/retransmitter/retransmitter_types.hpp"

// Builds the BTH of every packet. When the meta has no PSN, it is read from state_table:
// the next requestor PSN for a WRITE (then advanced by numPkg), ePSN - 1 for an ACK
template <int WIDTH, int INSTID = 0>
void tx_hdr_bth(
	stream<ibhMeta>& tx_sched_2_tx_hdr_bth,
	stream<ap_uint<24> >& tx_out_meta_2_tx_hdr_bth,              // remote QP, from tx_out_meta
	stream<stateTableEntry>& state_table_2_tx_hdr_bth,
	stream<txStateReq>& tx_hdr_bth_2_state_table,
#ifdef RETRANS_EN
	stream<retransMeta>& tx_hdr_bth_2_retrans_insert_merge,
#endif
	stream<BaseTransportHeader<WIDTH> >& tx_hdr_bth_2_tx_out_data
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, GET_PSN};
	static fsmStateType gi_state = META;
	static BaseTransportHeader<WIDTH> header;

	static ibhMeta meta;
	net_axis<WIDTH> currWord;
	stateTableEntry qpState;
	ap_uint<24> dstQp;

	switch(gi_state)
	{
	case META:
		if (!tx_sched_2_tx_hdr_bth.empty() && !tx_out_meta_2_tx_hdr_bth.empty())
		{
			tx_sched_2_tx_hdr_bth.read(meta);
			tx_out_meta_2_tx_hdr_bth.read(dstQp);
			meta.partition_key = 0xFFFF; // default P_Key
			header.clear();

			header.setOpCode(meta.op_code);
			header.setPartitionKey(meta.partition_key);
			header.setPsn(meta.psn);
			header.setDstQP(dstQp);
			header.setRtx(meta.rtx);
			header.setTs(MRC_TX_TSETH && checkIfMrcRequest(meta.op_code)); // tx_hdr_ext puts a TSETH in every WRITE
			header.setAckReq(meta.ar); // false for ACK, SACK and NACK
			if (meta.validPSN)
			{
				tx_hdr_bth_2_tx_out_data.write(header);
				std::cout << "[tx_hdr_bth " << INSTID << "]: input meta, opcode 0x" << meta.op_code  << " valid psn " << std::hex << meta.psn << std::endl;
			}
			else
			{
				tx_hdr_bth_2_state_table.write(txStateReq(meta.dest_qp)); // dest_qp holds the local QP here
				gi_state = GET_PSN;
			}
		}
		break;
	case GET_PSN:
		if (!state_table_2_tx_hdr_bth.empty())
		{
			state_table_2_tx_hdr_bth.read(qpState);
			if (meta.op_code == MRC_ACK)
			{
				header.setPsn(qpState.resp_epsn-1);
				std::cout << "[tx_hdr_bth " << INSTID << "]: MRC_ACK psn " << std::hex << qpState.resp_epsn-1 << std::endl;
			}
			else
			{
				header.setPsn(qpState.req_next_psn);
				header.setAckReq(true); // AR on every WRITE packet
				ap_uint<24> nextPsn = qpState.req_next_psn + meta.numPkg;
				tx_hdr_bth_2_state_table.write(txStateReq(meta.dest_qp, nextPsn));

#ifdef RETRANS_EN
				tx_hdr_bth_2_retrans_insert_merge.write(retransMeta(meta.dest_qp, qpState.req_next_psn, meta.op_code));
#endif
				std::cout << "[tx_hdr_bth " << INSTID << "]: generate header opcode 0x" << std::hex << meta.op_code << " psn " << qpState.req_next_psn << std::endl;
			}
			tx_hdr_bth_2_tx_out_data.write(header);
			gi_state = META;
		}
		break;
	}
}
