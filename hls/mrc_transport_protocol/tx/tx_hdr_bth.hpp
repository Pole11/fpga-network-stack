#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/state_table.hpp"
#include "../reliability/retransmitter/retransmitter_types.hpp"

// Builds the BTH of every packet. When the meta has no PSN, it is read from state_table:
// the next requestor PSN for a WRITE (then advanced by numPkg), ePSN - 1 for an ACK
template <int WIDTH, int INSTID = 0>
void tx_hdr_bth(
	stream<ibhMeta>& metaIn,
	stream<ap_uint<24> >& dstQpIn,              // remote QP, from tx_out_meta
	stream<stateTableEntry>& stateTable_rsp,
	stream<txStateReq>& stateTable_req,
#ifdef RETRANS_EN
	stream<retransMeta>& retransMetaOut,
#endif
	stream<BaseTransportHeader<WIDTH> >& headerOut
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
		if (!metaIn.empty() && !dstQpIn.empty())
		{
			metaIn.read(meta);
			dstQpIn.read(dstQp);
			meta.partition_key = 0xFFFF; // default P_Key
			header.clear();

			header.setOpCode(meta.op_code);
			header.setPartitionKey(meta.partition_key);
			header.setPsn(meta.psn);
			header.setDstQP(dstQp);
			header.setRtx(meta.rtx);
			header.setAckReq(meta.ar); // false for ACK, SACK and NACK
			if (meta.validPSN)
			{
				headerOut.write(header);
				std::cout << "[tx_hdr_bth " << INSTID << "]: input meta, opcode 0x" << meta.op_code  << " valid psn " << std::hex << meta.psn << std::endl;
			}
			else
			{
				stateTable_req.write(txStateReq(meta.dest_qp)); // dest_qp holds the local QP here
				gi_state = GET_PSN;
			}
		}
		break;
	case GET_PSN:
		if (!stateTable_rsp.empty())
		{
			stateTable_rsp.read(qpState);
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
				stateTable_req.write(txStateReq(meta.dest_qp, nextPsn));

#ifdef RETRANS_EN
				retransMetaOut.write(retransMeta(meta.dest_qp, qpState.req_next_psn, meta.op_code));
#endif
				std::cout << "[tx_hdr_bth " << INSTID << "]: generate header opcode 0x" << std::hex << meta.op_code << " psn " << qpState.req_next_psn << std::endl;
			}
			headerOut.write(header);
			gi_state = META;
		}
		break;
	}
}
