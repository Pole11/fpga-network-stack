#pragma once

#include "../mrc_transport_protocol.hpp"

// Turns each payload read of tx_req_wqe into a memory read command (m_axis_mem_read_cmd),
// and tells tx_payload_split how many words come back and which header they go with
template <int WIDTH, int INSTID = 0>
void tx_req_mem_read(
	stream<memCmdInternal>& tx_req_wqe_2_tx_req_mem_read,
	stream<memCmd>& m_axis_mem_read_cmd,
	stream<pkgInfo>& tx_req_mem_read_2_tx_payload_split
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	memCmdInternal cmd;

	if (!tx_req_wqe_2_tx_req_mem_read.empty())
	{
		tx_req_wqe_2_tx_req_mem_read.read(cmd);

		std::cout << "[tx_req_mem_read " << INSTID << "]: reading local request, opcode - " << std::hex << cmd.op_code
			<< ", sync - " << cmd.sync << ", offs - " << cmd.offs << ", vaddr - " << cmd.addr << ", len - " << cmd.len << std::endl;

		// every WRITE packet has a RETH (6.2.2): its payload is shifted by the request header, with or without ImmDt.
		// A zero-length WRITE reads nothing
		ap_uint<1> lst = (cmd.op_code == MRC_RDMA_WRITE_ONLY || cmd.op_code == MRC_RDMA_WRITE_LAST || checkIfImmDt(cmd.op_code)) ? PKG_F : PKG_NF;
		if (checkIfWrite(cmd.op_code) && cmd.len != 0)
		{
			m_axis_mem_read_cmd.write(memCmd(cmd.op_code, cmd.qpn, lst, cmd.addr, cmd.len, cmd.sync, 0, cmd.offs));
			tx_req_mem_read_2_tx_payload_split.write(pkgInfo(checkIfImmDt(cmd.op_code) ? IMMED : RETH, ((cmd.len+(WIDTH/8)-1)/(WIDTH/8))));
		}
	}
}
