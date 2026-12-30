#pragma once

#include "../mrc_transport_protocol.hpp"

// rx_rsp_fsm -> imm_table, at most one per packet
struct rxImmReq
{
	ap_uint<16> qpn;
	bool        hasImmDt; // LAST_IMM / ONLY_IMM: store immDt at rqmsn
	ap_uint<16> rqmsn;
	ap_uint<32> immDt;
	ap_uint<16> head;     // RQMSN of the oldest WriteIMM not completed yet
	ap_uint<8>  immInc;   // how many WriteIMMs completed with this packet, starting from head
	bool        noData;   // zero-length packet: it has no memWriteCmd, its completions must not wait for a write completion
	rxImmReq() :immInc(0) {}
	rxImmReq(ap_uint<16> qpn, bool hasImmDt, ap_uint<16> rqmsn, ap_uint<32> immDt, ap_uint<16> head, ap_uint<8> immInc, bool noData)
		:qpn(qpn), hasImmDt(hasImmDt), rqmsn(rqmsn), immDt(immDt), head(head), immInc(immInc), noData(noData) {}
};

// per QP ring of MRC_MAX_WIMM ImmDt, written OOO at their RQMSN slot and read in order from head (6.3.3)
// one completion per cycle, so a packet completing many WriteIMMs never stalls rx_rsp_fsm
template <int INSTID = 0>
void imm_table(
	stream<rxImmReq>& rx_rsp_fsm_2_imm_table,
    stream<immMeta>& m_axis_rx_imm_meta
) {
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static ap_uint<32> imm_table[MAX_QPS][MRC_MAX_WIMM];
#if defined( __VITIS_HLS__)
	#pragma HLS bind_storage variable=imm_table type=RAM_2P impl=BRAM
#endif
	static rxImmReq req;

	// one completion per cycle, from head

	if (req.immInc != 0)
	{
		ap_uint<32> imm = imm_table[req.qpn % MAX_QPS][req.head(MRC_MAX_WIMM_BITS - 1, 0)];
		// last = 1 only for the last completion of the packet: it belongs to the memWriteCmd with lst = 1
		m_axis_rx_imm_meta.write(immMeta(req.qpn, imm, req.immInc == 1, req.noData));
		std::cout << std::hex << "[imm_table " << INSTID << "]: completion qp " << req.qpn << " rqmsn " << req.head
		          << " imm " << imm << std::dec << std::endl;
		req.head++;
		req.immInc--;
	}
	else if (!rx_rsp_fsm_2_imm_table.empty())
	{
		rx_rsp_fsm_2_imm_table.read(req);
		if (req.hasImmDt && req.qpn < MAX_QPS)
			imm_table[req.qpn][req.rqmsn(MRC_MAX_WIMM_BITS - 1, 0)] = req.immDt;
	}
}
