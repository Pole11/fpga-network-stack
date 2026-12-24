#pragma once

#include "../../mrc_transport_protocol.hpp"

// Takes the payload of each WRITE from the right shifter, in the order given by rx_rsp_fsm,
// and sends it to memory (m_axis_mem_write_data)
template <int WIDTH, int INSTID = 0>
void rx_rsp_payload_merge(
	stream<pkgShift>& rx_rsp_fsm_2_rx_rsp_payload_merge,
	stream<net_axis<WIDTH> >& rx_shift_reth_2_rx_rsp_payload_merge,
	stream<net_axis<WIDTH> >& rx_shift_reth_imm_2_rx_rsp_payload_merge,
	stream<net_axis<WIDTH> >& rx_rsp_payload_split_2_rx_rsp_payload_merge,
	stream<net_axis<WIDTH> >& m_axis_mem_write_data
) {
#pragma HLS inline off
#pragma HLS pipeline II=1
	// the first three states have the values of pkgShiftType: SHIFT_RETH = 0, SHIFT_NONE = 1, SHIFT_RETH_IMM = 2
	enum mrpStateType{FWD_RETH, FWD_NONE, FWD_RETH_IMM, IDLE};
	static mrpStateType state = IDLE;
	static ap_uint<2> pad;

	pkgShift shift;
	net_axis<WIDTH> currWord;

	switch (state)
	{
	case IDLE:
		if (!rx_rsp_fsm_2_rx_rsp_payload_merge.empty())
		{
			rx_rsp_fsm_2_rx_rsp_payload_merge.read(shift);
			state = (mrpStateType) shift.type;
			pad = shift.pad;
		}
		break;
	case FWD_RETH:
		if (!rx_shift_reth_2_rx_rsp_payload_merge.empty())
		{
			rx_shift_reth_2_rx_rsp_payload_merge.read(currWord);
			if (currWord.last) currWord.keep >>= pad; // drop the pad bytes, keep is contiguous from bit 0
			m_axis_mem_write_data.write(currWord);
			if (currWord.last) state = IDLE;
		}
		break;
	case FWD_RETH_IMM:
		if (!rx_shift_reth_imm_2_rx_rsp_payload_merge.empty())
		{
			rx_shift_reth_imm_2_rx_rsp_payload_merge.read(currWord);
			if (currWord.last) currWord.keep >>= pad; // drop the pad bytes, keep is contiguous from bit 0
			m_axis_mem_write_data.write(currWord);
			if (currWord.last) state = IDLE;
		}
		break;
	case FWD_NONE:
		if (!rx_rsp_payload_split_2_rx_rsp_payload_merge.empty())
		{
			rx_rsp_payload_split_2_rx_rsp_payload_merge.read(currWord);
			if (currWord.last) currWord.keep >>= pad; // drop the pad bytes, keep is contiguous from bit 0
			m_axis_mem_write_data.write(currWord);
			if (currWord.last) state = IDLE;
		}
		break;
	}
}
