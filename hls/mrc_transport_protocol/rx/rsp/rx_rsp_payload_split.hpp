#pragma once

#include "../../mrc_transport_protocol.hpp"

// Sends the payload words of each WRITE to the shifter that removes its RETH (or RETH + ImmDt),
// or drops them when there is nothing to write
template <int WIDTH, int INSTID = 0>
void rx_rsp_payload_split(
	stream<pkgSplit>& rx_rsp_fsm_2_rx_rsp_payload_split,
	stream<net_axis<WIDTH> >& rx_rsp_drop_2_rx_rsp_payload_split,
	stream<net_axis<WIDTH> >& rx_rsp_payload_split_2_rx_shift_reth,
	stream<net_axis<WIDTH> >& rx_rsp_payload_split_2_rx_shift_reth_imm,
	stream<net_axis<WIDTH> >& rx_rsp_payload_split_2_rx_rsp_payload_merge
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, PKG};
	static fsmStateType rep_state = META;
	static pkgSplit meta;

	net_axis<WIDTH> currWord;

	switch (rep_state)
	{
	case META:
		if (!rx_rsp_fsm_2_rx_rsp_payload_split.empty())
		{
			rx_rsp_fsm_2_rx_rsp_payload_split.read(meta);
			rep_state = PKG;
		}
		break;
	case PKG:
		if (!rx_rsp_drop_2_rx_rsp_payload_split.empty())
		{
			rx_rsp_drop_2_rx_rsp_payload_split.read(currWord);

			if (meta.drop)                           // zero-length Write: nothing goes to memory
			{
			}
			else if (checkIfImmDt(meta.op_code))          // RETH + ImmDt: 20 bytes
			{
				rx_rsp_payload_split_2_rx_shift_reth_imm.write(currWord);
			}
			else if (checkIfRethHeader(meta.op_code)) // RETH: 16 bytes
			{
				rx_rsp_payload_split_2_rx_shift_reth.write(currWord);
			}
			else
			{
				rx_rsp_payload_split_2_rx_rsp_payload_merge.write(currWord);
			}

			if (currWord.last)
			{
				rep_state = META;
			}
		}
		break;
	}
}
