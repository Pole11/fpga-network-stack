#pragma once

#include "../mrc_transport_protocol.hpp"

// Sends the payload read from memory to the shifter that makes room for its header:
// AETH, the request header of a WRITE (RETH) or of a WRITE with immediate (IMMED), or none (RAW)
template <int WIDTH, int INSTID = 0>
void tx_payload_split(
	stream<pkgInfo>& tx_req_mem_read_2_tx_payload_split,
	stream<net_axis<WIDTH> >& s_axis_mem_read_data,
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_shift_aeth,
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_shift_reth,
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_shift_reth_imm,
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_payload_append
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum mrpStateType{IDLE, FWD_AETH, FWD_RETH, FWD_RETH_IMM, FWD_RAW};
	static mrpStateType state = IDLE;
	static ap_uint<8> wordCounter = 0;

	static pkgInfo info;
	net_axis<WIDTH> currWord;

	switch (state)
	{
	case IDLE:
		if (!tx_req_mem_read_2_tx_payload_split.empty())
		{
			tx_req_mem_read_2_tx_payload_split.read(info);
			wordCounter = 0;

			if (info.type == AETH)
			{
				state = FWD_AETH;
			}
			else if (info.type == RETH)
			{
				state = FWD_RETH;
			}
			else if (info.type == IMMED)
			{
				state = FWD_RETH_IMM;
			}
			else
			{
				state = FWD_RAW;
			}
		}
		break;
	case FWD_AETH:
		if (!s_axis_mem_read_data.empty())
		{
			s_axis_mem_read_data.read(currWord);

			wordCounter++;
			if (currWord.last)
			{
				state = IDLE;
			}
			if (wordCounter == PMTU_WORDS)
			{
				currWord.last = 1;
				state = IDLE;
			}
			tx_payload_split_2_tx_shift_aeth.write(currWord);
		}
		break;
	case FWD_RETH:
		if (!s_axis_mem_read_data.empty())
		{
			s_axis_mem_read_data.read(currWord);

			wordCounter++;
			if (currWord.last)
			{
				state = IDLE;
			}
			if (wordCounter == PMTU_WORDS)
			{
				currWord.last = 1;
				state = IDLE;
			}
			tx_payload_split_2_tx_shift_reth.write(currWord);
		}
		break;
	case FWD_RETH_IMM:
		if (!s_axis_mem_read_data.empty())
		{
			s_axis_mem_read_data.read(currWord);

			wordCounter++;
			if (currWord.last)
			{
				state = IDLE;
			}
			if (wordCounter == PMTU_WORDS)
			{
				currWord.last = 1;
				state = IDLE;
			}
			tx_payload_split_2_tx_shift_reth_imm.write(currWord);
		}
		break;
	case FWD_RAW:
		if (!s_axis_mem_read_data.empty())
		{
			s_axis_mem_read_data.read(currWord);

			wordCounter++;
			if (currWord.last)
			{
				state = IDLE;
			}
			if (wordCounter == PMTU_WORDS)
			{
				currWord.last = 1;
				state = IDLE;
			}
			tx_payload_split_2_tx_payload_append.write(currWord);
		}
		break;
	}

}
