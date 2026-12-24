#pragma once

#include "../../mrc_transport_protocol.hpp"

// Forwards or drops the payload words of each WRITE, as decided by rx_rsp_check (true = drop)
template <int WIDTH, int INSTID = 0>
void rx_rsp_drop(
	stream<net_axis<WIDTH> >& rx_rsp_parse_reth_2_rx_rsp_drop,
	stream<bool>& rx_rsp_check_2_rx_rsp_drop,
	stream<net_axis<WIDTH> >& rx_rsp_drop_2_rx_rsp_payload_split
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmType {META, FWD, DROP};
	static fsmType state = META;

	bool drop;
	net_axis<WIDTH> currWord;

	switch (state)
	{
		case META:
			if (!rx_rsp_check_2_rx_rsp_drop.empty())
			{
				rx_rsp_check_2_rx_rsp_drop.read(drop);

				if (drop)
				{
					state = DROP;
				}
				else
				{
					state = FWD;
				}
			}
			break;
		case FWD:
			if (!rx_rsp_parse_reth_2_rx_rsp_drop.empty())
			{
				rx_rsp_parse_reth_2_rx_rsp_drop.read(currWord);
				rx_rsp_drop_2_rx_rsp_payload_split.write(currWord);
				if (currWord.last)
				{
					state = META;
				}
			}
			break;
		case DROP:
			if (!rx_rsp_parse_reth_2_rx_rsp_drop.empty())
			{
				rx_rsp_parse_reth_2_rx_rsp_drop.read(currWord);
				if (currWord.last)
				{
					state = META;
				}
			}
			break;
	}
}
