#pragma once

#include "../mrc_transport_protocol.hpp"

// routes the words of each packet to the data path or the control path
// input starts right after the BTH (output of the BTH shifter)
template <int WIDTH, int INSTID = 0>
void rx_route_data(
	stream<net_axis<WIDTH> >& rx_shift_bth_2_rx_route_data,
	stream<bool>&             rx_parse_bth_2_rx_route_data,
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_rsp_parse_meth,
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_ctrl_parse
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, FWD};
	static fsmStateType state = META;
	static bool toCtrl = false;

	net_axis<WIDTH> currWord;

	switch (state)
	{
	case META:
		if (!rx_parse_bth_2_rx_route_data.empty())
		{
			rx_parse_bth_2_rx_route_data.read(toCtrl);
			state = FWD;
		}
		break;
	case FWD:
		if (!rx_shift_bth_2_rx_route_data.empty())
		{
			rx_shift_bth_2_rx_route_data.read(currWord);
			if (toCtrl)
				rx_route_data_2_rx_ctrl_parse.write(currWord);
			else
				rx_route_data_2_rx_rsp_parse_meth.write(currWord);
			if (currWord.last)
				state = META;
		}
		break;
	}
}
